"""Record a live DIRECT simulation as a 25 fps H.264 follow-camera replay."""

import math
import pkgutil
import shutil
import subprocess
from pathlib import Path
from tempfile import NamedTemporaryFile, TemporaryDirectory

import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pybullet as p

LABELS = {
    "flat": "平地",
    "eva": "EVA 地垫",
    "obstacles": "障碍块",
    "sponge": "海绵软垫",
    "ramp": "木坡",
    "stairs": "台阶",
    "landing": "坡顶平台",
    "corner": "直角弯",
    "curve": "弧形弯",
    "turn_zone": "调头区",
    "gap": "地形连接段",
    "approach": "起步区",
    "exit": "出口区",
}
OUTCOMES = {"pass": "完成", "timeout": "超时", "fall": "跌倒", "left_course": "离场"}


def finalize_movie(source, destination, events, duration_ms):
    """Write seekable chapters only for stages reached in this continuous trial."""
    titles = {"turn_point": "原地调头", "turn": "返程", "home": "起点停车"}
    marks = [(0, "返程" if events[0]["phase"].startswith("back_") else "去程")]
    for event in events:
        if event["event"] == "completed" and event["phase"] in titles:
            marks.append((round(float(event["time_s"]) * 1000), titles[event["phase"]]))
    metadata = [";FFMETADATA1", "title=PyBullet / rough.onnx / ZSL-1"]
    for (begin, title), (end, _) in zip(marks, marks[1:] + [(duration_ms, "")]):
        metadata += [
            "[CHAPTER]",
            "TIMEBASE=1/1000",
            f"START={begin}",
            f"END={end}",
            f"title={title}",
        ]
    with TemporaryDirectory(dir=destination.parent, prefix=".chapters-") as directory:
        tags = Path(directory) / "chapters.txt"
        tags.write_text("\n".join(metadata) + "\n", encoding="utf-8")
        output = Path(directory) / "replay.mp4"
        subprocess.run(
            [
                "ffmpeg",
                "-loglevel",
                "error",
                "-i",
                str(source),
                "-f",
                "ffmetadata",
                "-i",
                str(tags),
                "-map",
                "0:v:0",
                "-map_metadata",
                "1",
                "-map_chapters",
                "1",
                "-c:v",
                "copy",
                "-movflags",
                "+faststart",
                str(output),
            ],
            check=True,
        )
        output.replace(destination)


class Video:
    def __init__(self, path, speed, renderer):
        self.path, self.speed, self.renderer = path, speed, renderer
        self.proc = self.partial = self.target = self.angle = None
        self.frames = 0
        self.native = p.ER_TINY_RENDERER
        if not shutil.which("ffmpeg"):
            raise RuntimeError("Recording requires ffmpeg on PATH")

    def prepare(self):
        # EGL must be registered before Bullet creates visual shapes.
        if self.renderer == "egl":
            loader = pkgutil.get_loader("eglRenderer")
            if not loader or p.loadPlugin(loader.get_filename(), "_eglRendererPlugin") < 0:
                raise RuntimeError("EGL unavailable. Use --renderer tiny for CPU rendering.")
            self.native = p.ER_BULLET_HARDWARE_OPENGL

    def begin(self, course):
        self.course = course
        self.projection = p.computeProjectionMatrixFOV(40, 1280 / 656, 0.10, 24)
        candidates = [
            Path.home() / ".fonts/NotoSansSC.ttf",
            Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
            Path("/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"),
            Path("C:/Windows/Fonts/msyh.ttc"),
            Path("/System/Library/Fonts/PingFang.ttc"),
        ]
        font = next((path for path in candidates if path.is_file()), None)
        self.chinese = font is not None
        self.font = ImageFont.truetype(str(font), 24) if font else ImageFont.load_default(size=24)
        self.names = [name for name, _ in course.segments]
        self.origins = np.array([s.start for _, s in course.segments])
        self.axes = np.array([s.axis for _, s in course.segments])
        self.lengths = np.array([s.length for _, s in course.segments])
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with NamedTemporaryFile(dir=self.path.parent, suffix=".partial.mp4", delete=False) as f:
            self.partial = Path(f.name)
        args = [
            "ffmpeg",
            "-hide_banner",
            "-loglevel",
            "error",
            "-y",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            "1280x720",
            "-r",
            "25",
            "-i",
            "pipe:0",
            "-an",
            "-c:v",
            "libx264",
            "-threads",
            "2",
            "-preset",
            "veryfast",
            "-crf",
            "18",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(self.partial),
        ]
        self.proc = subprocess.Popen(args, stdin=subprocess.PIPE)
        self.frame_data = np.empty((720, 1280, 3), np.uint8)

    def frame(self, state, t, phase, outcome=""):
        pos = state[0]
        delta = pos[:2] - self.origins
        along = np.clip((delta * self.axes).sum(1), 0, self.lengths)
        dist2 = ((delta - self.axes * along[:, None]) ** 2).sum(1)
        nearest = np.argmin(dist2)
        # Smooth the camera through bends and keep it on the outbound side on return.
        weights = np.exp(-(dist2 - dist2.min()) / (2 * 0.26**2))
        direction = weights @ self.axes
        heading = math.atan2(direction[1], direction[0])
        target = pos - np.array([0.0, 0.0, 0.14])
        if self.target is None:
            self.target, self.angle = target.copy(), heading
        else:
            self.target += 0.26 * (target - self.target)
            self.angle += 0.25 * math.remainder(heading - self.angle, 2 * math.pi)
        yaw = self.angle - math.radians(105)
        eye = self.target + [2.10 * math.cos(yaw), 2.10 * math.sin(yaw), 1.12]
        view = p.computeViewMatrix(eye, self.target, [0, 0, 1])
        rgba = p.getCameraImage(
            1280,
            656,
            view,
            self.projection,
            renderer=self.native,
            shadow=0,
            lightDirection=[-1, -2, 4],
            flags=p.ER_NO_SEGMENTATION_MASK,
        )[2]
        self.frame_data[64:] = np.asarray(rgba, dtype=np.uint8).reshape(656, 1280, 4)[:, :, :3]
        header = Image.new("RGB", (1280, 64), "#202b36")
        draw = ImageDraw.Draw(header)
        surface = self.names[nearest]
        if self.chinese:
            label = (
                ("返程" if phase.startswith("back_") or phase == "home" else "去程")
                + " · "
                + LABELS[surface]
            )
            label = {"stop": "起点停车", "turn": "原地调头", "home": "返回起点"}.get(phase, label)
            if outcome:
                label += " · " + OUTCOMES[outcome]
        else:
            label = f"{phase} / {surface} {outcome}".strip()
        cs = round(t * 100)
        for x, string in (
            (22, "PyBullet  /  rough.onnx"),
            (335, f"{self.speed:.2f} m/s   |   1x"),
            (625, label),
            (
                1010,
                f"{'仿真' if self.chinese else 'sim'}   {cs // 6000:02}:{cs // 100 % 60:02}.{cs % 100:02}",
            ),
        ):
            draw.text((x, 30), string, fill="#f6f7f9", font=self.font, anchor="lm")
        self.frame_data[:64] = header
        self.proc.stdin.write(memoryview(self.frame_data))
        self.frames += 1

    def finish(self, events):
        self.proc.stdin.close()
        if self.proc.wait():
            raise RuntimeError("ffmpeg failed to encode the replay")
        finalize_movie(self.partial, self.path, events, self.frames * 40)

    def close(self):
        if self.proc and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
            self.proc.stdin.close()
        if self.partial:
            self.partial.unlink(missing_ok=True)
