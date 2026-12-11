"""Run the rough policy on a single course or the full straight-course test matrix."""

import argparse
import csv
import math
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np
import pybullet as p

from course import Course, SECTIONS, WIDTH, TURN
from robot import DT, Robot

RESULTS = Path(__file__).resolve().parent / "results"
SPEEDS = (0.25, 0.40, 0.55)
RADIUS = 0.03


def start(course, sign, case):
    if course.combined:
        return np.array([(-0.10, 0.0, 0.10)[case], 0.0])
    name = course.section
    seg = course.sections[name]
    gap = (0.45, 0.60, 0.75)[case]
    if (name, sign) in (("ramp", -1), ("stairs", 1)):
        gap = (0.35, 0.45, 0.55)[case]
    if name == "flat":
        gap = -(0.45, 0.55, 0.65)[case]
    return (seg.start if sign == 1 else seg.end) - sign * gap * seg.axis


class Gate:
    def __init__(self, course, name, sign, home):
        seg = course.sections[name]
        self.phase = ("out_" if sign == 1 else "back_") + name
        self.axis, self.normal = sign * seg.axis, seg.normal
        self.edge = seg.end if sign == 1 else seg.start
        if not course.combined and name == "flat":
            self.edge = self.edge - self.axis * 0.45
        if course.combined and (name, sign) == ("flat", -1):
            self.edge = home + 0.50 * seg.axis
        if (name, sign) in (("ramp", 1), ("stairs", -1)):
            self.surface = course.material_ids["landing"]
        elif course.combined and name in ("flat", "eva", "obstacles", "sponge"):
            self.surface = None
        else:
            self.surface = course.floor

    def crossed(self, contact):
        if self.surface is not None and contact[2] != self.surface:
            return False
        delta = np.asarray(contact[6][:2]) - self.edge
        return delta @ self.axis >= 0 and abs(delta @ self.normal) <= WIDTH / 2


class Driver:
    def __init__(self, course, home):
        self.course = course
        self.home = home
        self.leg = 0
        self.returning = False
        self.align = False
        if course.combined:
            self.turn = course.turn.xy(TURN / 2)
            self.path = np.array([home, *course.waypoints, self.turn])

    def command(self, state, phase, speed, tick, sign):
        if not self.course.combined:
            return [speed, 0, 0]
        pos, rot, _, _ = state
        xy = pos[:2]
        yaw = math.atan2(rot[1, 0], rot[0, 0])
        if phase == "stop":
            return [0.0, 0.0, 0.0]
        backward = phase.startswith("back_") or phase == "home"
        if self.course.layout == "straight":
            if phase == "turn":
                rem = (math.pi - yaw) % (2 * math.pi)
                return [0, 0, np.clip(1.5 * rem, 0.15, 0.8)]
            direction = -1 if backward else 1
            err = math.remainder((math.pi if backward else 0.0) - yaw, 2 * math.pi)
            vx = np.clip(1.2 * (xy[0] - self.home[0]), -speed, speed) if phase == "home" else speed
            return [vx, np.clip(-direction * xy[1], -0.30, 0.30), np.clip(1.5 * err, -0.65, 0.65)]
        if phase == "turn":
            err = math.remainder(self.course.turn.angle + math.pi - yaw, 2 * math.pi)
            return [0, 0, np.clip(2 * err, -0.65, 0.65)]
        if backward and not self.returning:
            self.returning, self.leg = True, 0
        route = self.path[::-1] if self.returning else self.path
        a, b = route[self.leg : self.leg + 2]
        axis = (b - a) / np.linalg.norm(b - a)
        normal = np.array([-axis[1], axis[0]])
        err = math.remainder(math.atan2(axis[1], axis[0]) - yaw, 2 * math.pi)
        rem = (b - xy) @ axis
        final = self.leg == len(route) - 2
        bend = math.pi
        if not final:
            nxt = route[self.leg + 2] - b
            bend = abs(
                math.remainder(
                    math.atan2(nxt[1], nxt[0]) - math.atan2(axis[1], axis[0]), 2 * math.pi
                )
            )
        if self.align and abs(err) < 0.10:
            self.align = False
        if tick < 45:
            return [0, 0, 0]
        if self.align:
            return [0, 0, np.clip(2 * err, -0.65, 0.65)]
        speed_along = speed if bend < 0.65 else np.clip(rem * 1.5, 0.0 if final else 0.08, speed)
        vel = axis * speed_along - normal * ((xy - a) @ normal) * 1.2
        command = [vel @ rot[:2, 0], vel @ rot[:2, 1], np.clip(2 * err, -0.75, 0.75)]
        if not final and rem < (0.08 if bend < 0.65 else 0.035):
            self.leg += 1
            self.align = bend > 0.65
        return command


class Monitor:
    def __init__(self, course, robot):
        self.course, self.robot = course, robot
        self.latched = set()
        self.touched = set()
        self.events = []
        self.boundaries = 0
        self.left = False

    def event(self, t, phase, kind, xy, foot=""):
        self.events.append(
            dict(
                time_s=round(t, 3),
                phase=phase,
                event=kind,
                foot=foot,
                x_m=round(xy[0], 4),
                y_m=round(xy[1], 4),
            )
        )

    def step(self, t, phase, gate):
        xy = self.robot.foot_xy()
        outside = self.course.outside(xy, RADIUS)
        outside_ids = {i for i, b in zip(self.robot.foot_indices, outside) if b}
        self.latched.intersection_update(outside_ids)
        if outside.all():
            if self.course.layout == "straight":
                self.left |= (
                    xy[:, 1].min() - RADIUS > WIDTH / 2 or xy[:, 1].max() + RADIUS < -WIDTH / 2
                )
                if self.course.combined:
                    self.left |= (
                        xy[:, 0].max() + RADIUS < self.course.points[0][0]
                        or xy[:, 0].min() - RADIUS > self.course.points[-1][0]
                    )
            else:
                # All four spheres must clear the polygon, including its caps.
                delta = xy[:, None, :] - self.course.polygon
                u = np.clip((delta * self.course.sides).sum(2) / self.course.side_sq, 0, 1)
                d2 = ((delta - u[:, :, None] * self.course.sides) ** 2).sum(2).min(1)
                self.left |= self.course.outside(xy, 0.0).all() and (d2 > RADIUS**2).all()
        contacts = p.getContactPoints(bodyA=self.robot.body)
        for c in contacts:
            foot = c[3]
            if c[2] == self.robot.body or foot not in self.robot.feet or c[8] > 0 or c[7][2] < 0.7:
                continue
            if foot in outside_ids and foot not in self.latched:
                self.latched.add(foot)
                self.boundaries += 1
                self.event(t, phase, "boundary", c[6], self.robot.feet[foot])
            if gate and gate.crossed(c):
                self.touched.add(foot)
        if self.course.sponge:
            self.course.sponge.step(contacts)


def trial(job, video=None):
    section, layout, speed, sign, case = job
    client = p.connect(p.DIRECT)
    try:
        if video:
            video.prepare()
        p.setTimeStep(DT)
        p.setGravity(0, 0, -9.81)
        p.setPhysicsEngineParameter(deterministicOverlappingPairs=1)
        course = Course(section, layout)
        home = start(course, sign, case)
        robot = Robot([*home, course.height(home) + 0.40], 0 if sign == 1 else math.pi)
        driver = Driver(course, home)
        monitor = Monitor(course, robot)
        if course.combined:
            phases = [
                *[Gate(course, s, 1, home) for s in SECTIONS],
                "turn_point",
                "turn",
                *[Gate(course, s, -1, home) for s in reversed(SECTIONS)],
                "home",
                "stop",
            ]
        else:
            phases = [Gate(course, section, sign, home)]
        index = stable = clips = 0
        result, last = "timeout", ""
        state = robot.state()
        if video:
            video.begin(course)
            video.frame(state, 0.0, phases[0].phase)
        for tick in range(1, (360 if course.combined else 16) * 50 + 1):
            gate = phases[index] if isinstance(phases[index], Gate) else None
            phase = gate.phase if gate else phases[index]
            command = driver.command(state, phase, speed, tick - 1, sign)
            clips += robot.infer(command, state)
            for sub in range(4):
                robot.advance()
                monitor.step(((tick - 1) * 4 + sub + 1) * DT, phase, gate)
            t = tick * 0.02
            state = robot.state()
            pos, rot, vel, omega = state
            yaw = math.atan2(rot[1, 0], rot[0, 0])
            done = False
            if pos[2] < course.height(pos[:2]) + 0.20:
                result = "fall"
            elif monitor.left:
                result = "left_course"
            elif gate:
                done = len(monitor.touched) == 4
            elif phase == "turn_point":
                if layout == "straight":
                    done = pos[0] >= driver.turn[0]
                else:
                    done = np.linalg.norm(pos[:2] - driver.turn) < 0.045
            elif phase == "turn":
                done = abs(math.remainder(course.turn.angle + math.pi - yaw, 2 * math.pi)) < 0.08
            elif phase == "home":
                done = np.linalg.norm(pos[:2] - home) <= 0.12
            else:
                near = np.linalg.norm(pos[:2] - home) <= 0.20
                slow = np.linalg.norm(vel) <= 0.10 and np.linalg.norm(omega) <= 0.20
                stable = (
                    stable + 1 if near and slow and rot[2, 2] >= math.cos(math.radians(20)) else 0
                )
                done = stable >= 250
            if done:
                last = phase
                monitor.event(t, phase, "completed", pos)
                index += 1
                if index == len(phases):
                    result = "pass"
                else:
                    monitor.touched.clear()
            terminal = result != "timeout" or tick == (360 if course.combined else 16) * 50
            if video and (tick % 2 == 0 or terminal):
                video.frame(state, t, phase, result if terminal else "")
            if terminal:
                break
        monitor.event(t, phase, result, pos)
        if video:
            video.finish(monitor.events)
        key = dict(
            model="rough",
            section=section,
            layout=layout,
            direction="roundtrip" if course.combined else ("out" if sign == 1 else "back"),
            speed_mps=speed,
            pose=case + 1,
        )
        row = dict(
            **key,
            start_x_m=round(home[0], 4),
            result=result,
            time_s=round(t, 2),
            boundary_events=monitor.boundaries,
            clean=int(result == "pass" and not monitor.boundaries),
            adjusted_s=round(t + 10 * monitor.boundaries, 2)
            if result == "pass" and course.combined
            else "",
            last_completed=last,
            final_phase=phase,
            gate_feet=len(monitor.touched),
            final_x_m=round(pos[0], 4),
            final_y_m=round(pos[1], 4),
            final_z_m=round(pos[2], 4),
            clip_steps=clips,
            policy_steps=tick,
            sponge_peak_mm=round(course.sponge.peak * 1000, 2) if course.sponge else "",
        )
        return row, [{**key, **e} for e in monitor.events]
    finally:
        if video:
            video.close()
        p.disconnect(client)


def save(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(
        mode="w", encoding="utf-8", newline="", dir=path.parent, delete=False
    ) as f:
        temp = Path(f.name)
        try:
            writer = csv.DictWriter(f, rows[0].keys(), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
            f.close()
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    batch = sub.add_parser("batch", help="108 single sections and 9 straight round trips")
    batch.add_argument("--workers", type=int, default=4)
    batch.add_argument("--output", type=Path, default=RESULTS / "baseline")
    one = sub.add_parser("trial", help="Run and optionally record one trial")
    one.add_argument("--section", choices=(*SECTIONS, "combined"), default="combined")
    one.add_argument("--layout", choices=("mixed", "straight"), default="mixed")
    one.add_argument("--direction", choices=("out", "back"), default="out")
    one.add_argument("--speed", type=float, choices=SPEEDS, default=0.40)
    one.add_argument("--pose", type=int, choices=(1, 2, 3), default=2)
    one.add_argument("--video", action="store_true")
    one.add_argument("--renderer", choices=("tiny", "egl"), default="tiny")
    one.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.mode == "batch":
        if args.workers < 1:
            parser.error("--workers must be positive")
        jobs = [
            (s, "straight", v, d, i)
            for s in (*SECTIONS, "combined")
            for v in SPEEDS
            for d, i in product((1,) if s == "combined" else (1, -1), range(3))
        ]
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            runs = list(pool.map(trial, jobs))
        outdir = args.output
    else:
        if args.section == "combined" and args.direction == "back":
            parser.error("combined trials always start outbound")
        layout = args.layout if args.section == "combined" else "straight"
        outdir = (
            args.output
            or RESULTS / f"{args.section}_{layout}_{args.direction}_{args.speed:.2f}_p{args.pose}"
        )
        outdir.mkdir(parents=True, exist_ok=True)
        recorder = None
        if args.video:
            from replay import Video

            recorder = Video(outdir / "rough.mp4", args.speed, args.renderer)
        job = (
            args.section,
            layout,
            args.speed,
            1 if args.direction == "out" else -1,
            args.pose - 1,
        )
        runs = [trial(job, recorder)]
        print(runs[0][0], flush=True)
    save(outdir / "trials.csv", [row for row, _ in runs])
    save(outdir / "events.csv", [e for _, events in runs for e in events])
    print(f"{len(runs)} trials saved to {outdir}")


if __name__ == "__main__":
    main()
