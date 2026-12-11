"""ZSL-1 course geometry, in metres. Bullet runs in one DIRECT client per process."""

from dataclasses import dataclass
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import pybullet as p

SECTIONS = ("flat", "eva", "obstacles", "sponge", "ramp", "stairs")
WIDTH, TAPE, GAP, LANDING, TURN = 0.60, 0.045, 0.25, 0.90, 1.50
RAMP_RUN = math.sqrt(1.0 - 0.30**2)
LENGTH = dict(flat=2.0, eva=1.20, obstacles=1.50, sponge=1.50, ramp=RAMP_RUN, stairs=0.50)
WOOD, YELLOW = (0.61, 0.40, 0.21, 1), (1.0, 0.75, 0.04, 1)


@dataclass
class Segment:
    start: np.ndarray
    angle: float
    length: float

    def __post_init__(self):
        self.axis = np.array([math.cos(self.angle), math.sin(self.angle)])
        self.normal = np.array([-self.axis[1], self.axis[0]])
        self.end = self.xy(self.length)

    def xy(self, x, y=0.0):
        return self.start + self.axis * x + self.normal * y


def box(segment, x, y, z, size, color, friction=None, pitch=0.0, compliance=None):
    half = [a / 2 for a in size]
    shape = -1 if friction is None else p.createCollisionShape(p.GEOM_BOX, halfExtents=half)
    visual = p.createVisualShape(p.GEOM_BOX, halfExtents=half, rgbaColor=color)
    body = p.createMultiBody(
        0,
        shape,
        visual,
        [*segment.xy(x, y), z],
        p.getQuaternionFromEuler([0, pitch, segment.angle]),
    )
    if friction is not None:
        material = dict(lateralFriction=friction)
        if compliance:
            material.update(contactStiffness=compliance[0], contactDamping=compliance[1])
        p.changeDynamics(body, -1, **material)
    return body


def edges(seg, start=0.0, length=None, height=0.0, rise=0.0, tape=TAPE):
    length = seg.length if length is None else length
    for y in (-(WIDTH - tape) / 2, (WIDTH - tape) / 2):
        box(
            seg,
            start + length / 2,
            y,
            height + rise / 2 + 0.001,
            (math.hypot(length, rise), tape, 0.001),
            YELLOW,
            pitch=-math.atan2(rise, length),
        )


class Sponge:
    """A taped heightfield on a damped elastic foundation driven by Bullet contact loads."""

    def __init__(self, seg):
        self.seg = seg
        span, length = WIDTH - 0.03, seg.length - 0.03
        self.x = np.linspace(0.015, seg.length - 0.015, round(length / 0.045) + 1)
        self.y = np.linspace(-span / 2, span / 2, round(span / 0.045) + 1)
        self.dx, self.dy = self.x[1] - self.x[0], self.y[1] - self.y[0]
        xx, yy = np.meshgrid(self.x, self.y)
        edge = np.minimum.reduce(
            [xx - 0.015, seg.length - 0.015 - xx, yy + span / 2, span / 2 - yy]
        )
        t = np.clip(edge / 0.105, 0, 1)
        self.rest = 0.0035 + 0.0465 * t * t * (3 - 2 * t)
        self.depth = np.zeros_like(self.rest)
        self.limit = 0.75 * (self.rest - 0.0035)
        self.active = False
        self.peak = 0.0
        self.shape = self.install(-1)
        self.body = p.createMultiBody(
            0,
            self.shape,
            basePosition=[*seg.xy(seg.length / 2), (self.rest.max() + self.rest.min()) / 2],
            baseOrientation=p.getQuaternionFromEuler([0, 0, seg.angle]),
        )
        p.changeDynamics(self.body, -1, lateralFriction=0.95)
        p.changeVisualShape(self.body, -1, rgbaColor=[0.88, 0.77, 0.50, 1])

    def install(self, previous):
        return p.createCollisionShape(
            p.GEOM_HEIGHTFIELD,
            meshScale=[self.dx, self.dy, 1],
            numHeightfieldRows=len(self.x),
            numHeightfieldColumns=len(self.y),
            heightfieldData=(self.rest - self.depth).ravel(),
            replaceHeightfieldIndex=previous,
        )

    def step(self, contacts):
        loads = [c for c in contacts if c[2] == self.body and c[9] > 0 and c[7][2] > 0]
        if not loads and not self.active:
            return
        force = np.zeros_like(self.rest)
        for c in loads:
            xy = np.asarray(c[6][:2]) - self.seg.start
            # Spread the load over the footprint, conserving its vertical component.
            wx = np.exp(-0.5 * ((self.x - xy @ self.seg.axis) / 0.030) ** 2)
            wy = np.exp(-0.5 * ((self.y - xy @ self.seg.normal) / 0.030) ** 2)
            weights = wy[:, None] * wx
            force += (c[9] * c[7][2] / max(weights.sum(), 1e-12)) * weights
        target = np.clip(force / (4.5e5 * self.dx * self.dy), 0, self.limit)
        # First-order relaxation, 5 ms steps; the taped perimeter stays fixed.
        self.depth += (1.0 - math.exp(-0.005 / 0.040)) * (target - self.depth)
        peak = self.depth.max()
        self.peak = max(self.peak, peak)
        self.active = peak > 1e-5
        if not self.active:
            self.depth.fill(0.0)
        self.install(self.shape)


class Course:
    def __init__(self, section, layout="straight"):
        self.section, self.layout = section, layout
        self.combined = section == "combined"
        self.sections, self.material_ids = {}, {}
        self.sponge = None
        self.assets = TemporaryDirectory(prefix="zsl-bullet-scene-")
        self.segments = []
        start = -0.45 if section == "stairs" else -0.60
        self.points = [np.array([start, 0.0])]
        self.heading = 0.0
        self.waypoints = []
        self.floor = box(
            Segment(np.array([0.0, 0.0]), 0.0, 1),
            0,
            0,
            -0.05,
            (36, 36, 0.10),
            (0.41, 0.40, 0.38, 1),
            1.0,
        )
        first = Segment(self.points[0], 0.0, 0.045)
        box(first, 0.0225, 0, 0.301 if section == "stairs" else 0.001, (TAPE, WIDTH, 0.001), YELLOW)
        if not self.combined and section not in ("stairs", "flat"):
            edges(self.line("approach", 1.20))
        for name in SECTIONS if self.combined else (section,):
            if name == "stairs" and "landing" not in self.material_ids:
                self.landing()
            seg = self.line(name, LENGTH[name])
            self.sections[name] = seg
            self.surface(name, seg)
            if name == "ramp":
                self.landing()
            elif name == "stairs":
                self.turn = self.line("turn_zone", TURN)
                edges(self.turn)
                box(self.turn, TURN - TAPE / 2, 0, 0.001, (TAPE, WIDTH, 0.001), YELLOW)
            elif self.combined:
                if layout == "mixed" and name in ("eva", "sponge"):
                    self.bend(square=name == "eva")
                else:
                    edges(self.line("gap", GAP))
            elif name != "flat":
                edges(self.line("exit", TURN))
        if not self.combined and section != "stairs":
            last = self.segments[-1][1]
            box(
                last,
                last.length - TAPE / 2,
                0,
                0.301 if section == "ramp" else 0.001,
                (TAPE, WIDTH, 0.001),
                YELLOW,
            )
        for index in range(p.getNumBodies()):
            p.setCollisionFilterGroupMask(p.getBodyUniqueId(index), -1, 1, -1)
        self.polygon = self.border(WIDTH / 2)
        self.sides = np.roll(self.polygon, -1, axis=0) - self.polygon
        self.side_sq = (self.sides**2).sum(1)

    def line(self, name, length):
        seg = Segment(self.points[-1], self.heading, length)
        self.segments.append((name, seg))
        self.points.append(seg.end)
        return seg

    def border(self, half):
        # Intersections of the offset segments give the taped mitre at the 90° bend.
        normals = [seg.normal for _, seg in self.segments]
        middle = [(a + b) / (1 + a @ b) for a, b in zip(normals, normals[1:])]
        offsets = half * np.array([normals[0], *middle, normals[-1]])
        return np.vstack((self.points + offsets, (self.points - offsets)[::-1]))

    def mesh_visual(self, name, vertices, indices, color):
        # EGL and TinyRenderer both accept indexed OBJ files, including the ramp.
        path = Path(self.assets.name) / (name + ".obj")
        lines = ["v " + " ".join(f"{v:.9f}" for v in point) for point in vertices]
        lines.extend(
            "f " + " ".join(str(j + 1) for j in indices[i : i + 3])
            for i in range(0, len(indices), 3)
        )
        path.write_text("\n".join(lines) + "\n", encoding="ascii")
        return p.createVisualShape(p.GEOM_MESH, fileName=str(path), rgbaColor=color)

    def bend(self, square):
        if square:
            lengths = [WIDTH / 2 + GAP / 2] * 2
            headings = [self.heading, self.heading - math.pi / 2]
            angle = headings[-1]
        else:
            step = math.pi / 4 / 12
            radius = WIDTH / 2 + 0.50
            lengths = [2 * radius * math.sin(step / 2)] * 12
            headings = [self.heading + (i + 0.5) * step for i in range(12)]
            angle = self.heading + math.pi / 4
            self.waypoints.append(self.points[-1])
        begin = len(self.segments)
        for j, (heading, length) in enumerate(zip(headings, lengths)):
            self.heading = heading
            seg = self.line("corner" if square else "curve", length)
            if (square and j == 0) or (not square and j % 3 == 2):
                self.waypoints.append(seg.end)
        self.heading = angle
        # Continuous visual strips with matching inside and outside mitres.
        first_angle = headings[0] if square else headings[0] - math.pi / 96
        norms = [Segment(np.zeros(2), first_angle, 0.0).normal]
        spans = [seg for _, seg in self.segments[begin:]]
        for a, b in zip(spans, spans[1:]):
            norms.append((a.normal + b.normal) / (1 + a.normal @ b.normal))
        norms.append(Segment(np.zeros(2), angle, 0.0).normal)
        pts = np.array(self.points[begin:])
        for sign in (-1, 1):
            verts = [
                [*(pt + sign * n * offset), 0.0015]
                for pt, n in zip(pts, norms)
                for offset in (WIDTH / 2, WIDTH / 2 - TAPE)
            ]
            faces = []
            for i in range(len(pts) - 1):
                a = 2 * i
                face = [a, a + 1, a + 2, a + 2, a + 1, a + 3]
                faces.extend(face if sign > 0 else face[::-1])
            vis = self.mesh_visual(f"bend_{begin}_{sign}", verts, faces, YELLOW)
            p.createMultiBody(0, -1, vis)

    def landing(self):
        seg = self.line("landing", LANDING)
        self.material_ids["landing"] = box(
            seg, LANDING / 2, 0, 0.15, (LANDING, WIDTH, 0.30), WOOD, 1.0
        )
        edges(seg, height=0.30)

    def surface(self, name, seg):
        length = seg.length
        if name == "flat":
            edges(seg)
            for x in (0.50, 1.0, 1.50):
                box(seg, x, 0, 0.0003, (0.004, WIDTH, 0.0005), (0.28, 0.28, 0.28, 1))
            box(seg, length / 2, 0, 0.0003, (length, 0.004, 0.0005), (0.28, 0.28, 0.28, 1))
        elif name == "eva":
            box(
                seg,
                length / 2,
                0,
                0.009,
                (length, WIDTH, 0.018),
                (0.35, 0.20, 0.12, 1),
                0.85,
                compliance=(35000, 130),
            )
            for row in range(4):
                box(
                    seg,
                    (row + 0.5) * 0.30,
                    (-1) ** row * 0.15,
                    0.0183,
                    (0.30, 0.30, 0.0005),
                    (0.94, 0.91, 0.83, 1),
                )
            edges(seg, height=0.018)
        elif name == "obstacles":
            edges(seg)
            for offset, depth, h, color, mu in (
                (0.35, 0.10, 0.045, WOOD, 1.0),
                (0.96, 0.18, 0.12, (0.30, 0.48, 0.73, 1), 0.85),
            ):
                box(
                    seg,
                    offset + depth / 2,
                    0,
                    h / 2,
                    (depth, WIDTH, h),
                    color,
                    mu,
                    compliance=(35000, 130) if mu == 0.85 else None,
                )
                edges(seg, offset, depth, height=h)
        elif name == "sponge":
            self.sponge = Sponge(seg)
            edges(seg, tape=0.015)
            for x in (0.0075, length - 0.0075):
                box(seg, x, 0, 0.001, (0.015, WIDTH, 0.001), YELLOW)
        elif name == "ramp":
            verts = [
                [x, y, z]
                for y in (-WIDTH / 2, WIDTH / 2)
                for x, z in ((0, 0), (length, 0), (length, 0.30))
            ]
            faces = [0, 1, 2, 3, 5, 4, 0, 3, 4, 0, 4, 1, 1, 4, 5, 1, 5, 2, 0, 2, 5, 0, 5, 3]
            vis = self.mesh_visual("ramp", verts, faces, WOOD)
            col = p.createCollisionShape(p.GEOM_MESH, vertices=verts)
            body = p.createMultiBody(
                0, col, vis, [*seg.start, 0], p.getQuaternionFromEuler([0, 0, seg.angle])
            )
            p.changeDynamics(body, -1, lateralFriction=1.0, collisionMargin=0.0001)
            edges(seg, rise=0.30)
        else:
            for i, h in enumerate((0.20, 0.10)):
                box(seg, (i + 0.5) * 0.25, 0, h / 2, (0.25, WIDTH, h), WOOD, 1.0)
                edges(seg, i * 0.25, 0.25, height=h)

    def outside(self, xy, radius):
        if not self.combined or self.layout == "straight":
            d = WIDTH / 2 - np.abs(xy[:, 1])
            if self.combined:
                d = np.minimum(
                    d, np.minimum(xy[:, 0] - self.points[0][0], self.points[-1][0] - xy[:, 0])
                )
            return d < radius
        delta = xy[:, None, :] - self.polygon
        u = np.clip((delta * self.sides).sum(2) / self.side_sq, 0, 1)
        dist2 = ((delta - u[:, :, None] * self.sides) ** 2).sum(2).min(1)
        y, dy = self.polygon[:, 1], self.sides[:, 1]
        cross = (y > xy[:, 1, None]) != (np.roll(y, -1) > xy[:, 1, None])
        at = self.polygon[:, 0] + (xy[:, 1, None] - y) * self.sides[:, 0] / np.where(dy != 0, dy, 1)
        inside = (cross & (xy[:, 0, None] < at)).sum(1) % 2 == 1
        return ~inside | (dist2 < radius**2)

    def height(self, xy):
        # Terrain is in collision group 1. The robot is in group 2.
        return p.rayTest([*xy, 2.0], [*xy, -1.0], collisionFilterMask=1)[0][3][2]
