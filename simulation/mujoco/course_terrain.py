"""MuJoCo scenes for the six-section ZSL-1 course. Units are metres."""

import math

import mujoco

import sponge_mat


SECTIONS = ("flat", "eva", "obstacles", "sponge", "ramp", "stairs")

# Nominal course dimensions. Interpret the quoted ramp length along its surface.
LANE_WIDTH = 0.60   # about 11 cm clearance either side of the nominal stance
LAYOUTS = ("mixed", "straight", "right-angle")
FLAT_LENGTH = 2.00
EVA_LENGTH = 1.20
SPONGE_LENGTH = sponge_mat.LENGTH
RAMP_LENGTH = 1.00
RAMP_HEIGHT = 0.30
RISER = 0.10

# Layout and material estimates pending on-site measurement.
TAPE_WIDTH = 0.045
EVA_THICKNESS = 0.018
SPONGE_THICKNESS = sponge_mat.THICKNESS
OBSTACLE_LENGTH = 1.50
# (distance from section entry to leading face, depth along track, height)
WOOD_BLOCK = (0.35, 0.10, 0.045)
FOAM_BLOCK = (0.96, 0.18, 0.12)
LANDING_LENGTH = 0.90
TREAD_DEPTH = 0.25
SECTION_GAP = 0.25
TURN_LENGTH = 1.50
START_CLEARANCE = 0.60  # distance from the robot centre to the rear tape

WOOD = (0.64, 0.43, 0.24, 1)
DARK_WOOD = (0.55, 0.35, 0.19, 1)
YELLOW = (1.0, 0.76, 0.04, 1)
VISUAL = dict(contype=0, conaffinity=0, group=1)
# priority makes the terrain's contact parameters apply at the robot's feet.
EVA_CONTACT = dict(priority=1, friction=[0.85, 0.005, 0.0001],
                   solref=[0.025, 1], solimp=[0.85, 0.95, 0.008, 0.5, 2])


def box(body, name, center, dimensions, color, **kwargs):
    return body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=center,
                         size=[v / 2 for v in dimensions], rgba=color, **kwargs)


def lane_edges(body, name, start, length, width, height=0.0, rise=0.0, tape=TAPE_WIDTH):
    """Place the outer edge of the visual tape at local y = ±width/2."""
    angle = math.atan2(rise, length)
    rotation = [math.cos(angle / 2), 0, -math.sin(angle / 2), 0]
    for side, sign in (("left", 1), ("right", -1)):
        box(body, f"{name}_{side}_tape",
            [start + length / 2, sign * (width - tape) / 2,
             height + rise / 2 + 0.001],
            [math.hypot(length, rise), tape, 0.001], YELLOW, quat=rotation, **VISUAL)


def cross_tape(body, name, x, width, height=0.0, tape=TAPE_WIDTH):
    box(body, name, [x, 0, height + 0.001], [tape, width, 0.001], YELLOW, **VISUAL)


def add_flat(body, start, width):
    # Narrow grout marks on the existing load-bearing floor.
    for i in range(1, 4):
        box(body, f"tile_joint_{i}", [start + i * FLAT_LENGTH / 4, 0, 0.0002],
            [0.004, width, 0.0004], (0.45, 0.46, 0.47, 1), **VISUAL)
    box(body, "tile_joint_centre", [start + FLAT_LENGTH / 2, 0, 0.0002],
        [FLAT_LENGTH, 0.004, 0.0004], (0.45, 0.46, 0.47, 1), **VISUAL)
    lane_edges(body, "flat", start, FLAT_LENGTH, width)
    return start + FLAT_LENGTH


def add_eva(body, start, width):
    # One contact surface avoids artificial collision edges at the colour seams.
    box(body, "eva_mat", [start + EVA_LENGTH / 2, 0, EVA_THICKNESS / 2],
        [EVA_LENGTH, width, EVA_THICKNESS], (0.40, 0.22, 0.12, 1), **EVA_CONTACT)
    rows = 4
    cols = max(1, round(width / (EVA_LENGTH / rows)))
    dx, dy = EVA_LENGTH / rows, width / cols
    for row in range(rows):
        for col in range(row % 2, cols, 2):
            box(body, f"eva_white_{row}_{col}",
                [start + (row + 0.5) * dx, (col + 0.5) * dy - width / 2,
                 EVA_THICKNESS + 0.0002],
                [dx, dy, 0.0004], (0.93, 0.91, 0.85, 1), **VISUAL)
    lane_edges(body, "eva", start, EVA_LENGTH, width, EVA_THICKNESS)
    return start + EVA_LENGTH


def add_obstacles(body, start, width):
    lane_edges(body, "obstacle_lane", start, OBSTACLE_LENGTH, width)
    for name, (offset, depth, height), color, contact in (
        ("wood_block", WOOD_BLOCK, WOOD, {}),
        ("foam_block", FOAM_BLOCK, (0.30, 0.48, 0.73, 1), EVA_CONTACT),
    ):
        box(body, name, [start + offset + depth / 2, 0, height / 2],
            [depth, width, height], color, **contact)
        lane_edges(body, name, start + offset, depth, width, height)
    return start + OBSTACLE_LENGTH


def add_sponge(spec, body, start, width):
    end = start + SPONGE_LENGTH
    anchor = sponge_mat.ANCHOR
    lane_edges(body, "sponge", start, SPONGE_LENGTH, width, tape=anchor)
    cross_tape(body, "sponge_front_tape", start + anchor / 2, width, tape=anchor)
    cross_tape(body, "sponge_rear_tape", end - anchor / 2, width, tape=anchor)
    sponge_mat.add_sponge_surface(spec, body, start, width, TAPE_WIDTH)
    return end


def add_ramp(spec, body, start, width):
    run = math.sqrt(RAMP_LENGTH**2 - RAMP_HEIGHT**2)
    # A triangular prism starts flush with the floor and ends flush with the landing.
    vertices = []
    for y in (-width / 2, width / 2):
        vertices.extend([0, y, 0, run, y, 0, run, y, RAMP_HEIGHT])
    spec.add_mesh(name="ramp_prism", uservert=vertices,
                  userface=[0, 1, 2, 3, 5, 4, 0, 3, 4, 0, 4, 1,
                            1, 4, 5, 1, 5, 2, 0, 2, 5, 0, 5, 3])
    body.add_geom(name="wood_ramp", type=mujoco.mjtGeom.mjGEOM_MESH,
                  meshname="ramp_prism", pos=[start, 0, 0], rgba=WOOD)
    lane_edges(body, "ramp", start, run, width, rise=RAMP_HEIGHT)
    return start + run


def add_landing(body, start, width):
    box(body, "landing", [start + LANDING_LENGTH / 2, 0, RAMP_HEIGHT / 2],
        [LANDING_LENGTH, width, RAMP_HEIGHT], WOOD)
    lane_edges(body, "landing", start, LANDING_LENGTH, width, RAMP_HEIGHT)
    return start + LANDING_LENGTH


def add_stairs_and_turn(body, start, width):
    """Descend from the end of the landing, then leave level space to turn."""
    levels = round(RAMP_HEIGHT / RISER)
    if not math.isclose(levels * RISER, RAMP_HEIGHT):
        raise ValueError("台阶总高度必须与坡顶平台等高")
    # The landing and floor supply the highest and lowest levels themselves.
    for level in range(levels - 1, 0, -1):
        height = level * RISER
        name = f"tread_{level}"
        box(body, name, [start + TREAD_DEPTH / 2, 0, height / 2],
            [TREAD_DEPTH, width, height], WOOD if level % 2 else DARK_WOOD)
        lane_edges(body, name, start, TREAD_DEPTH, width, height)
        start += TREAD_DEPTH
    lane_edges(body, "turn_zone", start, TURN_LENGTH, width)
    cross_tape(body, "turn_end_tape", start + TURN_LENGTH - TAPE_WIDTH / 2, width)


def add_bend(spec, body, name, start, width, *, square):
    """Draw both boundaries through the turn and return its local exit pose."""
    if square:
        # Intersection of the two offset lines gives a true mitred 90° corner.
        lead = width / 2 + SECTION_GAP / 2
        stations = [(start, 0, 0, 1), (start + lead, 0, 1, 1),
                    (start + lead, -lead, 1, 0)]
        angle = -math.pi / 2
    else:
        angle = math.pi / 4
        radius = width / 2 + 0.50
        stations = []
        for k in range(13):
            a = angle * k / 12
            stations.append((start + radius * math.sin(a), radius * (1 - math.cos(a)),
                             -math.sin(a), math.cos(a)))

    for side, sign in (("left", 1), ("right", -1)):
        vertices, faces = [], []
        for i, (x, y, nx, ny) in enumerate(stations):
            for offset, z in ((0, 0.0005), (TAPE_WIDTH, 0.0005),
                              (TAPE_WIDTH, 0.0015), (0, 0.0015)):
                d = sign * (width / 2 - offset)
                vertices.extend((x + nx * d, y + ny * d, z))
            if i:
                for j in range(4):
                    a, b = 4 * (i - 1) + j, 4 * (i - 1) + (j + 1) % 4
                    faces.extend((a, b, b + 4, a, b + 4, a + 4))
        last = 4 * (len(stations) - 1)
        faces.extend((0, 2, 1, 0, 3, 2, last, last + 1, last + 2, last, last + 2, last + 3))
        if sign > 0:
            faces = [v for i in range(0, len(faces), 3) for v in reversed(faces[i:i + 3])]
        mesh = f"{name}_{side}_tape"
        spec.add_mesh(name=mesh, uservert=vertices, userface=faces)
        body.add_geom(name=mesh, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh, rgba=YELLOW, **VISUAL)
    x, y, _, _ = stations[-1]
    return x, y, angle


def build_course_terrain(spec, terrain, layout="mixed", width=LANE_WIDTH):
    if not math.isfinite(width) or width <= 2 * TAPE_WIDTH:
        raise ValueError("赛道宽度必须为有限值，且大于两条胶带宽度之和")
    if layout not in LAYOUTS:
        raise ValueError(f"未知赛道布局 {layout}")
    body = spec.worldbody
    if terrain == "stairs":
        start = -LANDING_LENGTH / 2
        cross_tape(body, "start_tape", start + TAPE_WIDTH / 2, width, RAMP_HEIGHT)
        stair_top = add_landing(body, start, width)
        add_stairs_and_turn(body, stair_top, width)
        return

    start = -START_CLEARANCE
    cross_tape(body, "start_tape", start + TAPE_WIDTH / 2, width)
    builders = {"flat": add_flat, "eva": add_eva, "obstacles": add_obstacles}
    if terrain == "combined":
        # Each straight uses local +X. Convert its temporary parent into an MJCF
        # frame so collision geoms still belong to the world after compilation.
        leg = body.add_body()
        heading, ox, oy = 0.0, 0.0, 0.0
        for section in SECTIONS[:4]:
            if section == "sponge":
                start = add_sponge(spec, leg, start, width)
            else:
                start = builders[section](leg, start, width)
            square = section == "eva" and layout != "straight"
            if square or (section == "sponge" and layout == "mixed"):
                x, y, turn = add_bend(spec, leg, f"after_{section}", start, width, square=square)
                leg.to_frame()
                c, s = math.cos(heading), math.sin(heading)
                ox, oy = ox + c * x - s * y, oy + s * x + c * y
                heading += turn
                leg = body.add_body(pos=[ox, oy, 0],
                                    quat=[math.cos(heading / 2), 0, 0, math.sin(heading / 2)])
                start = 0.0
            else:
                lane_edges(leg, f"after_{section}", start, SECTION_GAP, width)
                start += SECTION_GAP
        start = add_ramp(spec, leg, start, width)
        start = add_landing(leg, start, width)
        add_stairs_and_turn(leg, start, width)
        leg.to_frame()
        return

    if terrain != "flat":
        lane_edges(body, "approach", start, 2 * START_CLEARANCE, width)
        start += 2 * START_CLEARANCE
    if terrain == "ramp":
        start = add_ramp(spec, body, start, width)
        end = add_landing(body, start, width)
        cross_tape(body, "landing_end_tape", end - TAPE_WIDTH / 2, width, RAMP_HEIGHT)
    else:
        if terrain == "sponge":
            end = add_sponge(spec, body, start, width)
        else:
            end = builders[terrain](body, start, width)
        if terrain != "flat":
            lane_edges(body, "exit_lane", end, TURN_LENGTH, width)
            end += TURN_LENGTH
        cross_tape(body, "end_tape", end - TAPE_WIDTH / 2, width)
