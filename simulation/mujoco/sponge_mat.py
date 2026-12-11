"""A taped foam pad with a continuous MuJoCo flex contact surface. SI units."""

import mujoco
import numpy as np


LENGTH = 1.50
THICKNESS = 0.050
ANCHOR = 0.015          # outer strip of tape bonded to the floor
SHOULDER = 0.105        # distance over which the compressed edge regains full thickness
PITCH = 0.045           # grid spacing, smaller than the 6 cm foot diameter
RADIUS = 0.0015         # collision coating on each side of the triangular surface
FOUNDATION = 4.5e5      # vertical support stiffness per unit area, N/m^3
SHEAR = 5.0e5           # longitudinal restoring stiffness near the lips, N/m^3


def _material(spec, length, width, tape):
    # Material coordinates move with the flex, including the tape on its shoulders.
    cols, rows = 512, max(32, round(512 * width / length))
    u = (np.arange(cols) + 0.5) / cols
    v = (np.arange(rows)[:, None] + 0.5) / rows
    edge = np.minimum(np.minimum(u, 1 - u) * length, np.minimum(v, 1 - v) * width)
    foam = np.array([231, 211, 151])
    shade = 3 * np.sin(27 * u + 12 * v) + np.random.default_rng(7).normal(0, 2, (rows, cols))
    rgb = np.where((edge < tape)[..., None], [249, 187, 30], foam + shade[..., None])
    texture = spec.add_texture(name="sponge_cover", type=mujoco.mjtTexture.mjTEXTURE_2D,
                               width=cols, height=rows, nchannel=3)
    texture.data = rgb.astype(np.uint8).tobytes()
    mat = spec.add_material(name="sponge_foam", specular=0.08, shininess=0.1)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "sponge_cover"
    return mat.name


def add_sponge_surface(spec, body, start, width, tape_width):
    """Build the pad inside its floor-bonded tape. Local +X follows the lane."""
    # In MuJoCo 3.3.7 fusing the URDF's fixed feet shifts the flex BVH address
    # into the static tree. Keep the original links for reliable foot contacts.
    spec.compiler.fusestatic = False
    length, span = LENGTH - 2 * ANCHOR, width - 2 * ANCHOR
    nx, ny = max(2, round(length / PITCH)), max(2, round(span / PITCH))
    dx, dy = length / nx, span / ny
    area = dx * dy
    mass = 28 * THICKNESS * area  # estimated foam density in kg/m^3
    base = body.add_body(name="sponge_anchor", pos=[start + ANCHOR, -span / 2, 0])
    bodies, vertices, uv, faces = [], [], [], []
    for i in range(nx + 1):
        for j in range(ny + 1):
            x, y = i * dx, j * dy
            edge = min(x, length - x, y, span - y)
            t = np.clip(edge / SHOULDER, 0.0, 1.0)
            # Smooth transition from floor-bonded tape to unloaded foam.
            edge_z = RADIUS + 0.0005
            z = edge_z + (THICKNESS - RADIUS - edge_z) * t * t * (3 - 2 * t)
            if i in (0, nx) or j in (0, ny):
                bodies.append(base.name)
                vertices.extend((x, y, z))
            else:
                node = base.add_body(name=f"sponge_node_{i}_{j}", pos=[x, y, z],
                                     mass=mass, inertia=[mass * area / 6] * 3,
                                     explicitinertial=True, gravcomp=1)
                if min(x, length - x) < SHOULDER:
                    node.add_joint(type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0],
                                   stiffness=SHEAR * area, damping=20, armature=0.03, limited=True,
                                   range=[-0.012, 0.012], solref_limit=[0.01, 1])
                node.add_joint(type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1],
                               stiffness=FOUNDATION * area, damping=35, armature=0.03, limited=True,
                               range=[-0.75 * (z - RADIUS), 0.004], solref_limit=[0.01, 1],
                               solimp_limit=[0.98, 0.998, 0.001, 0.5, 2])
                bodies.append(node.name)
                vertices.extend((0, 0, 0))
            uv.extend((i / nx, j / ny))
            if i < nx and j < ny:
                a = i * (ny + 1) + j
                b = a + ny + 1
                faces.extend((a, b, b + 1, a, b + 1, a + 1))
    spec.add_flex(name="sponge_mat", dim=2, radius=RADIUS, vertbody=bodies,
                  vert=vertices, elem=faces, texcoord=uv,
                  material=_material(spec, length, span, tape_width - ANCHOR),
                  # Membrane stretching couples the spring-supported nodes.
                  elastic2d=2, young=5e4, poisson=0.25, thickness=0.012,
                  selfcollide=mujoco.mjtFlexSelf.mjFLEXSELF_NONE,
                  friction=[0.95, 0.005, 0.0001], priority=1, solref=[0.012, 1])
    spec.add_numeric(name="sponge_cells", data=[nx, ny])


def surface_height(model, data, xy):
    """Intersect a vertical line with the local deformed triangles under the base."""
    nx, ny = model.numeric("sponge_cells").data.astype(int)
    # Course scenes contain a single flex. Its outer corners are pinned.
    points = data.flexvert_xpos.reshape(nx + 1, ny + 1, 3)
    delta = xy - points[0, 0, :2]
    along = points[-1, 0, :2] - points[0, 0, :2]
    across = points[0, -1, :2] - points[0, 0, :2]
    u, v = (delta @ along) / (along @ along), (delta @ across) / (across @ across)
    if not (0 <= u <= 1 and 0 <= v <= 1):
        return 0.0

    # Lip nodes can shear along X by less than one cell. Check adjacent rows too.
    i, j = min(int(u * nx), nx - 1), min(int(v * ny), ny - 1)
    height = 0.0
    for row in range(max(i - 1, 0), min(i + 2, nx)):
        a, b = points[row, j:j + 2]
        c, d = points[row + 1, j:j + 2]
        for p, q in ((c, d), (d, b)):
            e, f, r = p - a, q - a, xy - a[:2]
            det = e[0] * f[1] - e[1] * f[0]
            s, t = (r[0] * f[1] - r[1] * f[0]) / det, (e[0] * r[1] - e[1] * r[0]) / det
            if min(s, t, 1 - s - t) >= -1e-9:
                height = max(height, a[2] + s * e[2] + t * f[2] + RADIUS)
    return height
