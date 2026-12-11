"""Headless contact and geometry checks. Run with python -m unittest test_course_terrain."""

import math
import unittest

import mujoco
import numpy as np

import course_terrain as course
import policy_sim2sim as sim
import sponge_mat


class CourseTests(unittest.TestCase):
    def test_pad_under_load_and_after_release(self):
        # The 37 N load approximates one quarter of the standing robot's weight.
        for x in (1.35, 0.68, 2.02):  # centre, outbound lip, return lip
            with self.subTest(x=x):
                spec = mujoco.MjSpec()
                spec.option.timestep = sim.SIM_DT
                spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.1])
                probe = spec.worldbody.add_body(pos=[x, 0.018, 0.081])
                probe.add_joint(name="load", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1])
                probe.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.03, 0, 0], mass=37 / 9.81)
                course.build_course_terrain(spec, "sponge")
                model = spec.compile()
                data = mujoco.MjData(model)
                mujoco.mj_forward(model, data)
                rest = data.flexvert_xpos.copy()
                radius = np.linalg.norm(rest[:, :2] - [x, 0.018], axis=1)
                pinned = model.flex_vertbodyid == model.body("sponge_anchor").id
                initial_height = sponge_mat.surface_height(model, data, np.array([x, 0.018]))
                mujoco.mj_step(model, data, nstep=250)
                xyz = data.flexvert_xpos
                depth = rest[:, 2] - xyz[:, 2]
                self.assertGreater(depth.max(), 0.009)
                self.assertGreater(depth[(radius > 0.047) & (radius < 0.10)].max(), 0.001)
                self.assertLess(depth[radius > 0.17].max(), 0.001)
                self.assertLess(sponge_mat.surface_height(model, data, np.array([x, 0.018])),
                                initial_height - 0.003)
                if x != 1.35:
                    self.assertGreater(np.max(abs(rest[:, 0] - xyz[:, 0])), 0.002)
                np.testing.assert_allclose(xyz[pinned], rest[pinned], atol=1e-10)
                data.qfrc_applied[model.joint("load").dofadr[0]] = 74
                mujoco.mj_step(model, data, nstep=50)
                self.assertLess(np.max(abs(data.flexvert_xpos - rest)), 0.001)
                self.assertFalse(data.warning.number.any())

    def test_combined_layouts_with_robot_contacts(self):
        for layout, after_eva, after_sponge in (("straight", 0, 0), ("right-angle", -90, -90),
                                               ("mixed", -90, -45)):
            with self.subTest(layout=layout):
                width = 0.72
                model, qadr, _, _ = sim.load_mujoco("combined", layout, width)
                data = mujoco.MjData(model)
                sim.reset_robot(model, data, qadr)
                for name, heading in (("eva_mat", 0), ("foam_block", after_eva),
                                      ("landing", after_sponge), ("tread_1", after_sponge)):
                    geom = model.geom(name)
                    np.testing.assert_allclose(2 * geom.size[1], width)
                    axis = data.geom_xmat[geom.id].reshape(3, 3)[:, 0]
                    self.assertAlmostEqual(math.degrees(math.atan2(axis[1], axis[0])), heading)

                # Load the actual URDF feet on the rotated surface. This catches
                # regressions where only the floor collides with the flex.
                centre = np.mean(data.flexvert_xpos[[0, -1], :2], axis=0)
                data.qpos[:3] = [*centre, 0.377]
                angle = math.radians(after_eva / 2)
                data.qpos[3:7] = [math.cos(angle), 0, 0, math.sin(angle)]
                mujoco.mj_forward(model, data)
                feet = {g for c in data.contact if max(c.flex) >= 0 for g in c.geom
                        if g >= 0 and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE}
                self.assertEqual(len(feet), 4)
                self.assertAlmostEqual(sim.terrain_height(model, data), sponge_mat.THICKNESS)
                data.qpos[:2] = data.geom_xpos[model.geom("landing").id, :2]
                self.assertAlmostEqual(sim.terrain_height(model, data), course.RAMP_HEIGHT)


if __name__ == "__main__":
    unittest.main()
