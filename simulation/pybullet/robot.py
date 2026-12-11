"""Rough policy and Bullet state adapter. No dependencies on the deployment runtime."""

from pathlib import Path

import numpy as np
import onnxruntime as ort
import pybullet as p

THIRD_PARTY = Path(__file__).resolve().parents[2] / "third_party"
URDF = THIRD_PARTY / "robot_lab/source/robot_lab/data/Robots/zsibot/zsl1_description/urdf/zsl1.urdf"
POLICY = THIRD_PARTY / "zsl_deploy/models/rough.onnx"
DT = 0.005
DEFAULT = np.tile(np.array([0.0, 0.8, -1.5], np.float32), 4)
SCALE = np.tile(np.array([0.125, 0.25, 0.25], np.float32), 4)
LO = np.tile(np.array([-0.48, -1.15, -2.9], np.float32), 4) + 1e-3
HI = np.tile(np.array([0.48, 2.97, -0.65], np.float32), 4) - 1e-3


class Robot:
    def __init__(self, xyz, heading):
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        self.session = ort.InferenceSession(str(POLICY), opts, providers=["CPUExecutionProvider"])
        (inp,) = self.session.get_inputs()
        (out,) = self.session.get_outputs()
        if inp.shape[-1] != 45 or out.shape[-1] != 12:
            raise ValueError("rough.onnx requires 45 observations and 12 actions")
        self.input, self.output = inp.name, out.name
        self.body = p.loadURDF(
            str(URDF),
            xyz,
            p.getQuaternionFromEuler([0, 0, heading]),
            flags=p.URDF_USE_INERTIA_FROM_FILE | p.URDF_USE_SELF_COLLISION,
        )
        num = p.getNumJoints(self.body)
        joints = [p.getJointInfo(self.body, i) for i in range(num)]
        names = {j[1].decode(): j[0] for j in joints}
        self.joints = [
            names[f"{leg}_{joint}_JOINT"]
            for leg in ("FAR", "FBL", "RAR", "RBL")
            for joint in ("ABAD", "HIP", "KNEE")
        ]
        self.feet = {
            j[0]: j[12].decode().split("_")[0] for j in joints if j[12].endswith(b"_FOOT_LINK")
        }
        if len(self.feet) != 4:
            raise ValueError("Expected four ZSL-1 foot spheres")
        self.foot_indices = list(self.feet)
        for i in range(-1, num):
            p.setCollisionFilterGroupMask(self.body, i, 2, 3)
            p.changeDynamics(
                self.body, i, lateralFriction=1.0, linearDamping=0.0, angularDamping=0.0
            )
        for i, q in zip(self.joints, DEFAULT):
            p.resetJointState(self.body, i, float(q))
        p.setJointMotorControlArray(self.body, self.joints, p.VELOCITY_CONTROL, forces=[0] * 12)
        inertia = p.getDynamicsInfo(self.body, -1)
        self.to_link = p.invertTransform(*inertia[3:5])
        self.action = np.zeros(12, np.float32)
        self.target = DEFAULT.copy()

    def state(self):
        com, quat = p.getBasePositionAndOrientation(self.body)
        pos, ori = p.multiplyTransforms(com, quat, *self.to_link)
        vel, omega = map(np.asarray, p.getBaseVelocity(self.body))
        # Bullet reports principal-inertia-frame pose and COM velocity.
        rot = np.array(p.getMatrixFromQuaternion(ori)).reshape(3, 3)
        return np.asarray(pos), rot, vel + np.cross(omega, np.asarray(pos) - com), omega

    def angles(self):
        states = p.getJointStates(self.body, self.joints)
        return np.array([s[:2] for s in states]).T

    def infer(self, command, state):
        _, rot, _, omega = state
        q, qd = self.angles()
        obs = np.concatenate(
            [0.25 * (rot.T @ omega), -rot[2], command, q - DEFAULT, 0.05 * qd, self.action]
        )
        self.action = self.session.run(
            [self.output], {self.input: obs.astype(np.float32)[None, :]}
        )[0][0]
        if self.action.shape != (12,) or not np.isfinite(self.action).all():
            raise ValueError("Invalid policy action")
        raw = DEFAULT + SCALE * self.action
        self.target = np.clip(raw, LO, HI)
        return not np.array_equal(raw, self.target)

    def advance(self):
        q, qd = self.angles()
        tau = np.clip(20 * (self.target - q) - 0.7 * qd, -28.0, 28.0)
        p.setJointMotorControlArray(self.body, self.joints, p.TORQUE_CONTROL, forces=tau)
        p.stepSimulation()

    def foot_xy(self):
        return np.array(
            [
                s[4][:2]
                for s in p.getLinkStates(self.body, self.foot_indices, computeForwardKinematics=1)
            ]
        )
