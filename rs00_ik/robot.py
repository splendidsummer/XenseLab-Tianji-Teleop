"""Shared robot model, kinematics, and scoring limits."""
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

OFFSET = np.array([0.18048, 0., 0.36213])


def model():
    return mujoco.MjModel.from_xml_path(str(Path(__file__).resolve().parent / 'urdf' / 'Gento_Skye_wbc.urdf'))


@lru_cache(maxsize=1)
def tool_transforms():
    """Fixed RS00 transforms (metres), in L/R order, from the assembled URDF."""
    m = model()
    data = mujoco.MjData(m)
    mujoco.mj_kinematics(m, data)
    tools = np.repeat(np.eye(4)[None], 2, axis=0)
    for tool, side in zip(tools, 'LR'):
        arm = data.body('arm_tcp_' + side)
        finger = data.body('finger_tcp_' + side)
        to_arm = arm.xmat.reshape(3, 3).T
        tool[:3, :3] = to_arm @ finger.xmat.reshape(3, 3)
        tool[:3, 3] = to_arm @ (finger.xpos - arm.xpos)
    inverse = np.linalg.inv(tools)
    tools.flags.writeable = inverse.flags.writeable = False
    return tools, inverse


def sdk_to_finger(arm_mm):
    """SDK arm TCPs in mm -> world RS00 fingertip TCPs in m."""
    arms = np.array(arm_mm, dtype=float, copy=True)
    arms[..., :3, 3] = arms[..., :3, 3] / 1000 + OFFSET
    return arms @ tool_transforms()[0]


def finger_to_sdk(fingers):
    """Remove the full local tool transform before SDK wrist IK or reach checks."""
    arms = np.asarray(fingers) @ tool_transforms()[1]
    arms[..., :3, 3] = (arms[..., :3, 3] - OFFSET) * 1000
    return arms


def pose_error(cur, target):
    return np.concatenate((target[:3, 3] - cur[:3, 3], Rotation.from_matrix(target[:3, :3] @ cur[:3, :3].T).as_rotvec()))


class Robot:
    def __init__(self):
        self.model = model()
        self.data = mujoco.MjData(self.model)
        names = [f'waist_joint_{i}' for i in range(1, 4)] + [f'Joint{i}_{side}' for side in 'LR' for i in range(1, 8)]
        ids = [self.model.joint(name).id for name in names]
        self.qpos = self.model.jnt_qposadr[ids]
        self.dofs = self.model.jnt_dofadr[ids]
        self.tcp = [self.model.body(f'finger_tcp_{s}').id for s in 'LR']
        self.shoulder = [self.model.body(f'Link1_{s}').id for s in 'LR']
        self.wrist = [self.model.body(f'Link6_{s}').id for s in 'LR']
        self.lo = np.r_[.430, np.deg2rad([-60., -28.]), np.tile(np.deg2rad(np.array([-170., -98., -170., -145., -170., -60., -90.]) + 1.5), 2)]
        self.hi = np.r_[.665, np.deg2rad([0., 28.]), np.tile(np.deg2rad(np.array([170., 98., 170., 60., 170., 60., 90.]) - 1.5), 2)]
        self.acc = np.r_[1.5, np.deg2rad([400, 400]), np.deg2rad(np.tile([450, 450, 900, 900, 900, 900, 900], 2))]

    def kinematics(self, q):
        self.data.qpos[self.qpos] = q
        mujoco.mj_kinematics(self.model, self.data)
        mujoco.mj_comPos(self.model, self.data)
        poses = np.zeros((2, 4, 4))
        poses[:, 3, 3] = 1.
        J = np.empty((2, 6, 17))
        for i, body in enumerate(self.tcp):
            poses[i, :3, 3] = self.data.xpos[body]
            poses[i, :3, :3] = self.data.xmat[body].reshape(3, 3)
            jp = np.zeros((3, self.model.nv)); jr = np.zeros((3, self.model.nv))
            mujoco.mj_jacBody(self.model, self.data, jp, jr, body)
            J[i, :3] = jp[:, self.dofs]
            J[i, 3:] = jr[:, self.dofs]
        return poses, J

    def distances(self):
        """Shoulder-to-wrist distances in metres after kinematics()."""
        return np.array([np.linalg.norm(self.data.xpos[a] - self.data.xpos[b]) for a, b in zip(self.shoulder, self.wrist)])
