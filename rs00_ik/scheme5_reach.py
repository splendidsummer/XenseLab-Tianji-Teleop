"""Optional Gento SDK 00040701 kinematics adapter. No robot transport."""
import argparse
import configparser
import multiprocessing as mp
import os
import sys

import numpy as np

from .robot import finger_to_sdk as sdk_target

SHOULDER = np.array([0.0, 0.0, 174.5])
WRIST_TO_FLANGE_MM = 95.0


class ArmIK:
    """SDK kinematics for both arms with elbow-angle tracking."""

    def __init__(self, args: argparse.Namespace) -> None:
        sys.path.insert(0, args.sdk_dir)
        from PYTHON_SDK.GentoRobot import FX_InvKineSolverParams, GentoRobot

        self.Params = FX_InvKineSolverParams
        cfg = configparser.ConfigParser(interpolation=None)
        if not cfg.read(args.arm_ini, encoding="utf-8-sig"):
            raise FileNotFoundError(args.arm_ini)
        self.robot = GentoRobot()
        self.robot.kine_log_level(0)
        self.hi, self.lo = [], []
        for arm in range(2):
            def row(section, keys):
                return [cfg.getfloat(f"R.A{arm}.{section}", k) for k in keys]

            dh = [row(s, ["Alpha", "A", "D", "Theta"]) for s in [*(f"L{j}.DH" for j in range(7)), "FLANGE"]]
            pnva = [row(f"L{j}.BASIC", ["LimitPos", "LimitNeg", "VelMax", "AccMax"]) for j in range(7)] + [[0] * 4]
            bd = [row("CTRL", [f"BD67{q}{j}" for j in range(3)]) for q in ("PP", "NP", "NN", "PN")]
            ret = self.robot.init_single_arm_manual(
                arm, cfg.getint(f"R.A{arm}.BASIC", "Type"), dh, pnva, bd,
                [0] * 3, [0] * 7, [[0] * 3] * 7, [[0] * 6] * 7)
            if ret != 0:
                raise RuntimeError(f"init_single_arm_manual({arm}) returned {ret}")
            hi = np.array([r[0] for r in pnva[:7]])
            lo = np.array([r[1] for r in pnva[:7]])
            hi[5], lo[5] = min(hi[5], args.j6_limit_deg), max(lo[5], -args.j6_limit_deg)
            self.hi.append(hi - args.margin_deg)
            self.lo.append(lo + args.margin_deg)
        self.margin = args.margin_deg
        self.step_limit = args.step_limit_deg
        self._params = self.Params()

    def fk(self, arm: int, q_deg: np.ndarray) -> np.ndarray:
        T = self.robot.forward_kinematics(arm, [float(x) for x in q_deg])
        if isinstance(T, int):
            raise RuntimeError(f"FK failed arm {arm} code {T}")
        return np.asarray(T, dtype=np.float64)

    def legal(self, arm: int, q: np.ndarray) -> bool:
        if np.any(q > self.hi[arm]) or np.any(q < self.lo[arm]):
            return False
        return abs(q[6]) + 1.025 * abs(q[5]) <= 110.5 - self.margin

    @staticmethod
    def basis(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        u = T[:3, 3] - WRIST_TO_FLANGE_MM * T[:3, 2] - SHOULDER
        u /= np.linalg.norm(u)
        v = np.array([0.0, 0.0, -1.0]) + u * u[2]
        if np.linalg.norm(v) < 1e-6:
            v = np.array([1.0, 0.0, 0.0]) - u * u[0]
        v /= np.linalg.norm(v)
        return v, np.cross(u, v)

    def solve(self, arm: int, T: np.ndarray, ref: np.ndarray, phi: float) -> np.ndarray | None:
        v, w = self.basis(T)
        d = np.cos(phi) * v + np.sin(phi) * w
        p = self._params
        p.m_Input_IK_TargetTCP[:] = [float(x) for x in T.ravel()]
        p.m_Input_IK_RefJoint[:] = [float(x) for x in ref]
        p.m_Input_IK_ZSPType = 1
        p.m_Input_IK_ZSPPara[:3] = [float(x) for x in d]
        if isinstance(self.robot.inverse_kinematics(arm, p), int):
            return None
        q = np.array(p.m_Output_RetJoint[:7], dtype=np.float64)
        if not self.legal(arm, q):
            return None
        Tq = self.fk(arm, q)
        rot = np.degrees(np.arccos(np.clip((np.trace(Tq[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
        if np.linalg.norm(Tq[:3, 3] - T[:3, 3]) > 1.0 or rot > 0.5:
            return None
        return q

    def start_phi(self, arm: int, T: np.ndarray, q_near: np.ndarray) -> tuple[float, np.ndarray]:
        best = (np.inf, 0.0, None)
        for phi in np.radians(np.arange(0, 360, 1)):
            q = self.solve(arm, T, q_near, phi)
            if q is not None and np.abs(q - q_near).max() < best[0]:
                best = (np.abs(q - q_near).max(), phi, q)
        if best[2] is None:
            raise RuntimeError(f"arm {arm}: no legal IK solution at the first frame")
        return best[1], best[2]

class WholeBody:
    def __init__(self, args: argparse.Namespace) -> None:
        self.arms = ArmIK(args)
        self.robot = self.arms.robot
        self.lo = np.array([args.lift_mm[0], args.pitch_deg[0], args.yaw_deg[0]])
        self.hi = np.array([args.lift_mm[1], args.pitch_deg[1], args.yaw_deg[1]])

    def bases(self, body: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        out = self.robot.skye_body_forward_kinematics([float(x) for x in body])
        if isinstance(out, int):
            raise RuntimeError(f"body FK failed {out} body={body}")
        return np.asarray(out[0]), np.asarray(out[1])

    def hands(self, body: np.ndarray, qL: np.ndarray, qR: np.ndarray) -> list[np.ndarray]:
        B = self.bases(body)
        return [B[0] @ self.arms.fk(0, qL), B[1] @ self.arms.fk(1, qR)]


def _sdk_worker(args, conn) -> None:
    sys.path.insert(0, args.sdk_dir)
    from PYTHON_SDK.GentoRobot import GentoRobot

    robot = GentoRobot()
    robot.kine_log_level(0)
    while True:
        msg = conn.recv()
        if msg[0] == "cond":
            robot.set_skye_body_condition(*msg[1])
            conn.send(None)
        elif msg[0] == "ik":
            out = robot.skye_body_inverse_kinematics_with_ref(*msg[1])
            conn.send(None if isinstance(out, int) else list(out))
        else:
            return


class SdkBodyIK:
    """``skye_body_inverse_kinematics_with_ref`` in a worker process with a timeout."""

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.ctx = mp.get_context("fork")
        self.cond = None
        self.timeouts = 0
        self._start()

    def _start(self) -> None:
        self.conn, child = self.ctx.Pipe()
        self.proc = self.ctx.Process(target=_sdk_worker, args=(self.args, child), daemon=True)
        self.proc.start()
        if self.cond is not None:
            self.conn.send(("cond", self.cond))
            self.conn.recv()

    def set_condition(self, std_body, k_body, len_l, len_r) -> None:
        self.cond = ([float(x) for x in std_body], [float(x) for x in k_body], float(len_l), 1.0, float(len_r), 1.0)
        self.conn.send(("cond", self.cond))
        self.conn.recv()

    def solve(self, ref: np.ndarray, pos_l: np.ndarray, pos_r: np.ndarray) -> np.ndarray | None:
        self.conn.send(("ik", ([float(x) for x in ref], [float(x) for x in pos_l], [float(x) for x in pos_r])))
        if self.conn.poll(self.args.sdk_timeout_ms / 1000.0):
            out = self.conn.recv()
            return None if out is None else np.asarray(out, dtype=float)
        self.timeouts += 1
        self.proc.kill()
        self.proc.join()
        self._start()
        return None

    def close(self) -> None:
        try:
            self.conn.send(("quit",))
        except Exception:
            pass
        self.proc.kill()


class Scheme5:
    def __init__(self, q0, target0, reach=570.):
        try:
            sdk_dir = os.environ["GENTO_SDK_DIR"]
            arm_ini = os.environ["GENTO_ARM_INI"]
        except KeyError as exc:
            raise RuntimeError("Adaptive and Buffered require GENTO_SDK_DIR and GENTO_ARM_INI") from exc
        self.args = argparse.Namespace(
            sdk_dir=sdk_dir, arm_ini=arm_ini, j6_limit_deg=58., margin_deg=1.5,
            step_limit_deg=6., lift_mm=(430., 665.), pitch_deg=(-50., 0.),
            yaw_deg=(-24., 24.), body_step=(3., 1.5, 1.5),
            sdk_k_body=[1., 1., 1.], sdk_timeout_ms=200.,
        )
        self.kin = WholeBody(self.args)
        self.body = np.clip(np.r_[q0[0] * 1000, np.degrees(q0[1:3])], self.kin.lo, self.kin.hi)
        T = sdk_target(target0); self.arms = []; self.phi = []; lens = []
        for i, B in enumerate(self.kin.bases(self.body)):
            phi, q = self.kin.arms.start_phi(i, np.linalg.inv(B) @ T[i], np.degrees(q0[3+7*i:10+7*i]))
            self.phi.append(phi); self.arms.append(q)
            lens.append(np.linalg.norm(T[i, :3, 3] - B[:3, 3] - 174.5 * B[:3, 2]))
        self.sdk = SdkBodyIK(self.args)
        self.sdk.set_condition(self.body, self.args.sdk_k_body, *lens)
        self.reach = reach
        self.q = self._q(); self.qd_prev = np.zeros(17); self.fail1 = 0

    @property
    def fail2(self):
        return self.sdk.timeouts

    def _q(self):
        return np.r_[self.body[0] / 1000, np.radians(self.body[1:]), np.radians(np.asarray(self.arms).ravel())]

    def close(self):
        self.sdk.close()
