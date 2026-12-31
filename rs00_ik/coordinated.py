"""Scheme 5 for mirrored-v1 episodes. Coordinate the torso and elbow planes before SDK arm IK."""
import mujoco as mj
import numpy as np

from .collision import SelfCollision
from .robot import Robot, pose_error
from .scheme5_reach import Scheme5, sdk_target

RAD = np.pi / 180.
SCALE = np.array([1000.] + [1 / RAD] * 16)
# Work in weighted radians. Scaling the lift relates vertical and angular motion.
MOBILITY = np.array([.23, .65, .85] + [1., 1., 1., 1., 1., 1., 1.] * 2)
# Four signed inequalities per arm model 1.025 |J6| + |J7| in all quadrants.
WRIST_BUFFER = 22.  # degrees below the Scheme 5 acceptance threshold
WRISTS = np.zeros((8, 17))
for side in range(2):
    for k, (a, b) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        WRISTS[4*side+k, 8+7*side:10+7*side] = (1.025*a, b)
# Soft preferences in the five redundant directions. Wrists prefer neutral.
POSTURE = np.array([605, -3, 0, 120, -60, -75, -104, -30, 0, 0,
                              -120, -60, 75, -104, 30, 0, 0]) / SCALE


class CoordinatedScheme5(Scheme5):
    def __init__(self, seed, target, reach=570., *, body_mm_deg=(662.5,0.,8.), elbow_deg=(313.,107.)):
        # For both checked starts the UMI transition requires lift within 5 mm
        # and angle changes below 80 degrees. Only the redundancy is initialized.
        initial = seed.copy()
        initial[:3] = np.array(body_mm_deg)/SCALE[:3]
        super().__init__(initial, target, reach)
        try:
            self.robot = Robot()
            self.collision = SelfCollision()
            self.elbows = [self.robot.model.body('Link4_'+s).id for s in 'LR']
            self.lo = np.concatenate((self.kin.lo, *self.kin.arms.lo)) / SCALE
            self.hi = np.concatenate((self.kin.hi, *self.kin.arms.hi)) / SCALE
            self.phi = np.radians(elbow_deg)
            for s, B in enumerate(self.kin.bases(self.body)):
                local = np.linalg.inv(B) @ sdk_target(target)[s]
                q = self.kin.arms.solve(s, local, self.arms[s], self.phi[s])
                if q is None:
                    raise ValueError('No UMI initial elbow solution')
                self.arms[s] = q
            self.q = self._q()
            self.initial = True
            self.delta = np.zeros(17)
            self.limit_mat = np.vstack([np.eye(17), -np.eye(17), WRISTS])
            self.wrist_limit = 110.5 - self.kin.arms.margin
            self.bounds = np.r_[self.hi, -self.lo, np.full(8, self.wrist_limit*RAD)]
            buf = np.array([8., 1., 2.] + [6.]*14)/SCALE
            self.buffer = np.r_[buf, buf, np.full(8, WRIST_BUFFER*RAD)]
            self.buffer[1] = 0.  # Upright torso is allowed.
            self._check(self.q, target)
        except Exception:
            self.close()
            raise

    def _check(self, q, target):
        if not np.isfinite(target).all() or not np.isfinite(q).all():
            raise ValueError('Non-finite UMI solution or target')
        if np.max(self.limit_mat @ q - self.bounds) > 1e-9:
            raise ValueError('UMI joint or coupled wrist limit')
        pose, _ = self.robot.kinematics(q)
        if max(self.robot.distances())*1000 > self.reach:
            raise ValueError('UMI reach')
        for p, t in zip(pose, target):
            e = pose_error(p, t)
            if np.linalg.norm(e[:3]) > .001 or np.linalg.norm(e[3:]) > .5*RAD:
                raise ValueError('UMI finger FK mismatch')
        ids, gaps, _ = self.collision.query(q, .026)
        if not np.isfinite(gaps).all() or np.any(gaps < np.where(self.collision.hand[ids], .005, .020)):
            raise ValueError('UMI self-clearance')

    def _predict(self, target, body_prior):
        r, q = self.robot, self.q
        poses, J = r.kinematics(q)
        err = np.concatenate([pose_error(p, t) for p, t in zip(poses, target)])
        # 12 task coordinates leave five independent ways to change posture.
        u, d, vt = np.linalg.svd(J.reshape(12, 17)*MOBILITY, full_matrices=True)
        if d[-1] < 1e-7:
            raise ValueError('Singular UMI hand Jacobian')
        task = vt[:12].T @ ((u.T @ err)/d)
        null = vt[12:].T
        direction = .004*(POSTURE-q)
        direction[1] *= 5.
        direction[:3] += .001*(body_prior/SCALE[:3]-q[:3])
        free = null.T @ ((.45*self.delta + direction)/MOBILITY)
        delta = MOBILITY*(task + null @ free)
        basis = MOBILITY[:, None]*null
        # Slow motion towards each boundary and push back before the hard stop.
        gap = self.bounds - self.limit_mat @ q - self.buffer
        lim = np.where(gap > 0., .045, .015)*gap
        rows = [self.limit_mat]
        bounds = [lim]
        ids, g, grad = self.collision.query(q, .080)
        rows.append(-grad)
        bounds.append(.034*(g-np.where(self.collision.hand[ids], .018, .0267)))
        for shoulder, wrist, dist in zip(r.shoulder, r.wrist, r.distances()):
            if dist < .5:
                continue
            jac = []
            for link in (wrist, shoulder):
                jp = np.empty((3, r.model.nv))
                mj.mj_jacBody(r.model, r.data, jp, None, link)
                jac.append(jp[:, r.dofs])
            axis = (r.data.xpos[wrist]-r.data.xpos[shoulder])/dist
            rows.append((axis @ (jac[0]-jac[1]))[None])
            bounds.append([.06*(self.reach*.001-.0004-dist)])
        A = np.vstack(rows)
        b = np.concatenate(bounds)
        return q + delta + basis @ self._project(A @ basis, A @ delta - b)

    @staticmethod
    def _project(G, excess):
        """Reduce predicted constraint excess in the five free directions.

        Fit active boundary normals together, dropping negative multipliers.
        Regularization softens the prediction near opposing normals. Final SDK
        poses must still pass the exact checks irrespective of convergence.
        """
        norm = np.sqrt(np.sum(G*G, axis=1)+1e-6)
        G = G/norm[:, None]
        excess /= norm
        corr = np.zeros(5)
        active = []
        for _ in range(12):
            err = excess + G @ corr
            err[active] = -np.inf
            k = np.argmax(err)
            if err[k] <= 1.e-6:
                break
            active.append(k)
            while active:
                sub = G[active]
                weights = np.linalg.solve(sub @ sub.T + 7.e-4*np.eye(len(active)), excess[active])
                if np.min(weights) >= 0:
                    corr = -sub.T @ weights
                    break
                active.pop(np.argmin(weights))
            else:
                corr.fill(0.)
        return corr

    def _solve(self, predicted, T):
        # Express the predicted elbow plane in Scheme 5's shoulder-wrist basis.
        r = self.robot
        r.data.qpos[r.qpos] = predicted
        mj.mj_kinematics(r.model, r.data)
        body = np.clip(predicted[:3]*SCALE[:3], self.kin.lo, self.kin.hi)
        body = self.body + np.clip(body-self.body, -np.array(self.args.body_step), self.args.body_step)
        angles, arms = [], []
        for i, B in enumerate(self.kin.bases(body)):
            local = np.linalg.inv(B) @ T[i]
            v, w = self.kin.arms.basis(local)
            e = B[:3,:3].T @ (r.data.xpos[r.shoulder[i]] - r.data.xpos[self.elbows[i]])
            phi = np.arctan2(e @ w, e @ v)
            best = None
            for off in (0., -.1, .1, -.25, .25, -.5, .5, -1., 1.):
                a = phi + off*RAD
                q = self.kin.arms.solve(i, local, self.arms[i], a)
                if q is None or not np.isfinite(q).all():
                    continue
                step = np.max(np.abs(q-self.arms[i]))
                if step > self.args.step_limit_deg:
                    continue
                used = 1.025*abs(q[5]) + abs(q[6])
                penalty = max(0., used - (self.wrist_limit - WRIST_BUFFER))
                score = step + .25*abs(off) + 2.*penalty
                if best is None or score < best[0]:
                    best = (score, a, q)
                if off == 0. and penalty == 0.:
                    break
            if best is None:
                raise ValueError('UMI no legal continuous elbow candidate ' + 'LR'[i])
            angles.append(best[1])
            arms.append(best[2])
        return body, angles, arms

    def step(self, target, target_prev, dt):
        if self.initial:
            self.initial = False
            self._check(self.q, target)
            return np.zeros(17)
        T = sdk_target(target)
        prior = self.sdk.solve(self.body, *T[:, :3, 3])
        if self.fail2:
            raise RuntimeError('UMI torso SDK timeout')
        predicted = self._predict(target, self.body if prior is None else prior)
        body, phi, arms = self._solve(predicted, T)
        q = np.concatenate((body, *arms)) / SCALE
        self._check(q, target)
        self.delta = q - self.q
        self.q, self.body, self.phi, self.arms = q, body, phi, arms
        self.qd_prev = self.delta / dt
        return self.qd_prev.copy()
