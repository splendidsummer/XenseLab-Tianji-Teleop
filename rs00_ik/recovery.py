"""Bounded numerical correction for a single pair of current TCP targets.

The diagnostic runner never publishes poses. A candidate outside tolerance
is explicitly reported as a miss. Strict mode never accepts such a pose.
"""
import ctypes
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation

from pathlib import Path
from .coordinated import Robot, SelfCollision, WRISTS, RAD, SCALE, MOBILITY, POSTURE

HERE = Path(__file__).resolve().parent
HOME = np.array([.66,0.,0.,1.57,-1.13,-1.18,-1.57,-.423,-.147,.298,
               -1.57,-1.13,1.18,-1.57,.423,-.147,-.298])

_array = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
_solve = ctypes.CDLL(str(HERE / 'bounded_qp.so')).solve17
_solve.argtypes = [ctypes.c_int] + [_array]*6
_solve.restype = ctypes.c_int
# Left and right joint position and coupled wrist limits are independent of
# the TCP objective. Stay on the negative J4 branch connected to Home.
STEP = np.r_[.003, 1.05*RAD, .75*RAD, np.full(14, 1.8*RAD)]
ALIGN = np.r_[.0044, np.full(16, 79.*RAD)]
BUFFER = np.r_[.01, .03, .07, np.full(14,.20)]


@dataclass
class Result:
    q: np.ndarray
    mm: float
    deg: float
    reach_mm: float
    body_mm: float
    hands_mm: float
    wrist_margin: float

    @property
    def exact(self):
        return self.mm <= 1. and self.deg <= .5


def residual(pose, target):
    r = target[:,:3,:3] @ pose[:,:3,:3].transpose(0,2,1)
    return np.column_stack((target[:,:3,3]-pose[:,:3,3], Rotation.from_matrix(r).as_rotvec()))


class Recovery:
    def __init__(self):
        self.r = Robot()
        self.c = SelfCollision()
        self.lo, self.hi = self.r.lo.copy(), self.r.hi.copy()
        self.lo[1:3] = np.deg2rad([-50.,-24.])
        self.hi[2] = 24*RAD
        self.lo[[8,15]] = -56.5*RAD
        self.hi[[8,15]] = 56.5*RAD
        # 570 mm corresponds to J4 near -44.5 deg. Verify the actual
        # shoulder-wrist distances with FK on every returned candidate.
        self.hi[[6,13]] = -44.51*RAD
        self.rotation_weight = .001/(.5*RAD)  # metres per radian at the acceptance limits

    def evaluate(self, q, target):
        if not np.isfinite(q).all() or not np.isfinite(target).all():
            raise ValueError('Nonfinite IK input')
        margin = 109. - (WRISTS @ q).max()/RAD
        if (np.any(q < self.lo-1e-9) or np.any(q > self.hi+1e-9) or margin < -1e-8):
            raise ValueError('Joint or coupled wrist limit')
        pose = self.r.kinematics(q)[0]
        reach = self.r.distances().max()
        if not np.isfinite(reach) or reach > .570:
            raise ValueError('Reach limit')
        ids,g,_ = self.c.query(q, .1)
        hand = self.c.hand[ids]
        body_gap = g[~hand].min(initial=.1)
        hand_gap = g[hand].min(initial=.1)
        if not np.isfinite(g).all() or body_gap < .020 or hand_gap < .005:
            raise ValueError('Self-clearance')
        e = residual(pose,target)
        return Result(q, np.linalg.norm(e[:,:3],axis=1).max()*1000,
                      np.linalg.norm(e[:,3:],axis=1).max()/RAD,
                      reach*1000, body_gap*1000, hand_gap*1000, margin)

    def update(self, q, target, lo, hi, preference, damping, clearance=.021, rotation_scale=1.):
        pose,J = self.r.kinematics(q)
        e = residual(pose,target)
        J[:,3:] *= self.rotation_weight*rotation_scale
        e[:,3:] *= self.rotation_weight*rotation_scale
        J = J.reshape(12,17)
        ids,g,grad = self.c.query(q,.065)
        A = np.vstack((WRISTS,-grad))
        ub = np.r_[hi-q,109.*RAD-WRISTS@q,
                   g-np.where(self.c.hand[ids],.006,clearance)]
        lb = np.r_[lo-q,np.full(len(A),-1.e6)]
        w = damping/MOBILITY**2
        H = J.T@J+np.diag(w)
        f = -J.T@e.ravel()-w*preference
        if not all(np.isfinite(x).all() for x in (H,f,A,ub,lb)):
            raise ValueError('Nonfinite correction problem')
        dq = np.empty(17)
        status = _solve(len(ub),H,f,A,ub,lb,dq)
        if status != 1 or not np.isfinite(dq).all():
            raise ValueError(f'No bounded correction ({status})')
        return q+dq

    def initial(self, target):
        # No warm start from a future target, a logged joint plan, or feedback.
        low, high = np.maximum(self.lo,HOME-ALIGN), np.minimum(self.hi,HOME+ALIGN)
        step = np.r_[.03,np.full(16,.23)]
        best = None
        score = np.inf
        # If both ordinary seeds miss, try a yawed start and balance the
        # normalized residuals. Never trade a valid first pose for a miss.
        yawed = HOME.copy()
        yawed[2] = -22.*RAD
        for seed,adaptive in ((HOME,False),(POSTURE,False),(yawed,True)):
            if adaptive and best is not None and best.exact:
                break
            q = np.clip(seed,low,high)
            scale = 1.
            if adaptive:
                step[1:] = .32
            for _ in range(25 if adaptive else 36):
                try:
                    cand = self.update(q,target,np.maximum(low,q-step),np.minimum(high,q+step),
                                       HOME-q,1.e-6,rotation_scale=scale)
                except ValueError:
                    break
                change = max(abs(q-cand))
                q = cand
                try:
                    result = self.evaluate(q,target)
                except ValueError:
                    continue
                error = result.mm**2+(self.rotation_weight*1000*result.deg*RAD)**2
                if adaptive:
                    ratio = (2*result.deg+.05)/(result.mm+.05)
                    scale = np.clip(scale*np.sqrt(ratio),.45,2.5)
                if best is None or result.exact != best.exact:
                    prefer = best is None or result.exact
                elif adaptive and not result.exact:
                    prefer = error < score and result.mm <= best.mm and result.deg <= best.deg
                else:
                    prefer = error < score
                if prefer:
                    best,score = result,error
                if error < .001 or change < 1.e-5:
                    break
        if best is None:
            raise ValueError('No admissible first posture')
        return best

    def refine(self, q, delta, target, right_j5=None):
        lo,hi = np.maximum(self.lo,q-STEP),np.minimum(self.hi,q+STEP)
        repel = np.maximum(self.lo+BUFFER-q,0)-np.maximum(q-self.hi+BUFFER,0)
        preference = .004*(POSTURE-q)+.45*delta+.05*repel
        preference[1] -= .01*q[1]
        # Bias forearm rotation in the redundant directions before J6/J7
        # saturate. This soft preference never modifies the TCP objective.
        if right_j5 is not None:
            preference[14] += .013*(right_j5-q[14])
        # Use a damped first correction. Refine in the same trust region
        # when the first-order Jacobian or the nearby hull normals change.
        x = q
        best = None
        score = np.inf
        rotation_scale = 1.
        for i in range(3):
            try:
                x = self.update(x,target,lo,hi,preference+q-x,
                                .00016 if i==0 else .000025,rotation_scale=rotation_scale)
                result = self.evaluate(x,target)
            except ValueError:
                continue
            error = max(result.mm,2*result.deg)
            if error < score:
                best,score = result,error
            if score < .5:
                break
            # Equalize the two normalized residuals when one dominates.
            # Keep the previous answer unless the worst residual improves.
            ratio = (2*result.deg+.05)/(result.mm+.05)
            rotation_scale = np.clip(rotation_scale*np.sqrt(ratio),.45,2.5)
            if i>=1 and score>3.:
                break
        if best is None:
            raise ValueError('No admissible step')
        return best


class TrackingMiss(ValueError):
    """No answer meeting both TCP tolerances. A strict stream ends here."""


class OnlineIK:
    """Use the active SDK branch first, then bounded updates from its last pose.

    No future targets or clock information are available to this class.
    Strict mode latches any failure. Approximate results are only available
    to the explicitly selected non-publishing diagnostic.
    """
    recovery_type = Recovery

    def __init__(self, seed, target, params, *, diagnostic=False, right_j5_deg=None):
        from .coordinated import CoordinatedScheme5
        self.diagnostic = diagnostic
        self.right_j5 = self.alternate_j5 = None
        if right_j5_deg is not None:
            self.right_j5, self.alternate_j5 = np.deg2rad(right_j5_deg)
        self.recovery = self.recovery_type()
        self.first = None
        self.sdk = None
        self.q = None
        self.delta = np.zeros(17)
        self.stopped = False
        self.reason = ''
        try:
            self.sdk = CoordinatedScheme5(seed, target, **params)
        except (ValueError, RuntimeError) as error:
            if ('no legal IK solution at the first frame' not in str(error)
                    and str(error) != 'No UMI initial elbow solution'):
                raise
            self.reason = str(error)
            self.first = self.recovery.initial(target)

    def close(self):
        if self.sdk is not None:
            self.sdk.close()
            self.sdk = None
        self.stopped = True

    def step(self, target, previous, dt):
        if self.stopped:
            raise RuntimeError('Stopped IK stream')
        self.stopped = True
        if (target.shape != (2,4,4) or not np.isfinite(target).all() or
                previous.shape != target.shape or not np.isfinite(previous).all() or dt != .005):
            raise ValueError('Invalid target or filter period')
        result = None
        if self.sdk is not None and self.q is not None and self.right_j5 is not None:
            # Start from the checked SDK pose, before a branch becomes trapped.
            self.reason = 'proactive right J5 preference'
        if self.sdk is not None and not self.reason:
            try:
                self.sdk.step(target,previous,dt)
            except ValueError as error:
                if self.q is None or not str(error).startswith((
                    'UMI no legal continuous elbow candidate ', 'UMI joint or coupled wrist limit',
                    'UMI reach', 'UMI self-clearance', 'UMI finger FK mismatch')):
                    raise
                self.reason = str(error)
            if self.sdk.fail1 or self.sdk.fail2:
                raise RuntimeError('SDK failure')
            if not self.reason:
                result = self.recovery.evaluate(self.sdk.q,target)
        if result is None:
            if self.q is None:
                result = self.recovery.evaluate(self.first.q,target)
            else:
                result = self.recovery.refine(self.q,self.delta,target,self.right_j5)
        if not result.exact and not self.diagnostic:
            raise TrackingMiss(f'TCP error {result.mm:.4f} mm / {result.deg:.4f} deg')
        if not result.exact and self.alternate_j5 is not None:
            # Only the non-publishing diagnostic can reach this branch.
            # Explore the opposite forearm posture after losing tracking.
            self.right_j5, self.alternate_j5 = self.alternate_j5, None
        if self.q is not None:
            self.delta = result.q-self.q
            if self.reason and np.any(abs(self.delta)>STEP+1e-8):
                raise ValueError('Excessive correction step')
        self.q = result.q.copy()
        self.stopped = False
        return result
