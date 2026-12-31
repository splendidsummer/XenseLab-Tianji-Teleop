"""Causal, non-publishing reserve posture IK for P1 / RS00."""
import numpy as np
from .adaptive import BalancedRecovery, aligned
from .recovery import STEP, BUFFER, RAD, POSTURE, WRISTS, OnlineIK


class ReserveRecovery(BalancedRecovery):
    def __init__(self, posture, clearance):
        super().__init__()
        self.posture = posture
        self.clearance = clearance

    def bounds(self, q, delta, lo, hi, iteration):
        return lo, hi

    def refine(self, q, delta, target, right_j5=None):
        lo = np.maximum(self.lo, q-STEP)
        hi = np.minimum(self.hi, q+STEP)
        # Steer the redundant coordinates before elbow flexion, reach or wrist
        # limits constrain both hands. Saturate the bias relative to each step.
        repel = np.maximum(self.lo+BUFFER-q,0)-np.maximum(q-self.hi+BUFFER,0)
        wrist = WRISTS.T @ np.maximum(WRISTS@q-85*RAD, 0.)
        bias = .009*(self.posture-q)+.065*repel-.04*wrist
        bias[:3] += .014*(self.posture[:3]-q[:3])
        ref = q + .68*delta + np.clip(bias,-.22*STEP,.22*STEP)
        x, scale = q, 1.
        best, score = None, np.inf
        for k,damping in enumerate((.00022,.000024,.000003,.0000005,.0000001)):
            lower, upper = self.bounds(q,delta,lo,hi,k)
            try:
                x = self.update(x,target,lower,upper,ref-x,damping,
                                clearance=self.clearance if k<2 else .02004,
                                rotation_scale=scale)
                result = self.evaluate(x,target)
            except ValueError:
                continue
            error = max(result.mm,2*result.deg)
            if error < score:
                best, score = result, error
            if score < .5 or (k and score <= 1.):
                break
            scale = np.clip(scale*np.sqrt((2*result.deg+.01)/(result.mm+.01)),.25,4.)
        if best is None:
            raise ValueError('No admissible step')
        return best


class ReserveIK(OnlineIK):
    """Use the bounded arm/torso QP from the first target, including at rest."""
    recovery_type = ReserveRecovery

    def __init__(self, seed, target, params, *, lift=.445, pitch=-8., yaw=0.,
                 forearm=35., clearance=.02535):
        posture = POSTURE.copy()
        posture[:3] = (lift,pitch*RAD,yaw*RAD)
        posture[[7,14]] = (-forearm*RAD,forearm*RAD)
        self.recovery = self.recovery_type(posture,clearance)
        self.sdk = self.q = self.right_j5 = self.alternate_j5 = None
        self.delta = np.zeros(17)
        self.stopped = self.diagnostic = False
        self.reason = 'reserve'
        self.first = self.recovery.initial(target)
        if not aligned(self.first.q):
            raise ValueError('Outside Home alignment')
