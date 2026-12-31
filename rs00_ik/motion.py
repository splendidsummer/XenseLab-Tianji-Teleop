"""Non-publishing reserve profile favouring smooth proximal joint motion."""
import numpy as np
from .reserve import ReserveIK, ReserveRecovery
from .recovery import RAD, STEP

PROXIMAL_STEP = STEP.copy()
PROXIMAL_STEP[[3,4,10,11]] = .95*RAD


class MotionRecovery(ReserveRecovery):
    def bounds(self, q, delta, lo, hi, iteration):
        if iteration < 2:
            lo = np.maximum(lo, q-PROXIMAL_STEP)
            hi = np.minimum(hi, q+PROXIMAL_STEP)
        if iteration == 0:
            # The IK sample interval is 20 ms. Bias toward the last velocity
            # but keep zero motion possible at a limit. This is a preference,
            # independent of the controller's mandatory 200 Hz motion checks.
            change = .020**2 * self.r.acc
            center = q+delta
            lo = np.maximum(lo, np.minimum(q, center-change))
            hi = np.minimum(hi, np.maximum(q, center+change))
        return lo, hi


class MotionIK(ReserveIK):
    recovery_type = MotionRecovery

    def __init__(self, seed, target, params):
        super().__init__(seed,target,params,lift=.610,forearm=30.)
        self.reason = 'smooth'
