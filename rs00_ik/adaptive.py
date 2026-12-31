"""Non-publishing online IK candidate. A step never sees future poses or a joint plan."""
import numpy as np
from .coordinated import RAD, WRISTS, SCALE, POSTURE
from .recovery import Recovery, OnlineIK, HOME, STEP, BUFFER


def aligned(q):
    distance = abs(q-HOME)*SCALE
    return distance[0] < 5. and distance[1:].max() < 80.


class BalancedRecovery(Recovery):
    def initial(self, target):
        # The ordinary bounded solver already tries Home, a nominal posture and
        # negative yaw. Retain every valid answer before trying more branches.
        try:
            best = super().initial(target)
        except ValueError as exc:
            if str(exc) != 'No admissible first posture':
                raise
            best = None
        if best is not None and best.exact and aligned(best.q):
            return best

        # Stay inside the original strict 5 mm / 80 degree approach envelope.
        radius = np.r_[.00495, np.full(16,79.9*RAD)]
        low, high = np.maximum(self.lo,HOME-radius), np.minimum(self.hi,HOME+radius)
        trust = np.r_[.01,np.full(16,.30)]
        for yaw,turn in ((22.,0.),(-18.,-45.),(12.,45.),(0.,-60.)):
            q = HOME.copy()
            q[2] = yaw*RAD
            q[[7,14]] += np.array([turn,-turn])*RAD
            q = np.clip(q,low,high)
            scale = 1.
            for _ in range(24):
                try:
                    x = self.update(q,target,np.maximum(low,q-trust),np.minimum(high,q+trust),
                                    HOME-q,3.e-7,clearance=.02025,rotation_scale=scale)
                except ValueError:
                    break
                change = np.max(abs(x-q))
                q = x
                try:
                    result = self.evaluate(q,target)
                except ValueError:
                    continue
                if result.exact and aligned(q):
                    return result
                if best is None or max(result.mm,2*result.deg) < max(best.mm,2*best.deg):
                    best = result
                scale = np.clip(scale*np.sqrt((2*result.deg+.02)/(result.mm+.02)),.3,3.)
                if change < 1.e-7:
                    break
        if best is None:
            raise ValueError('No admissible first posture')
        return best

    def refine(self, q, delta, target, right_j5=None):
        # Simultaneous lift, torso and arm corrections. Bias away from the four
        # signed facets of each wrist envelope before reaching the hard bound.
        lo,hi = np.maximum(self.lo,q-STEP),np.minimum(self.hi,q+STEP)
        repel = np.maximum(self.lo+BUFFER-q,0)-np.maximum(q-self.hi+BUFFER,0)
        wrist = WRISTS.T @ np.maximum(WRISTS@q - 88.*RAD, 0.)
        preference = .004*(POSTURE-q)+.45*delta+.05*repel-.028*wrist
        preference[1] -= .01*q[1]
        if right_j5 is not None:
            preference[14] += .013*(right_j5-q[14])
        best,score = None,np.inf
        x,scale = q,1.
        for i in range(4):
            try:
                x = self.update(x,target,lo,hi,q+preference-x,
                                (.00016,.000025,.000004,.000001)[i],
                                clearance=.021 if i<2 else .0202,rotation_scale=scale)
                result = self.evaluate(x,target)
            except ValueError:
                continue
            error = max(result.mm,2*result.deg)
            if error < score:
                best,score = result,error
            if score < .5 or (i>=1 and score<=1.):
                break
            scale = np.clip(scale*np.sqrt((2*result.deg+.05)/(result.mm+.05)),.35,3.)
        if best is None:
            raise ValueError('No admissible step')
        return best


class AdaptiveIK(OnlineIK):
    """Keep the deployed SDK branch when admissible. Never re-seed a moving arm."""
    recovery_type = BalancedRecovery

    def __init__(self, seed, target, params):
        super().__init__(seed,target,params)
        if self.sdk is not None and not aligned(self.sdk.q):
            self.sdk.close()
            self.sdk = None
            self.reason = 'SDK start outside Home alignment'
            self.first = self.recovery.initial(target)
        if self.first is not None and not aligned(self.first.q):
            raise ValueError('Outside Home alignment after bounded search')


class BufferedRecovery(BalancedRecovery):
    """Reserve space for the command filter before it can only move arm joints."""
    def update(self, q, target, lo, hi, preference, damping, clearance=.021, rotation_scale=1.):
        return super().update(q,target,lo,hi,preference,damping,
                              clearance=max(clearance,.02535),rotation_scale=rotation_scale)


class BufferedIK(AdaptiveIK):
    """Optional fixed profile chosen before alignment, never a mid-stream restart."""
    recovery_type = BufferedRecovery

    def __init__(self, seed, target, params):
        super().__init__(seed,target,params)
        if self.sdk is not None:
            try:
                first = self.recovery.evaluate(self.sdk.q,target)
            finally:
                self.sdk.close()
                self.sdk = None
            self.reason = 'proactive whole-body clearance'
            self.first = first if first.body_mm>=25.35 else self.recovery.initial(target)
