"""Run the Reserve profile on a small synthetic two-hand motion. No device I/O."""
import numpy as np

from rs00_ik import HOME, ReserveIK, Robot, TargetFilter


def targets():
    robot = Robot()
    for phase in np.linspace(0., np.pi, 101):
        q = HOME.copy()
        q[0] -= .012 * np.sin(phase)**2
        q[[7, 14]] += np.array([.05, -.05]) * np.sin(phase)**2
        yield robot.kinematics(q)[0]


def main():
    stream = targets()
    first = next(stream)
    solver = ReserveIK(HOME, first, {})
    filt = TargetFilter(first, 10.)
    previous = first
    try:
        result = solver.step(first, previous, .005)
        peak = [result.mm, result.deg]
        for i, target in enumerate(stream, start=2):
            goal = filt.step(target, .005)
            result = solver.step(goal, previous, .005)
            peak = np.maximum(peak, [result.mm, result.deg])
            previous = goal
        print(f"{i} targets passed. Peak filtered error {peak[0]:.4f} mm, {peak[1]:.4f} deg.")
    finally:
        solver.close()


if __name__ == "__main__":
    main()
