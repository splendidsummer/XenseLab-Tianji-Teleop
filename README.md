# XenseLab-Tianji-Teleop

This branch includes the [RS00 offline solver](#rs00-inverse-kinematics) and a design for live Tianji teleoperation using [PlaCo](https://placo.readthedocs.io/en/latest/).

## Pose tracking

The controller should follow the operator’s target position and orientation while
allowing some tracking error. For example, if the operator reaches beyond the
robot’s workspace, the end effector should get as close as possible while
respecting joint and velocity limits.

Use a [PlaCo frame task](https://placo.readthedocs.io/en/latest/kinematics/position_orientation_frame_task.html)
with [soft priority](https://placo.readthedocs.io/en/latest/kinematics/concepts.html)
so the solver can minimize pose error while satisfying those limits. Tune the
position and orientation weights independently. These weights express relative
priorities and do not set a maximum tracking error.

## Visualization

Use RViz for live teleoperation visualization. Display the robot model using
measured joint states. Overlay two labeled sets of coordinate axes in the same
fixed frame, one for the operator’s target pose and one for the measured
end-effector pose. The gap between their origins shows position error, and the
difference in axis directions shows orientation error.

## RS00 inverse kinematics

[Solver history and test results](docs/solver-history.md) · [307-episode comparison](docs/flip307.csv)

The `rs00_ik` package evaluates dual-arm fingertip targets for a fixed-base Skye
M6 with RS00 grippers. It implements the SDK and DAQP experiments summarized
in the report. PlaCo and RViz above describe the teleoperation design.
This package has no ROS publisher or robot transport.

### Run offline on Linux

Use Python 3.10+, a C compiler, Bash, curl, tar and sha256sum. From the repository root run

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
bash build_qp.sh
python demo.py
python -m unittest -v test_solver
```

The build downloads the pinned DAQP 0.12.1 source distribution and checks its
SHA-256 before compiling. For an offline build set `DAQP_ARCHIVE` to the
absolute path of that source tarball. The demo generates 101 synthetic
targets using the bundled model. The tests cover tracking, failure handling
and the saved scorecard. Original recordings are excluded.

### Solver profiles

| Class | Behavior | Dependencies |
|---|---|---|
| `ReserveIK` | Bounded whole-body optimization from the first pose, with a preference for spare joint range | Bundled model and DAQP |
| `MotionIK` | Reserve with tighter initial shoulder steps and a preference for velocity continuity | Same as Reserve |
| `AdaptiveIK` | Start with coordinated Scheme 5, then use bounded recovery when needed | Also requires Gento SDK |
| `BufferedIK` | Use whole-body correction early with a 25.35 mm body clearance objective | Also requires Gento SDK |

For the optional SDK profiles set `GENTO_SDK_DIR` to the local SDK 00040701
directory containing `PYTHON_SDK` and `GENTO_ARM_INI` to the full path of the
matching `GentoSkye-V3.0_M6SC-696-V4.0.ini`. The SDK and controller configuration
are external dependencies. The torso worker uses Linux multiprocessing with fork.

### Target and result conventions

[demo.py](demo.py) shows the call sequence. Each input is a float64 array of
shape `(2, 4, 4)` containing left and right homogeneous fingertip transforms
in the robot base frame, with translations in metres. Supply valid rotations
and apply any tracker-to-tool conversion before calling the solver.
Initialize with the first target and pass it again for the first step.
The reference replay samples targets at 50 Hz with a 5 ms internal filter
step. Pass `0.005` to `step` to preserve that convention.

The output `result.q` contains lift in metres followed by waist pitch and
yaw, left J1–J7 and right J1–J7 in radians. `result.mm` and `result.deg`
report worst-hand model errors. A rejected target stops the stream. Close
the solver in a `finally` block. Use a new solver for a new sequence.

The output is an IK estimate. The historical path tests used separate
interpolation, acceleration, clearance and braking checks. This package
does not evaluate external obstacles, servo response or real-time deadlines.

### Sources

The [SDK project](https://github.com/HengdongTech/tianji_gento_skye_sdk/tree/22701ff)
provided the original Scheme 5 and model utilities. The bundled URDF and
convex hulls describe the RS00 assembly used in the offline tests.
See the [RS00 notice](rs00_ik/urdf/RS00-LICENSE.txt),
[robosuite notice](rs00_ik/urdf/robosuite.txt) and
[DAQP license](rs00_ik/DAQP-LICENSE.txt).
