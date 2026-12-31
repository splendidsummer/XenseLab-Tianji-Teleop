# XenseLab-Tianji-Teleop

Teleoperation for the Tianji robot using [PlaCo](https://placo.readthedocs.io/en/latest/) for inverse kinematics.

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
