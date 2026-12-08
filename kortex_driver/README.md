# ROS 2 KINOVA KORTEX™ Driver
The ROS 2 KINOVA KORTEX™ driver implements the `ros2_control` hardware interface for a `SystemInterface`.

### Command interfaces
In the existing position profile, this driver exports position, velocity, and effort
command interfaces for each arm joint.
Additionally, twist interfaces are exported for the end effector for operational space control.
Several additional interfaces are exported, including `set_gripper_max_velocity`, `set_gripper_max_effort` for the gripper joint,
`reset_fault/command`, and `reset_fault/async_success` for fault management.

### State interfaces
The driver exports position, velocity and effort states for arm joints. The
internal-bus gripper exports position and velocity states.

Additionally, one state interface `reset_fault/internal_fault` is used for determining the robot's fault state.

## Gen3 seven-axis velocity profile

The Extender Kinova launch selects this profile with
`arm_command_mode:=velocity`. The seven arm joints expose velocity command
interfaces, the internal-bus gripper exposes its position command, and
`kinova_velocity/result_sequence` carries a counter updated for every valid
Qontrol result. The driver exports `kinova_velocity/ready` as a state interface.

The driver enters `LOW_LEVEL_SERVOING` and confirms `POSITION` on all seven
actuators before starting. On controller activation, it sends zero velocities
from the measured pose while requesting and verifying `VELOCITY` on each axis.
It exchanges a `BaseCyclic.Refresh` frame at each ros2_control cycle in
compatible low-level operation. Arm velocities are converted from rad/s to
degrees/s. The frame carries the latest valid measured positions and the gripper
command. The driver also enforces velocity and position bounds from the URDF
and configured per-axis speed limits.

TCP mode requests run separately while cyclic UDP frames continue. If Qontrol
results expire, a frame fails, feedback is invalid or the arm reports an
incompatible state, the driver locks velocity commands. After a successful
zero-velocity exchange and compatible feedback, it captures the reached pose
and keeps that same position in subsequent frames while requesting and
verifying `POSITION` on all seven axes. The driver reports an unconfirmed
hold until verification succeeds. Restart the profile after a lockout.
Deactivation requests the same hold and closes the TCP and UDP sessions.

`qontrol_result_timeout_ms` controls the result deadline and
`cyclic_udp_timeout_ms` controls one UDP exchange attempt. The Extender
Kinova YAML supplies these values and the seven velocity limits. The
`kortex_api` package supplies both the headers and linked static library for
Kortex API 2.8.0. Use the same API release when replacing that dependency.
