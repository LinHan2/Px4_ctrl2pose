# Prometheus position PID

The calculation in `src/position_pid.cpp` is adapted from AMOVLAB Prometheus
commit `5dcd8cfa764d558f3e15dcb88aa7d49e32c54cce` under Apache-2.0.
[Original position controller](https://github.com/amov-lab/Prometheus/blob/5dcd8cfa764d558f3e15dcb88aa7d49e32c54cce/Modules/uav_control/include/Position_Controller/pos_controller_PID.h#L101-L237)

The ROS 2 adaptation retains position and velocity feedback, acceleration
feed-forward, a bounded position integral, vertical force limits and collective
thrust projected onto the current body thrust axis. It integrates using measured
loop time and uses ENU world and FLU body frames. Invalid or stale state clears
the target until the next command.

The local attitude calculation limits the total horizontal force to a tilt cone
and forms the desired attitude from the thrust direction and reference heading.
The position and velocity error caps are continuous at the limits.

The optional thrust estimator is an independent implementation of the scalar
recursive least-squares model used by ZJU FAST Lab in Fast-Drone-250. It pairs
outbound collective commands with delayed body-Z accelerometer measurements.
The ROS 2 node accepts samples during active airborne OFFBOARD control with
fresh telemetry and small measured tilt. The original lifecycle, RC inputs
and mode transitions are outside this port.
[Fast-Drone-250 controller, pinned revision](https://github.com/ZJU-FAST-Lab/Fast-Drone-250/blob/8ff64274b161bb829653faf5946656658e7e2c9f/src/realflight_modules/px4ctrl/src/controller.cpp#L88-L150)
