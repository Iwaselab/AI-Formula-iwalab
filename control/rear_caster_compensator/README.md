# Rear Caster Compensator

This node is inserted between the MPC and `twist_mux`, so it only processes MPC
commands and does not alter gamepad, handle-controller, or stop-priority inputs.
It compares the caster target angle with the measured potentiometer yaw. The
front wheel encoder RPM is used as a gate: caster correction is eligible only
when both drive wheels are fresh and tracking their reference RPM.
The target angle uses the potentiometer sign convention confirmed on the
vehicle; the angle error is `target yaw - filtered rear yaw`.

The node starts in shadow mode (`apply_correction: false`). It forwards the MPC
Twist unchanged, while publishing the candidate correction on
`/aiformula_control/rear_caster_compensator/status`. The `Float32MultiArray`
fields are:

1. model target yaw [rad]
2. filtered rear yaw [rad]
3. angle error [rad]
4. candidate yaw correction [rad/s]
5. applied yaw correction [rad/s]
6. left reference RPM
7. right reference RPM
8. left measured RPM
9. right measured RPM
10. front wheel tracking gate (1=true)
11. sensor freshness gate (1=true)

The rear yaw uses a first-order low-pass filter in this node. To enable bounded
correction after reviewing shadow data, set `apply_correction: true` in
`config/rear_caster_compensator.yaml`. The gain, correction cap, correction
slew rate, sensor timeout, and wheel tracking tolerances are ROS parameters.

The encoder reader uses CAN ID `0x711`, with right RPM in bytes 0-3 and left RPM
in bytes 4-7, matching the existing wheel odometry decoder.
