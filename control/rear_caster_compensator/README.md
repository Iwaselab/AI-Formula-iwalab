# Rear Caster Compensator

This node only processes MPC commands and does not alter gamepad,
handle-controller, or stop-priority inputs.
It estimates reference curvature from the uncompensated MPC Twist
(`angular.z / linear.x`) and computes the caster target angle from that
reference. This keeps the correction from changing its own target through
measured wheel curvature. The measured rear potentiometer yaw is used for
feedback. Wheel RPM measurements provide diagnostic speed and curvature only;
they are not a correction gate.
The model target uses the Gazebo-joint polarity, which matches the measured
potentiometer yaw in the real-vehicle bag; the angle error is
`target yaw - filtered rear yaw`. The simulator publishes the joint angle
without an extra sign flip.
The candidate yaw-rate correction has the opposite sign to that error, so a
rear caster that has not reached a negative target increases a positive
left-turn command (and vice versa).

The node starts in shadow mode (`apply_correction: false`). It does not publish
to the compensated command topic, so the mux uses the original MPC input;
candidate corrections are still published on
`/aiformula_control/rear_caster_compensator/status`. The `Float32MultiArray`
fields are:

1. model target yaw [rad]
2. filtered rear yaw [rad]
3. angle error [rad]
4. candidate yaw correction [rad/s]
5. applied yaw correction [rad/s]
6. measured forward speed from wheel RPM [m/s]
7. measured path curvature from wheel RPM [1/m]
8. left measured RPM
9. right measured RPM
10. valid measured motion for diagnostics (1=true)
11. rear-yaw and RPM freshness (1=true)

Correction readiness depends on a fresh rear-yaw measurement and a valid MPC
reference. RPM freshness and measured-motion validity are reported for
diagnostics but do not gate correction.

The rear yaw uses a first-order low-pass filter in this node. To enable bounded
correction after reviewing shadow data, set `apply_correction: true` in
`config/rear_caster_compensator.yaml`. The correction gain scales linearly with
absolute MPC commanded speed: `angle_error_gain_at_reference_speed` is 0.2 at
`gain_reference_speed` of 1.5 m/s, preserving the previous gain at that speed.
The correction cap, slew rate, speed threshold, and sensor timeout are also
ROS parameters.

Correction is forced to zero immediately when the MPC commanded linear speed
is below `minimum_command_speed_for_correction`. If consecutive MPC commands
are separated by at least `command_gap_reset_timeout`, the stored correction
is reset and the slew limit restarts from zero on the next command.

The encoder reader uses CAN ID `0x711`, with right RPM in bytes 0-3 and left RPM
in bytes 4-7, matching the existing wheel odometry decoder. Wheel-RPM curvature
assumes the drive wheels are not slipping.

When correction is enabled, the mux selects the compensated MPC topic at
priority 51 over the original MPC topic at priority 50. If the compensator
stops publishing, the compensated input expires after 0.3 seconds and the mux
falls back to the original MPC command.

The Gazebo launch starts a simulated encoder bridge from wheel joint velocities
to the `0x711` CAN layout and routes the vehicle through `twist_mux`. Compare
shadow and active behavior with:

```bash
ros2 launch sample_simulator gazebo_simulator.launch.py \
  apply_rear_caster_correction:=false
ros2 launch sample_simulator gazebo_simulator.launch.py \
  apply_rear_caster_correction:=true
```

Run one launch at a time and publish MPC commands to
`/aiformula_control/extremum_seeking_mpc/cmd_vel`. The active correction option
is for simulation experiments; it does not change the hardware config default.

## Yaw-rate feedback (`feedback_mode: yaw_rate`, default)

This mode replaces the caster-angle feedback described above. The correction is
`Kp*e + Ki*integral(e)`, where `e` is the low-pass filtered MPC yaw rate minus
the gyro odometry yaw rate. The rear caster angle is only monitored.

The integral is limited by `max_integral_correction` and held at the output
limits. It is reset on stop, command gap, stale odometry, gamepad or handle
override, and parameter changes. It stays zero in shadow mode.

Status fields 12-15: filtered yaw-rate reference, gyro yaw rate, integral term,
override flag.
