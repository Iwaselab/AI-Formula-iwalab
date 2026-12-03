## Sample Simulator

This package provides a sample simulator for AIFormula.

![simulator_readme](https://github.com/aiformula-support/aiformula/assets/113084733/ee478919-2a6b-4ee0-a71c-0b125638ec86)

#### Acquirable data：
* camera data
* odometry data
* rear caster yaw (`/aiformula_sensing/rear_potentiometer/yaw`, `std_msgs/Float32`, rad)

You can control the mobility of the simulator topic: `/cmd_vel`

### Running Example
To start simulator:
  ```bash
  ros2 launch sample_simulator gazebo_simulator.launch.py
  ```

The rear caster swivel follows the contact-point direction estimated from
`cmd_vel` through a temporary first-order lag. Its initial time constant is
0.5 s and can be overridden while launching, for example:

  ```bash
  ros2 launch sample_simulator gazebo_simulator.launch.py caster_time_constant:=0.8
  ```

This is a kinematic approximation driven by commanded velocity, not a measured
Gazebo body velocity or a tire/contact dynamics model. The time constant is an
initial assumption for later identification, not a measured hardware
parameter. The current swivel angle is read from `/joint_states` so each
trajectory starts from the simulated joint position. Below the default
contact-speed threshold of 0.05 m/s, or after `cmd_vel` times out, the caster
holds that angle instead of returning to zero. The threshold can be overridden
with `caster_hold_speed_threshold:=...`.
The hardware yaw topic uses clockwise-positive angles, so the Gazebo joint angle
is sign-inverted when published on that topic.

### If you want to use a gamepad in the simulator
1. Change the value of `control/speed_command/gamepad` from `"/aiformula_control/gamepad/cmd_vel"`
to `"/cmd_vel"` in `sample_launchers/config/topic_list.yaml`
2. Start `gamepad_joy.launch.py` and `gamepad_teleop.launch.py` in sample_launchers package.


### It takes a long time (about two and a half minutes) only when launching gazebo_simulator.launch.py `for the first time` !
- Once the world file is loaded into gazebo, it is cached under `~/.gazebo/model`
- After the second time, it does not take long because the cache can be used.
