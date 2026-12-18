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

The rear caster swivel angle is calculated from the left/right front wheel
joint velocities in `/joint_states`. These encoder-equivalent speeds are
converted to vehicle speed and curvature, then used with the caster geometry
in `sample_vehicle/config/wheel.yaml`. A temporary first-order lag is applied
to the calculated angle. Its initial time constant is 0.5 s and can be
overridden while launching, for example:

  ```bash
  ros2 launch sample_simulator gazebo_simulator.launch.py caster_time_constant:=0.8
  ```

This is a kinematic approximation based on wheel rotation and differential
drive geometry; it does not account for tire slip or rear caster contact
dynamics. The time constant is an initial assumption for later identification,
not a measured hardware parameter. The current swivel angle is read from
`/joint_states` to initialize and monitor the lag state. Below the default
forward-speed threshold of 0.05 m/s, the curvature is undefined or unreliable,
so the lag state is synchronized to the current joint angle and held. The
threshold can be overridden with
`caster_hold_speed_threshold:=...`. The angle publication threshold applies
to the remaining target error, allowing small lag increments to continue until
the joint is close to its target.
The hardware yaw topic uses clockwise-positive angles, so the Gazebo joint angle
is sign-inverted when published on that topic.

### If you want to use a gamepad in the simulator
1. Change the value of `control/speed_command/gamepad` from `"/aiformula_control/gamepad/cmd_vel"`
to `"/cmd_vel"` in `sample_launchers/config/topic_list.yaml`
2. Start `gamepad_joy.launch.py` and `gamepad_teleop.launch.py` in sample_launchers package.


### It takes a long time (about two and a half minutes) only when launching gazebo_simulator.launch.py `for the first time` !
- Once the world file is loaded into gazebo, it is cached under `~/.gazebo/model`
- After the second time, it does not take long because the cache can be used.
