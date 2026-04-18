# Admittance Control Demo

<p align="center">
  <img src="docs/adm_wrench_force.gif" alt="Admittance demo force mode" width="49%" />
  <img src="docs/adm_wrench_torque.gif" alt="Admittance demo torque mode" width="49%" />
</p>

This is a small ROS 2 Python demo package, `ur_admittance_control`, for testing admittance control with a Universal Robots arm and MoveIt Servo.

The basic idea is:
- `force_sim_keyboard` publishes a `geometry_msgs/msg/WrenchStamped` command from the keyboard.
- `adm_control` converts that wrench into an end-effector velocity with a simple admittance model.
- MoveIt Servo receives the `TwistStamped` command and sends the motion to the robot.

## Build

Install dependencies:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

Then build:

```bash
colcon build --packages-select ur_admittance_control
source install/setup.bash
```

## Fake Hardware Demo

This demo uses 4 terminals in total.

If you also want a separate RViz visualization window with the custom config, use a 5th terminal at the end.

The 4 main terminals are:
- terminal 1: UR driver
- terminal 2: MoveIt
- terminal 3: `adm_control`
- terminal 4: `force_sim_keyboard`

### 1. Start the UR driver in fake hardware mode

```bash
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur3e \
  robot_ip:=yyy.yyy.yyy.yyy \
  use_fake_hardware:=true \
  launch_rviz:=false
```

### 2. Start MoveIt

```bash
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur3e
```

### 3. Move the robot to a suitable starting configuration

At this stage the default controller is still `scaled_joint_trajectory_controller`.

Use MoveIt in RViz to move the robot to a good starting pose for the demo before enabling Servo.

### 4. Switch controllers

Command:

```bash
ros2 control switch_controllers \
  --deactivate scaled_joint_trajectory_controller \
  --activate forward_position_controller
```

### 5. Start Servo

After MoveIt is up, call:

```bash
ros2 service call /servo_node/start_servo std_srvs/srv/Trigger "{}"
```

### 6. Start the admittance controller

```bash
ros2 run ur_admittance_control adm_control
```

### 7. Start the keyboard wrench node

```bash
ros2 run ur_admittance_control force_sim_keyboard
```

Controls:
- `w` / `s`: `+x` / `-x`
- `a` / `d`: `+y` / `-y`
- `q` / `e`: `+z` / `-z`
- `m`: toggle force / torque mode

### Optional 8. Start RViz with the custom config

Use a 5th terminal if you want a separate RViz window with the wrench topic visualization:

```bash
rviz2 -d $(ros2 pkg prefix ur_admittance_control)/share/ur_admittance_control/rviz/view_robot_with_wrench.rviz
```

## Real Robot

For a real robot, change the wrench topic in [/ur_admittance_control/adm_control.py](ur_admittance_control/adm_control.py) to:

```python
self.wrench_topic_ = '/force_torque_sensor_broadcaster/wrench'
```

Then rebuild:

```bash
colcon build --packages-select ur_admittance_control
source install/setup.bash
```

Then use the same MoveIt, controller switch, Servo start, and `adm_control` steps as the fake demo, but with your real robot driver launch instead of the fake-hardware launch.

## Notes

- The default active controller when you start the UR stack is `scaled_joint_trajectory_controller`.
- For the admittance demo, first position the robot with MoveIt, then switch to `forward_position_controller`, then start Servo.
- In the default UR MoveIt Servo setup, Servo must be explicitly started with `/servo_node/start_servo`.
- In the default UR MoveIt Servo setup, the controller output topic must be `/forward_position_controller/commands`.
