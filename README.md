# ROS 2 swerve-drive robot

A four-wheel swerve-drive robot in ROS 2: a C++ controller that steers and drives each wheel independently, a full robot model, and a Gazebo simulation with sensors.

## What's inside

| Package | Contents |
|---|---|
| `swerve_robot_controller` | C++ swerve controller, `ros2_control` configuration and joystick teleoperation |
| `swerve_robot_description` | URDF/Xacro model, meshes, RViz configuration and Gazebo launch files |

## How it works

1. The controller receives a body velocity (`vx`, `vy` and yaw rate) on `swerve_robot_controller/cmd_vel`.
2. Inverse kinematics turns it into a speed and steering angle for each of the four wheels.
3. `ros2_control` velocity and position controllers drive the wheel and steering joints.
4. Odometry is published on `odom` and as a TF transform. It integrates the commanded velocity, so it does not measure wheel slip.

The simulated robot carries a lidar, an IMU, a colour camera and a depth camera, all bridged to ROS 2.

## Run it

Requires ROS 2 Humble or newer with `ros_gz`, `ros2_control` and `joy_teleop`. Clone into a workspace's `src` folder, then:

```bash
colcon build && source install/setup.bash

# Each in its own terminal
ros2 launch swerve_robot_description gazebo.launch.py
ros2 launch swerve_robot_controller controller.launch.py
ros2 run swerve_robot_controller swerve_controller
ros2 launch swerve_robot_controller joystick_teleop.launch.py
```

To view only the model in RViz: `ros2 launch swerve_robot_description display.launch.py`
