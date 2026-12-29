# ROS 2 swerve-drive robot

A four-wheel swerve-drive robot in ROS 2: a C++ controller that steers and drives each wheel independently, a full robot model, and a Gazebo simulation with sensors.

![The robot driving forward, sideways, diagonally and while spinning, in Gazebo and RViz](docs/media/swerve_demo.gif)

The same drive in Gazebo (left) and RViz (right), played at 1.5× speed. RViz shows the lidar points in orange, the depth camera's view and the path driven in blue. The robot's position in RViz comes from its own wheel odometry, so the lidar outline slowly tilts as wheel slip adds up (about 0.3 m and 17° by the end). [Full video](docs/media/swerve_demo.mp4)

## CAD

![Exploded view of the robot](docs/media/cad_exploded.gif)

| File | What it is |
|---|---|
| [`cad/swerve_robot_assembly.stl`](cad/swerve_robot_assembly.stl) | The full robot, 500 × 500 mm (opens in GitHub's 3D viewer) |
| [`cad/swerve_module.stl`](cad/swerve_module.stl) | One swerve module: wheel, tyre, support, base plate and two motors |
| [`swerve_robot_description/meshes2.0`](swerve_robot_description/meshes2.0) | Every part as a separate STL |

All STL files are in millimetres. The assembly leaves out the depth camera. [CAD video](docs/media/cad_exploded.mp4)

## What's inside

| Package | Contents |
|---|---|
| `swerve_robot_controller` | C++ swerve controller, `ros2_control` configuration and joystick teleoperation |
| `swerve_robot_description` | URDF/Xacro model, meshes, RViz configuration and Gazebo launch files |
| `cad` | STL files of the assembled robot and one swerve module |

## How it works

1. The controller receives a body velocity (`vx` and `vy` in m/s, yaw rate in rad/s; x forward, y left) on `swerve_robot_controller/cmd_vel`.
2. Inverse kinematics turns it into a speed and steering angle for each of the four wheels. Each wheel takes the shortest turn, reversing direction instead of steering more than 90°.
3. `ros2_control` velocity and position controllers drive the wheel and steering joints.
4. Odometry is calculated from the measured wheel speeds and steering angles, then published on `odom` and as a TF transform. It drifts when the wheels slip.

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
