# raspigibbon_python_ros2

Plan and execute four-axis RasPiGibbon arm motions with ROS 2 Lyrical and MoveIt 2.

## Setup

- Enable the [ROS 2 Lyrical apt repository](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html) on both machines.
- Raspberry Pi 3B (Ubuntu 26.04 arm64):

  ```bash
  sudo apt update
  sudo apt install git ros-dev-tools ros-lyrical-ros-base ros-lyrical-control-msgs python3-serial
  ```

- PC (Ubuntu 26.04 amd64). RViz planning and execution were tested with both the mock driver and a physical RasPiGibbon.

  ```bash
  sudo apt update
  sudo apt install git ros-dev-tools ros-lyrical-desktop ros-lyrical-moveit ros-lyrical-moveit-kinematics ros-lyrical-xacro
  ```

- On each machine, clone both packages and build the workspace:

  ```bash
  mkdir -p ~/raspigibbon_ws/src
  cd ~/raspigibbon_ws/src
  git clone https://github.com/YusukeKato/raspigibbon_python_driver.git
  git clone https://github.com/YusukeKato/raspigibbon_python_ros2.git
  cd ~/raspigibbon_ws
  source /opt/ros/lyrical/setup.bash
  colcon build --packages-up-to raspigibbon_python_ros2
  ```

## Usage

- Synchronize the two clocks. Run this block in each new terminal on either machine:

  ```bash
  source /opt/ros/lyrical/setup.bash
  source ~/raspigibbon_ws/install/setup.bash
  export ROS_DOMAIN_ID=0
  export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  ```

- Start the controller on the robot with read/write access to `/dev/ttyUSB0`:

  ```bash
  ros2 launch raspigibbon_python_ros2 robot.launch.py
  ```

- For a PC-only test, start the mock controller on the PC instead:

  ```bash
  ros2 launch raspigibbon_python_ros2 robot.launch.py mock:=true
  ```

- In a separate PC terminal, start MoveIt and RViz:

  ```bash
  ros2 launch raspigibbon_python_ros2 moveit.launch.py
  ```

  In RViz, select **Interact** and drag the sphere or arrows at `tool0` to set the goal position. From upright, try dragging the sphere slightly down and sideways. The wrist orientation can change. In **MotionPlanning → Planning**, keep the start state at `<current>`, select **Plan** to preview the motion, then **Execute** to move the arm.

  For headless operation:

  ```bash
  ros2 launch raspigibbon_python_ros2 moveit.launch.py rviz:=false
  ```

- For custom calibration, set the `config_file` launch argument to the same driver TOML on both machines. The PC launch argument `tcp_offset` is the measured wrist-to-grasp-centre distance in metres (default 0.050).
- With the controller and MoveIt running, start the example node in another PC terminal. It plans, executes once and checks the measured endpoint. To change the goal, edit the position and orientation in [move_to_pose_example.py](raspigibbon_python_ros2/move_to_pose_example.py) and rebuild the package.

  ```bash
  ros2 run raspigibbon_python_ros2 move_to_pose_example
  ```

- From another PC terminal, plan a goal in `base_link`. X, Y and Z are in metres. Tilt is the signed in-plane angle from vertical in radians.

  ```bash
  ros2 run raspigibbon_python_ros2 pose_goal 0 -0.09 0.22 --tilt 0.60
  ```

- To plan and execute that goal, run the following command. Arm torque stays enabled after motion and on shutdown.

  ```bash
  ros2 run raspigibbon_python_ros2 pose_goal 0 -0.09 0.22 --tilt 0.60 --execute
  ```

- To plan the same goal with a quaternion (X, Y, Z, W):

  ```bash
  ros2 run raspigibbon_python_ros2 pose_goal 0 -0.09 0.22 --quaternion 0.29552 0 0 0.95534
  ```

- To plan from one `geometry_msgs/msg/PoseStamped` in `base_link`:

  ```bash
  ros2 run raspigibbon_python_ros2 pose_goal --pose-topic /target_pose
  ```

## License and references

- [MIT License](LICENSE).
- [raspigibbon_ros](https://github.com/raspberrypigibbon/raspigibbon_ros) provided the joint geometry, limits and finger linkage reference.
- [raspigibbon_python_driver](https://github.com/YusukeKato/raspigibbon_python_driver) provides servo communication and the mock backend.
