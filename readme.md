# Autonomous Mobile Robot (AMR) Navigation Stack

An end-to-end ROS 2 Humble simulation pipeline for Autonomous Mobile Robots featuring custom Occupancy Grid mapping, A* path planning, and Pure Pursuit path execution in Gazebo Classic and RViz2.

![ROS 2](https://img.shields.io/badge/ROS2-Humble-blue.svg)
![Gazebo](https://img.shields.io/badge/Gazebo-11-orange.svg)
![Python](https://img.shields.io/badge/Python-3.10-yellow.svg)

---

## Key Features

* **Custom World & Map Generation:** Dynamic publishing of occupancy grids (`/map`) aligned with custom Gazebo 3D simulation worlds.
* **A* Path Planner Node:** Priority-queue based A* algorithm running on custom occupancy grid maps with tunable inflation radii.
* **Pure Pursuit Controller:** Motion control node subscribing to dynamic paths (`/a_star_path`) and odometry (`/odom`) to compute real-time velocity commands (`/cmd_vel`).
* **Integrated Launch System:** Single-command launch orchestrating `gzserver`, `gzclient`, `robot_state_publisher`, `tf2_ros`, custom nodes, and `rviz2`.

---

## System Architecture
+-------------------+
                            |   map_publisher   |
                            +---------+---------+
                                      | /map
                                      v
+--------------+   /odom    +-------------+-------------+  /a_star_path  +-------------------+  /cmd_vel  +--------------+
|    Gazebo    |----------->|      a_star_planner       |--------------->|   pure_pursuit    |----------->|    Gazebo    |
| (Sim Engine) |            +---------------------------+                +-------------------+            | (AMR Robot)  |
+--------------+                                                                                          +--------------+

---

## Package Directory Structure

```text
amr_navigation/
├── config/
│   └── nav_display.rviz
├── launch/
│   └── full_navigation.launch.py
├── urdf/
│   └── robot.urdf
├── worlds/
│   └── navigation_world.world
├── amr_navigation/
│   ├── __init__.py
│   ├── map_publisher.py
│   ├── a_star_planner.py
│   └── pure_pursuit.py
├── package.xml
├── setup.py
└── README.md
Prerequisites
OS: Ubuntu 22.04 LTS
ROS 2: Humble Hawksbill (Desktop Install)
Gazebo: Gazebo Classic (v11)
Python Libraries: numpy, setuptools

Build & Installation Instructions
1. Clone the repository into your ROS 2 workspace:
cd ~/ros2_ws/src
git clone [https://github.com/khizer430/amr_navigation.com.git](https://github.com/khizer430/amr_navigation.com.git)
2. Install package dependencies:
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
3. Build the workspace:
colcon build --packages-select amr_navigation --symlink-install
4. Source the workspace setup:
source install/setup.bash

Execution Guide
Launch the entire navigation stack (Gazebo, RViz, and all ROS 2 control nodes) with a single command:
ros2 launch amr_navigation full_navigation.launch.py

Navigating the Robot in RViz:
1.Wait for Gazebo and RViz2 to initialize completely.
2.Click the 2D Goal Pose button in the RViz top toolbar.
3.Click and drag on the map display to set a target destination.
4.The A Planner* will compute an optimal obstacle-avoiding trajectory, and the Pure Pursuit Controller will drive the robot to the target pose.

