# Capture the Flags

![ROS Version](https://img.shields.io/badge/ROS-noetic-blue)
![License](https://img.shields.io/badge/license-MIT-green)

An autonomous navigation system for the TurtleBot3 Burger robot. The system enables the robot to navigate through a maze, collect user-defined flags (goals), and optimize the mission by always selecting the shortest path to the next target.

## Features
- **Shortest-Path Navigation**: Intelligent mission planning to minimize travel distance using `move_base/make_plan`.
- **SLAM Support**: Tools for mapping both simulated and real environments using Gmapping.
- **Dual Mode**: Seamless transition between Gazebo simulation and physical hardware operation.
- **Dynamic Goals**: Real-time goal placement via RViz "Publish Point" tool.

## Prerequisites
- ROS Noetic (or compatible version)
- [TurtleBot3 Packages](https://github.com/ROBOTIS-GIT/turtlebot3)
- ROS Navigation Stack (`move_base`, `amcl`)
- Gmapping SLAM

## Installation
```bash
# Clone the repository into your catkin workspace
cd ~/catkin_ws/src
# (Assuming the package is already there or being added)
catkin_make
source devel/setup.bash
```

## Setup
Ensure the TurtleBot3 model is set to `burger`:
```bash
export TURTLEBOT3_MODEL=burger
```

## Usage

### 1. Simulation (Gazebo)
To run the full autonomous mission in a simulated maze:
```bash
roslaunch capture_flags nav_sim.launch
```

To create a new map in simulation:
```bash
roslaunch capture_flags slam_sim.launch
```

### 2. Physical Robot
Ensure `turtlebot3_bringup` is running on the robot. Then, on your control PC:
```bash
roslaunch capture_flags nav_real.launch
```

To map a real environment:
```bash
roslaunch capture_flags slam_real.launch
```

## Mission Execution
1. In RViz, select the **Publish Point** tool from the top toolbar.
2. Click on the map to place **5 flags**.
3. The `flag_navigator` node will automatically calculate the shortest sequence and start the mission.

## Project Structure
- `scripts/flag_navigator.py`: Mission controller. Calculates real path distances to find the nearest neighbor.
- `config/`: DWA planner and Costmap configurations (tuning for narrow passages).
- `launch/`: Unified launch files for simulation and hardware.
- `maps/`: Map files for simulated and real-world mazes.
- `worlds/` & `models/`: Gazebo environment assets.

## License
This project is licensed under the MIT License.
