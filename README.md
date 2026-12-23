# ROS 2 Autonomous ArUco Marker Detection & Visual Centering

## Overview

A ROS 2 mobile robot package that enables a robot equipped with a monocular camera to autonomously detect, track, and visually center ArUco markers in **ascending ID order**.

The robot executes the following autonomous pipeline:

1. Perform a full **360° in-place rotation** to scan the environment and detect all visible ArUco markers (`DICT_ARUCO_ORIGINAL`).
2. Record each detected marker's ID and approximate angular bearing from odometry.
3. Select markers sequentially in **ascending ID order**, starting from the lowest ID.
4. Rotate toward each target marker, horizontally center it in the camera frame using a proportional controller, draw an enclosing circle and ID label, and publish the annotated frame on `/aruco_centered_image`.
5. Repeat until every detected marker has been processed, then stop safely.

Originally developed and tested on **ROS 2 Humble** (Ubuntu 22.04) with Gazebo Sim, and validated on a **physical Husarion ROSbot**.

---

## Robot Models

Two URDF/Gazebo robot descriptions are included in `urdf/`:

| Model | Kinematics | Gazebo Motion Plugin | Notes |
| --- | --- | --- | --- |
| `mogi_bot.urdf` | 2-wheel differential drive | Standard `diff-drive` | Default model equipped with an RGB camera sensor |
| `mogi_bot_4wheels.urdf` | 4-wheel mecanum drive | `mecanum-drive` | Integrates a custom odometry publisher to compensate for known odometry issues with the mecanum plugin in ROS 2 Humble |

To switch between models, override the `model` launch argument (or edit `model_arg` in `launch/spawn_robot_aruco.launch.py`):

```bash
ros2 launch assignment1 spawn_robot_aruco.launch.py model:=mogi_bot_4wheels.urdf
```

---

## Architecture & FSM

### Core Node: `detect_aruco_node`

Implemented in `assignment1/detect_aruco_node.py`, `detect_aruco_node` runs a three-state finite state machine (FSM) at 10 Hz:

```text
rotating ──▶ centering ──▶ done
```

- **`rotating`**: Commands a constant yaw rate on `/cmd_vel`, integrates yaw from `/odom` over a full 360° sweep (with early exit once all 5 markers are found), and stores each marker's ID and approximate yaw angle.
- **`centering`**: Iterates through the sorted marker IDs. If the active target is out of view, the node rotates along the shortest angular error using the recorded bearing. Once visible in `/camera/image/compressed`, a moving-average filter (`deque(maxlen=5)`) and clamped proportional controller align the marker's horizontal centroid to the image center within a pixel deadband over consecutive frames. Once centered, an annotated image (enclosing circle + `MarkerID = <id>`) is published on `/aruco_centered_image`, followed by a brief pause before advancing.
- **`done`**: Publishes zero velocity and halts after all markers have been processed.

### Extended Exam Variant: `exam_detect_aruco_node`

Implemented in `assignment1/exam_detect_aruco_node.py` (registered in `setup.py`), this extended variant adds visual servoing approach and return phases to the FSM:

```text
rotating ──▶ centering ──▶ approaching ──▶ returning ──▶ done
```

After centering each marker, the robot drives forward using proportional linear and angular control until the marker reaches a target pixel height, publishes the annotated image on `/aruco_centered_image`, and reverses back to its pre-approach odometry position before moving on to the next marker ID.

### ROS 2 Interfaces

- **Subscribed Topics**: `/odom` (`nav_msgs/msg/Odometry`), `/camera/image/compressed` (`sensor_msgs/msg/CompressedImage`)
- **Published Topics**: `/cmd_vel` (`geometry_msgs/msg/Twist`), `/aruco_centered_image` (`sensor_msgs/msg/Image`)

---

## Simulation & Physical ROSbot Validation

### Gazebo Worlds & Marker Generation

The `worlds/` directory provides two Gazebo Sim worlds:
- `aruco_world.sdf` — environment containing **five ArUco marker boxes** arranged around the robot.
- `exam_world.sdf` — default world loaded by `spawn_robot_aruco.launch.py`.

ArUco textures were generated with [`SaxionMechatronics/ros2-gazebo-aruco`](https://github.com/SaxionMechatronics/ros2-gazebo-aruco) configured for `DICT_ARUCO_ORIGINAL`:

```bash
ros2 run ros2_aruco aruco_generate_marker
```

Each generated 6-face cube texture replaces the texture of the `aruco_box` model (`gz-world/aruco_box`). To recreate or customize a world in Gazebo:

1. Launch an empty world with `gz sim empty.sdf`.
2. Spawn 5 `aruco_box` models using the Resource Spawner and arrange them in a circle with distinct marker faces oriented toward the center.
3. Save the `.sdf` file inside `worlds/` and ensure your Gazebo model/resource path is properly configured in `.bashrc`.

### Launch File

`launch/spawn_robot_aruco.launch.py` handles the full simulation stack:
- Loads the selected Gazebo Sim world (`world:=aruco_world.sdf` or `world:=exam_world.sdf`).
- Spawns `mogi_bot` (2-wheel or 4-wheel) via `robot_state_publisher` and `ros_gz_sim`.
- Starts `ros_gz_bridge` (`/clock`, `/cmd_vel`, `/odom`, `/joint_states`, `/tf`, `/camera/camera_info`), `ros_gz_image` (`/camera/image`), and RViz 2.

### Real-World ROSbot Deployment (`rosbot` branch)

The package was also deployed and validated on a **physical ROSbot**, reproducing the full scan, ascending-ID selection, and visual centering behavior under real lighting and odometry conditions. The hardware-adapted configuration (originally maintained on the `rosbot` branch) incorporates minor tuning adjustments for robustness in real-world environments.

---

## Demo Videos

### Gazebo Simulation

https://github.com/user-attachments/assets/0d2db3d4-ed0b-4b45-ab71-1c68f5bfad79

### Physical ROSbot

https://github.com/user-attachments/assets/d2fc025d-0b7e-4faf-9c57-9905e7488a49

https://github.com/user-attachments/assets/50043d18-ff26-487b-8ceb-12a889978c09

---

## Installation & Usage

### Installation

1. Clone the repository into your ROS 2 workspace `src/` directory:

```bash
cd ~/ros2_ws/src/
git clone https://github.com/lorenzopen/ros2-autonomous-aruco-detection.git
```

2. Build the workspace and source the overlay:

```bash
cd ~/ros2_ws
colcon build
source install/local_setup.bash
```

### Running the Simulation

1. Launch Gazebo Sim, the ROS–Gazebo bridges, and RViz 2:

```bash
ros2 launch assignment1 spawn_robot_aruco.launch.py
```

Optional arguments let you select the world or robot model:

```bash
ros2 launch assignment1 spawn_robot_aruco.launch.py world:=aruco_world.sdf model:=mogi_bot.urdf
```

2. In a second sourced terminal, run the ArUco detection node:

```bash
# Default exam node (scan, center, approach, return)
ros2 run assignment1 exam_detect_aruco_node

# Core centering node (uncomment its entry point in setup.py and rebuild to run via ros2 run)
ros2 run assignment1 detect_aruco_node
```

---

## Course & Credits

Developed for the **Experimental Robotics Laboratory** course, **MSc in Robotics Engineering**, **University of Genoa**.

**Group Members:**
- Paolo Laishram
- Giorgio Marmolino
- Alessandro Vercellino
- Lorenzo Penna
