# ArUco Marker Precision Docking System

A ROS 2 fiducial-marker tracking package (`aruco_docking_pkg`) that performs precision navigation toward an ArUco marker (Dictionary `DICT_4X4_50`). It acts as a visual docking system for autonomous alignment with charging stations or drop-off points.

## Package Layout

```
aruco_docking_pkg/
├── package.xml                      # ROS 2 package manifest
├── setup.py                         # ament_python build config + entry point
├── setup.cfg
├── resource/aruco_docking_pkg
├── launch/
│   └── aruco_docking.launch.py      # launch file for the node
└── aruco_docking_pkg/
    ├── __init__.py
    └── aruco_docking_node.py        # ArucoDockingNode implementation
```

## Hardware & Interface Specifications

| Item | Value |
|---|---|
| Subscribed Topic | `/camera/image_raw` (`sensor_msgs/msg/Image`) |
| Published Topic | `/cmd_vel` (`geometry_msgs/msg/Twist`) |
| Target Marker | ID `0` (configurable via `marker_id` parameter) |
| Dictionary | `DICT_4X4_50` |
| Libraries | `rclpy`, `cv_bridge`, `opencv-python` (`cv2.aruco`), `numpy` |

## Configurable Parameters

| Parameter | Default | Description |
|---|---|---|
| `marker_id` | `0` | Target ArUco marker ID to track |
| `kp` | `0.002` | Proportional gain for angular steering |
| `perimeter_min` | `380.0` | Perimeter below which the robot approaches |
| `perimeter_max` | `420.0` | Perimeter above which the robot reverses |
| `approach_speed` | `0.1` | Linear speed when approaching |
| `reverse_speed` | `0.05` | Linear speed when reversing |
| `search_speed` | `0.15` | Angular speed when the target is lost |
| `publish_rate` | `10.0` | `/cmd_vel` publish rate (Hz) |

Parameters can be overridden at runtime:

```bash
ros2 run aruco_docking_pkg aruco_docking_node --ros-args -p marker_id:=1 -p kp:=0.003
```

## Features & Processing Pipeline

### Marker Detection
- Converts the ROS image to grayscale.
- Uses `cv2.aruco.ArucoDetector` to scan for markers.
- Filters detected IDs to match the configured target marker ID (default `0`); other markers are ignored.

### Centroid & Scale Estimation
- Computes the marker center `(x̄, ȳ)` using the mean of the 4 corner points.
- Measures the marker perimeter via `cv2.arcLength` to estimate proximity without full camera calibration.

### Visual Servoing Control Logic
- **Alignment:** Computes the horizontal offset `e_x = frame_center_x - x̄` and applies a proportional gain (`k_p = 0.002`) to `twist.angular.z`.
- **Docking Sequence:**
  - Perimeter `< 380 px`: approach target (`twist.linear.x = 0.1`)
  - Perimeter `> 420 px`: reverse slightly (`twist.linear.x = -0.05`)
  - Perimeter `380–420 px`: lock position (`twist.linear.x = 0.0`), log docking achievement once
- **Lost-Target Behavior:** rotates at `0.15 rad/s` until the designated marker ID reappears.
- **Visualization:** highlights the detected marker outline with `cv2.polylines` (green) and draws the target centroid point (red dot).

## Installation

```bash
# dependencies
pip install rclpy cv-bridge opencv-python numpy
```

## Build

```bash
cd aruco_docking_pkg
colcon build
source install/setup.bash
```

## Usage

```bash
# run the node directly
ros2 run aruco_docking_pkg aruco_docking_node

# or via launch file
ros2 launch aruco_docking_pkg aruco_docking.launch.py
```

The node displays a live feed in the `Aruco Docking Feed` window. Press `Ctrl+C` to shut down; the node releases all resources and closes the window cleanly.
