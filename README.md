# Whisker-Based Tactile Navigation with Wall Following

A ROS 2-based tactile-inspired navigation approach for autonomous vehicles, implemented and evaluated in the F1TENTH Gym simulator on the Levine track.

## Overview

This project explores how virtual whiskers can provide local environmental awareness for autonomous navigation. LiDAR measurements are processed through a whisker filter, and the resulting information is used by a wall-following controller to guide the vehicle.

The study investigates the influence of whisker length, whisker count, and vehicle speed on navigation performance.

## Methodology

- **Whisker Filter:** Generates virtual whisker-based proximity information from LiDAR scans.
- **Wall Follower:** Uses whisker information for steering and navigation.
- **Evaluation:** Compares navigation performance across different parameter configurations.

## Experimental Setup

- Simulator: F1TENTH Gym
- Track: Levine
- Framework: ROS 2 (Foxy)
- Language: Python
- Sensor: 2D LiDAR

Parameters evaluated:
- Whisker length: 0.5–3.0 m
- Whisker count: 3–17
- Vehicle speed: 1.0–2.0 m/s

## Best Configuration

| Parameter | Value |
|---|---:|
| Whisker length | 1.25 m |
| Whisker count | 9 and 17|
| Speed | 1.0 m/s |

## Performance Analysis

The experiments evaluate:
- Lap completion and progress
- Lap time
- Average speed
- Collision count
- Minimum obstacle clearance

### Results

**Lap Time Comparison**

![Lap Time](lap_time_comparison.png)

**Clearance Comparison**

![Clearance](clearance_comparison.png)

## Repository Structure

- `whisker_filter.py` – Virtual whisker generation and filtering
- `wall_follower.py` – Whisker-based wall-following controller
- `metrics_node.py` – Lap and navigation performance metrics
- `progress_logger.py` – Track progress logging

## Running the Simulation

Launch the simulator:

```bash
docker exec -it f1tenth_gym_ros-sim-1 /bin/bash

source /opt/ros/foxy/setup.bash
source install/local_setup.bash

ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

Run the ROS 2 nodes in separate terminals:

```bash
ros2 run ftg_racer whisker_filter --ros-args \
-p length:=1.5 -p count:=9
```

```bash
ros2 run ftg_racer wall_follower --ros-args \
-p length:=1.5 -p speed:=1.0
```

```bash
ros2 run ftg_racer metrics_node --ros-args \
-p label:=tact_wall_R1.5_N9_v1.0 -p track:=levine
```

```bash
ros2 run ftg_racer progress_logger --ros-args \
-p label:=tact_wall_R1.5_N9_v1.0
```

---

**Research Focus:** Tactile-inspired perception, autonomous navigation, mobile robotics, and sensor-based reactive control.
