# SimBot: Autonomous Mapping and Navigation of a TurtleBot3 Waffle Pi in Gazebo
**Course:** AMS – Special Aspects of Autonomous Systems
**Group:** Geddam Ratna Sekhar, Nida Wakil, Ateeb Ali

## Abstract
We present SimBot, a simulated TurtleBot3 Waffle Pi that builds a 2D map of an unknown indoor arena with LiDAR SLAM and then
navigates autonomously between goals with obstacle avoidance. The system uses ROS 2 Lyrical, Gazebo Jetty, slam_toolbox and Nav2.
The SLAM map reached an F1 score of **88.8 %** (precision 94.8 %, recall 83.5 %) against ground truth. *(Add: "The robot reached __/__ goals in
__ s on average" after the navigation runs.)*

## 1. Introduction and Motivation
Traditional robots depend on manual control or predefined paths. Autonomous systems must understand their environment and decide how to
move in it. Simulation allows safe, fast and repeatable development (no hardware risk, identical ROS 2 interfaces, faster-than-real-time tests).

## 2. Objectives
1. Build a 3D indoor environment (rooms, doorways, obstacles) in Gazebo.
2. Map the unknown environment autonomously with LiDAR SLAM.
3. Navigate to goals with global/local planning and obstacle avoidance (Nav2).
4. Provide a vision-ready pipeline and evaluate everything quantitatively.

## 3. System Overview
**Platform:** TurtleBot3 Waffle Pi – differential drive (wheel radius 0.033 m, separation 0.288 m, max 0.26 m/s), 360° 2D LiDAR
(0.12–3.5 m, 10 Hz), IMU, RGB camera (62.2° HFOV). The simulated model keeps these specifications with simplified geometry.
**Simulator:** Gazebo (DART physics, ogre2 sensors, DiffDrive plugin); `ros_gz_bridge` exposes `/scan /odom /tf /imu /camera/image_raw /cmd_vel`.
**Environment:** 10 × 10 m arena, three rooms joined by 1.4 m doorways, nine obstacles, three coloured poles.
**Architecture:** Gazebo → bridge → slam_toolbox / AMCL → Nav2 (planner, controller, costmaps) → `/cmd_vel` → Gazebo.

## 4. Methodology
**4.1 Autonomous exploration.** Own frontier-based explorer: frontier cells (free cells next to unknown space) are detected on the live SLAM map and
clustered; the robot plans an A* path on an inflated traversable grid and follows it with an obstacle check on the LiDAR. A wall-following
explorer with trap escape serves as a reactive baseline.
**4.2 SLAM.** slam_toolbox online-async (Ceres scan matching, loop closure, 5 cm resolution).
**4.3 Localisation.** AMCL (likelihood-field model, 500–2000 particles) on the saved map.
**4.4 Planning/control.** NavFn global planner; DWB local planner (0.26 m/s, 1.0 rad/s); 3 × 3 m rolling local costmap; robot radius 0.22 m,
inflation 0.55 m; recovery behaviours; velocity smoother.
**4.5 Mission and logging.** `waypoint_mission` sends goals sequentially and logs success, time, path length and minimum LiDAR clearance; goals can be
fixed (YAML) or chosen automatically from the map (`waypoint_picker`: farthest-point sampling over safe, reachable cells).
**4.6 Perception.** NumPy colour segmentation of camera frames → colour, bounding box and bearing of the markers.
**4.7 Evaluation.** E1 map accuracy (precision/recall/F1 of occupied cells, 10 cm tolerance); E2 navigation (5 goals × 3 runs); E3 dynamic obstacle; E4 perception.

## 5. Results
### 5.1 Mapping (E1)
| Map | Precision | Recall | F1 |
|---|---|---|---|
| Best SLAM map (`ams_arena_slam`) | 94.8 % | 83.5 % | **88.8 %** |
| Late map after drift (`ams_arena_full`) | 46.5 % | 48.8 % | 47.6 % |

![best map](figures/map_comparison_slam.png)
*Figure 1: ground truth vs best SLAM map vs overlay (yellow = agreement).*

![drifted map](figures/map_comparison_full_drifted.png)
*Figure 2: the same arena after continued exploration: the left room is rotated by a few degrees and the upper-right room is missing.*

Mapping time: __ min (simulated) · Distance driven: __ m · Frontier explorer runs: __ *(fill from your terminal logs)*

**Interpretation.** The best map reproduces all walls, doorways and obstacles with 94.8 % precision. Recall (83.5 %) is limited by obstacle faces
and wall ends that the LiDAR never saw. Continued exploration *after* the map was complete degraded it (Figure 2): scan matching in rooms with long
featureless walls drifts in heading, and no loop closure corrected it. We therefore keep snapshots and stop exploring once coverage is complete.

### 5.2 Navigation (E2)  *(run `./scripts/05_navigation_on_saved_map.sh` three times; read `~/ams_results/*_summary.csv`)*
| Run | Goals reached | Total time (s) | Path length (m) | Min clearance (m) |
|---|---|---|---|---|
| 1 | /5 | | | |
| 2 | /5 | | | |
| 3 | /5 | | | |
![mission](figures/mission_plot.png)
*(copy `~/ams_results/mission_plot.png` to `docs/figures/`)*

### 5.3 Dynamic obstacle (E3)
Obstacle spawned at (__, __) at t = __ s; Nav2 re-planned: yes/no; extra time = __ s; extra path = __ m.

### 5.4 Perception (E4)
| Marker | Detected | Bearing error (°) |
|---|---|---|
| red | | |
| green | | |
| blue | | |

## 6. Discussion
Strengths: fully autonomous pipeline, repeatable, quantitative evaluation. Limitations: 2D LiDAR only, static-map assumption, simplified robot geometry,
ideal sensors apart from 1 cm range noise, SLAM drift without loop closure (Figure 2). Sim-to-real: identical ROS 2 interfaces; the real robot needs
`turtlebot3_bringup`, tuned noise/friction parameters and a re-tuned inflation radius.

## 7. Conclusion and Future Work
Summarise which objectives were met. Future work: drift-aware exploration (stop at coverage threshold, pose-graph optimisation), 3D/visual SLAM,
learned object detection (YOLO) for semantic goals, multi-robot mapping, deployment on the physical Waffle Pi.

## References
- Macenski et al., "The Marathon 2: A Navigation System", IROS 2020 (Nav2).
- Macenski & Jambrecic, "SLAM Toolbox: SLAM for the dynamic world", JOSS 2021.
- Gazebo documentation (gazebosim.org); ROBOTIS TurtleBot3 e-Manual (emanual.robotis.com).
- Thrun, Burgard, Fox, *Probabilistic Robotics*, MIT Press, 2005.
