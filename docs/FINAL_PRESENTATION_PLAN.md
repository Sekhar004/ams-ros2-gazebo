# Final presentation – slide plan (reuse your kick-off deck style) + live-demo script

| # | Slide | Content |
|---|---|---|
| 1 | Title | same as kick-off |
| 2 | Recap | goal: map unknown room → navigate autonomously (1 slide from kick-off) |
| 3 | System architecture | diagram from README (Gazebo → bridge → SLAM/Nav2) |
| 4 | Environment & robot | screenshot of arena, Waffle Pi specs |
| 5 | Mapping (SLAM) | 3 screenshots of the map growing + how the robot explores (wall-follow / bounce) |
| 6 | Map accuracy | `docs/figures/map_comparison_slam.png`, F1 = 88.8 % |
| 7 | Navigation (Nav2) | RViz with global + local plan, AMCL particles |
| 8 | Navigation results | `mission_plot.png`, success table (3 runs) |
| 9 | Obstacle avoidance | before/after screenshot of spawned box + re-plan |
| 10 | Vision | annotated camera image, bearing results |
| 11 | Challenges & lessons | **SLAM drift after the map was complete (F1 88.8 % → 47.6 %)** → keep snapshots, stop exploring at full coverage; Twist vs TwistStamped in newer Nav2; tuning inflation for 1.4 m doorways |
| 12 | Conclusion & future work | + sim-to-real path |

## 5-minute live demo (record a backup video first!)
1. `./scripts/05_navigation_on_saved_map.sh` (uses `maps/ams_arena_slam.yaml`)
2. Point out RViz: map, particles, global path (green), local plan.
3. After first waypoint: `./scripts/07_spawn_obstacle.sh 1.0 -1.0` → show re-planning.
4. Show `~/ams_results/mission_plot.png` and the CSV.
