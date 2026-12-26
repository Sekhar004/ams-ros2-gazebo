# Maps
| File | What it is |
|---|---|
| `ams_arena.{yaml,pgm}` | **Ground truth** map generated from the world geometry (used to score SLAM) |
| `ams_arena_slam.{yaml,pgm}` | **Best SLAM map** (copy of `ams_arena_checkpoint`) - F1 = 88.8 % vs ground truth. **Use for navigation.** |
| `ams_arena_checkpoint*.{yaml,pgm}`, `ams_arena_explored.*` | intermediate snapshots during mapping (partial / drifting) |
| `ams_arena_full.{yaml,pgm}` | later map after drift: left room tilted, upper-right room missing (F1 = 47.6 %). Do NOT navigate on it; good "lessons learned" figure for the report |
