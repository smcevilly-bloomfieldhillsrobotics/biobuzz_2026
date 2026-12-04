# BIOBUZZ Autonomous Exhaustive Closed-Loop Verification Report

## Summary Metrics
- **Total Closed-Loop Trajectories Verified**: `1368`
- **Hard/Soft Collisions (Walls, Hive Legs, Flowers)**: `0`
- **Path Follower 6s Stalls / Timeouts**: `0`
- **30.0s Match Completion & Clean Park Rate**: `100.0%` (`1368 / 1368`)
- **2-Cycle + Park Finish Time Range**: `8.32s` – `17.44s` (avg `13.08s`)
- **3-Cycle + Park Finish Time Range**: `18.32s` – `26.56s` (avg `22.17s`, `224/224` complete all 3 shots before 26.5s cutoff)
- **4-Cycle (16-Pollen Sweep) + Park Finish Time Range**: `25.60s` – `29.22s` (avg `27.41s`, `88/96` fire all 4 shots; optimal Red/Blue sweeps finish 4th shot feed @ `22.89s` before unchanged `<=26.50s` cutoff)
- **26.5s Emergency Cutoff Stress Runs**: `63` tested (all preempted cleanly and parked before `30.0s`)
- **Half-Tile Park Zone (`12" x 24"`) Footprint**: Avg `37.52 sq in` (`13.0%` of park, `7.0" x 5.0"` nominal), `0` opposite-half intrusions (`>= 6.95"` buffer to midline), min `18"x18"` opposite-end partner clearance `0.85"`

## Flagship 4-Cycle 16-Pollen Sweep Timeline (`RED_AUDIENCE_C1_ANGLED__C2_GARDEN_CORRIDOR_AUDIENCE_ANGLED__C3_RED_GARDEN_SIDE_CORRIDOR_AUDIENCE_ANGLED__C4_RED_PARK_SIDE_CORRIDOR_FAR_SIDE_ANGLED__PK_TOP_HALF_CORRIDOR`)

| Time Window | Activity | Start Pose `(X, Y, H°)` | End Pose `(X, Y, H°)` | Dist (`in`) | Min Clear (`in`) | Step Detail |
|---|---|---|---|---|---|---|
| `0.00s - 1.17s` | `TRAVERSE` | `(32.8, 8.5, 90°)` | `(32.8, 23.9, 58°)` | `16.3"` | `0.09"` | C1: Moving off wall to ANGLED Shoot Pos... |
| `1.17s - 2.18s` | `AIM_AND_SHOOT` | `(32.8, 23.9, 58°)` | `(32.8, 23.9, 57°)` | `0.0"` | `12.04"` | C1 (Preload): Spinning up & checking AprilTag... |
| `2.18s - 4.43s` | `TRAVERSE` | `(32.8, 23.9, 57°)` | `(9.5, 9.3, 270°)` | `41.8"` | `0.31"` | C2: Traversing via CORRIDOR to GARDEN (4x Yellow Pollen (RED Garden))... |
| `4.43s - 4.89s` | `INTAKE_GARDEN_POLLEN` | `(9.5, 9.3, 270°)` | `(8.8, 8.5, 270°)` | `1.2"` | `-0.00"` | C2: Intaking 4x Yellow Pollen in RED Garden (flush wall seat)... |
| `4.89s - 6.89s` | `TRAVERSE` | `(8.8, 8.5, 270°)` | `(32.6, 23.9, 53°)` | `37.0"` | `0.03"` | C2: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `6.89s - 8.15s` | `AIM_AND_SHOOT` | `(32.6, 23.9, 53°)` | `(32.6, 23.9, 54°)` | `0.0"` | `11.82"` | C2: Spinning up & checking AprilTag... |
| `8.15s - 9.81s` | `TRAVERSE` | `(32.6, 23.9, 54°)` | `(26.6, 46.9, 178°)` | `30.3"` | `8.23"` | C3: Traversing via CORRIDOR to RED_GARDEN_SIDE (4x Yellow Pollen (Flower 4 Left))... |
| `9.81s - 10.02s` | `SCOOP_LOWER` | `(26.6, 46.9, 178°)` | `(26.6, 46.9, 179°)` | `0.0"` | `11.54"` | C3: Lowering scooper for RED_GARDEN_SIDE... |
| `10.02s - 11.65s` | `SCOOP_FLOWER_POLLEN` | `(26.6, 46.9, 179°)` | `(11.5, 47.1, 180°)` | `15.2"` | `-0.00"` | C3: Advancing +3.0" scoop flush to wall in RED_GARDEN_SIDE... |
| `11.65s - 12.20s` | `SCOOP_RETRACT` | `(11.5, 47.1, 180°)` | `(26.2, 47.0, 180°)` | `14.7"` | `0.06"` | C3: Backing 15.0" clear of RED_GARDEN_SIDE with intake active... |
| `12.20s - 12.26s` | `TRAVERSE` | `(26.2, 47.0, 180°)` | `(26.4, 47.0, 180°)` | `0.3"` | `12.05"` | C3: Raising scooper & stowing intake... |
| `12.26s - 14.02s` | `TRAVERSE` | `(26.4, 47.0, 180°)` | `(32.5, 24.1, 56°)` | `30.8"` | `10.39"` | C3: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `14.02s - 15.28s` | `AIM_AND_SHOOT` | `(32.5, 24.1, 56°)` | `(33.1, 24.1, 56°)` | `0.6"` | `12.12"` | C3: Spinning up & checking AprilTag... |
| `15.28s - 17.57s` | `TRAVERSE` | `(33.1, 24.1, 56°)` | `(46.6, 117.5, 90°)` | `119.8"` | `8.95"` | C4: Traversing via CORRIDOR to RED_PARK_SIDE (4x Yellow Pollen (Flower 1 Top))... |
| `17.57s - 17.78s` | `SCOOP_LOWER` | `(46.6, 117.5, 90°)` | `(47.3, 117.5, 90°)` | `0.6"` | `12.98"` | C4: Lowering scooper for RED_PARK_SIDE... |
| `17.78s - 19.41s` | `SCOOP_FLOWER_POLLEN` | `(47.3, 117.5, 90°)` | `(46.8, 132.5, 90°)` | `15.0"` | `0.00"` | C4: Advancing +3.0" scoop flush to wall in RED_PARK_SIDE... |
| `19.41s - 19.97s` | `SCOOP_RETRACT` | `(46.8, 132.5, 90°)` | `(46.8, 117.8, 90°)` | `14.7"` | `0.06"` | C4: Backing 15.0" clear of RED_PARK_SIDE with intake active... |
| `19.97s - 20.03s` | `TRAVERSE` | `(46.8, 117.8, 90°)` | `(46.8, 117.5, 90°)` | `0.3"` | `12.81"` | C4: Raising scooper & stowing intake... |
| `20.03s - 21.64s` | `TRAVERSE` | `(46.8, 117.5, 90°)` | `(32.8, 119.9, 307°)` | `15.1"` | `9.85"` | C4: Returning via CORRIDOR to FAR_SIDE ANGLED Shoot... |
| `21.64s - 22.89s` | `AIM_AND_SHOOT` | `(32.8, 119.9, 307°)` | `(32.8, 119.9, 306°)` | `0.0"` | `11.39"` | C4: Spinning up & checking AprilTag... |
| `22.89s - 25.50s` | `PARK_TRAVERSE` | `(32.8, 119.9, 306°)` | `(13.9, 123.5, 90°)` | `27.7"` | `5.15"` | Cycles complete! Parking (TOP_HALF via CORRIDOR)... |
| `25.50s - 25.50s` | `PARKED` | `(13.9, 123.5, 90°)` | `(13.3, 123.5, 90°)` | `0.6"` | `4.54"` | Autonomous Complete & Parked (TOP_HALF)! |

### Scoring Events
- Shot #1 @ 1.42s (AUDIENCE, 1448 RPM): Preload (4x Yellow Pollen)
- Shot #2 @ 7.14s (AUDIENCE, 1450 RPM): Collecting 4x Yellow Pollen (RED Garden)
- Shot #3 @ 14.27s (AUDIENCE, 1450 RPM): Collecting 4x Yellow Pollen (RED_GARDEN_SIDE)
- Shot #4 @ 21.89s (FAR_SIDE, 1450 RPM): Collecting 4x Yellow Pollen (RED_PARK_SIDE)
