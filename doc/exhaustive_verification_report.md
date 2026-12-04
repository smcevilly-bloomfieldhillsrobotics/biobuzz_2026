# BIOBUZZ Autonomous Exhaustive Closed-Loop Verification Report

## Summary Metrics
- **Total Closed-Loop Trajectories Verified**: `1368`
- **Hard/Soft Collisions (Walls, Hive Legs, Flowers)**: `0`
- **Path Follower 6s Stalls / Timeouts**: `0`
- **30.0s Match Completion & Clean Park Rate**: `100.0%` (`1368 / 1368`)
- **2-Cycle + Park Finish Time Range**: `9.50s` – `18.04s` (avg `13.90s`)
- **3-Cycle + Park Finish Time Range**: `20.36s` – `27.60s` (avg `24.05s`, `222/224` complete all 3 shots before 26.5s cutoff)
- **4-Cycle (16-Pollen Sweep) + Park Finish Time Range**: `27.34s` – `29.40s` (avg `28.31s`, `46/96` fire all 4 shots; optimal Red/Blue sweeps finish 4th shot feed @ `25.01s` before unchanged `<=26.50s` cutoff)
- **26.5s Emergency Cutoff Stress Runs**: `94` tested (all preempted cleanly and parked before `30.0s`)
- **Half-Tile Park Zone (`12" x 24"`) Footprint**: Avg `37.59 sq in` (`13.1%` of park, `7.0" x 5.0"` nominal), `0` opposite-half intrusions (`>= 6.93"` buffer to midline), min `18"x18"` opposite-end partner clearance `0.83"`

## Flagship 4-Cycle 16-Pollen Sweep Timeline (`RED_AUDIENCE_C1_ANGLED__C2_GARDEN_CORRIDOR_AUDIENCE_ANGLED__C3_RED_GARDEN_SIDE_CORRIDOR_AUDIENCE_ANGLED__C4_RED_PARK_SIDE_CORRIDOR_FAR_SIDE_ANGLED__PK_TOP_HALF_CORRIDOR`)

| Time Window | Activity | Start Pose `(X, Y, H°)` | End Pose `(X, Y, H°)` | Dist (`in`) | Min Clear (`in`) | Step Detail |
|---|---|---|---|---|---|---|
| `0.00s - 1.22s` | `TRAVERSE` | `(32.8, 8.5, 90°)` | `(32.8, 23.9, 58°)` | `16.3"` | `0.09"` | C1: Moving off wall to ANGLED Shoot Pos... |
| `1.22s - 2.23s` | `AIM_AND_SHOOT` | `(32.8, 23.9, 58°)` | `(32.8, 23.9, 57°)` | `0.0"` | `12.05"` | C1 (Preload): Spinning up & checking AprilTag... |
| `2.23s - 4.81s` | `TRAVERSE` | `(32.8, 23.9, 57°)` | `(8.8, 8.6, 270°)` | `42.0"` | `0.00"` | C2: Traversing via CORRIDOR to GARDEN (4x Yellow Pollen (RED Garden))... |
| `4.81s - 5.92s` | `INTAKE_GARDEN_POLLEN` | `(8.8, 8.6, 270°)` | `(8.8, 8.5, 270°)` | `0.1"` | `-0.00"` | C2: Intaking 4x Yellow Pollen in RED Garden (flush wall seat)... |
| `5.92s - 8.50s` | `TRAVERSE` | `(8.8, 8.5, 270°)` | `(32.7, 23.9, 53°)` | `42.2"` | `0.00"` | C2: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `8.50s - 9.76s` | `AIM_AND_SHOOT` | `(32.7, 23.9, 53°)` | `(32.7, 23.9, 54°)` | `0.0"` | `11.87"` | C2: Spinning up & checking AprilTag... |
| `9.76s - 11.60s` | `TRAVERSE` | `(32.7, 23.9, 54°)` | `(26.6, 46.9, 177°)` | `30.5"` | `8.21"` | C3: Traversing via CORRIDOR to RED_GARDEN_SIDE (4x Yellow Pollen (Flower 4 Left))... |
| `11.60s - 11.81s` | `SCOOP_LOWER` | `(26.6, 46.9, 177°)` | `(26.6, 46.9, 178°)` | `0.0"` | `11.52"` | C3: Lowering scooper for RED_GARDEN_SIDE... |
| `11.81s - 13.44s` | `SCOOP_FLOWER_POLLEN` | `(26.6, 46.9, 178°)` | `(11.5, 47.1, 180°)` | `15.2"` | `-0.00"` | C3: Advancing +3.0" scoop flush to wall in RED_GARDEN_SIDE... |
| `13.44s - 13.99s` | `SCOOP_RETRACT` | `(11.5, 47.1, 180°)` | `(26.2, 47.0, 180°)` | `14.7"` | `0.06"` | C3: Backing 15.0" clear of RED_GARDEN_SIDE with intake active... |
| `13.99s - 14.05s` | `TRAVERSE` | `(26.2, 47.0, 180°)` | `(26.4, 47.0, 180°)` | `0.3"` | `12.05"` | C3: Raising scooper & stowing intake... |
| `14.05s - 15.88s` | `TRAVERSE` | `(26.4, 47.0, 180°)` | `(32.5, 24.1, 56°)` | `30.0"` | `10.38"` | C3: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `15.88s - 17.14s` | `AIM_AND_SHOOT` | `(32.5, 24.1, 56°)` | `(33.1, 24.1, 56°)` | `0.6"` | `12.14"` | C3: Spinning up & checking AprilTag... |
| `17.14s - 19.63s` | `TRAVERSE` | `(33.1, 24.1, 56°)` | `(46.6, 117.5, 90°)` | `120.1"` | `8.77"` | C4: Traversing via CORRIDOR to RED_PARK_SIDE (4x Yellow Pollen (Flower 1 Top))... |
| `19.63s - 19.84s` | `SCOOP_LOWER` | `(46.6, 117.5, 90°)` | `(47.3, 117.5, 90°)` | `0.6"` | `12.99"` | C4: Lowering scooper for RED_PARK_SIDE... |
| `19.84s - 21.47s` | `SCOOP_FLOWER_POLLEN` | `(47.3, 117.5, 90°)` | `(46.8, 132.5, 90°)` | `15.0"` | `-0.00"` | C4: Advancing +3.0" scoop flush to wall in RED_PARK_SIDE... |
| `21.47s - 22.03s` | `SCOOP_RETRACT` | `(46.8, 132.5, 90°)` | `(46.8, 117.8, 90°)` | `14.7"` | `0.06"` | C4: Backing 15.0" clear of RED_PARK_SIDE with intake active... |
| `22.03s - 22.09s` | `TRAVERSE` | `(46.8, 117.8, 90°)` | `(46.8, 117.5, 90°)` | `0.3"` | `12.80"` | C4: Raising scooper & stowing intake... |
| `22.09s - 23.76s` | `TRAVERSE` | `(46.8, 117.5, 90°)` | `(32.8, 119.9, 307°)` | `15.1"` | `9.85"` | C4: Returning via CORRIDOR to FAR_SIDE ANGLED Shoot... |
| `23.76s - 25.01s` | `AIM_AND_SHOOT` | `(32.8, 119.9, 307°)` | `(32.8, 119.9, 306°)` | `0.0"` | `11.45"` | C4: Spinning up & checking AprilTag... |
| `25.01s - 27.67s` | `PARK_TRAVERSE` | `(32.8, 119.9, 306°)` | `(13.9, 123.5, 90°)` | `27.7"` | `5.14"` | Cycles complete! Parking (TOP_HALF via CORRIDOR)... |
| `27.67s - 27.67s` | `PARKED` | `(13.9, 123.5, 90°)` | `(13.3, 123.5, 90°)` | `0.6"` | `4.53"` | Autonomous Complete & Parked (TOP_HALF)! |

### Scoring Events
- Shot #1 @ 1.47s (AUDIENCE, 1448 RPM): Preload (4x Yellow Pollen)
- Shot #2 @ 8.75s (AUDIENCE, 1450 RPM): Collecting 4x Yellow Pollen (RED Garden)
- Shot #3 @ 16.13s (AUDIENCE, 1450 RPM): Collecting 4x Yellow Pollen (RED_GARDEN_SIDE)
- Shot #4 @ 24.01s (FAR_SIDE, 1450 RPM): Collecting 4x Yellow Pollen (RED_PARK_SIDE)
