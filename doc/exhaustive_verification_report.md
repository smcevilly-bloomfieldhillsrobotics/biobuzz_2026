# BIOBUZZ Autonomous Exhaustive Closed-Loop Verification Report

## Summary Metrics
- **Total Closed-Loop Trajectories Verified**: `1368`
- **Hard/Soft Collisions (Walls, Hive Legs, Flowers)**: `0`
- **Path Follower 6s Stalls / Timeouts**: `0`
- **30.0s Match Completion & Clean Park Rate**: `100.0%` (`1368 / 1368`)
- **2-Cycle + Park Finish Time Range**: `6.82s` – `11.10s` (avg `9.33s`)
- **3-Cycle + Park Finish Time Range**: `14.16s` – `17.80s` (avg `15.63s`, `224/224` complete all 3 shots before 26.5s cutoff)
- **4-Cycle (16-Pollen Sweep) + Park Finish Time Range**: `19.50s` – `22.16s` (avg `20.65s`, `96/96` fire all 4 shots; optimal Red/Blue sweeps finish 4th shot feed @ `17.72s` before unchanged `<=26.50s` cutoff)
- **26.5s Emergency Cutoff Stress Runs**: `9` tested (all preempted cleanly and parked before `30.0s`)
- **Half-Tile Park Zone (`12" x 24"`) Footprint**: Avg `40.95 sq in` (`14.2%` of park, `7.0" x 5.0"` nominal), `0` opposite-half intrusions (`>= 6.76"` buffer to midline), min `18"x18"` opposite-end partner clearance `0.71"`

## Flagship 4-Cycle 16-Pollen Sweep Timeline (`RED_AUDIENCE_C1_ANGLED__C2_GARDEN_CORRIDOR_AUDIENCE_ANGLED__C3_RED_GARDEN_SIDE_CORRIDOR_AUDIENCE_ANGLED__C4_RED_PARK_SIDE_CORRIDOR_FAR_SIDE_ANGLED__PK_TOP_HALF_CORRIDOR`)

| Time Window | Activity | Start Pose `(X, Y, H°)` | End Pose `(X, Y, H°)` | Dist (`in`) | Min Clear (`in`) | Step Detail |
|---|---|---|---|---|---|---|
| `0.00s - 0.90s` | `TRAVERSE` | `(32.8, 8.5, 90°)` | `(32.8, 23.9, 58°)` | `17.4"` | `0.10"` | C1: Moving off wall to ANGLED Shoot Pos... |
| `0.90s - 1.90s` | `AIM_AND_SHOOT` | `(32.8, 23.9, 58°)` | `(32.8, 23.9, 56°)` | `0.0"` | `12.00"` | C1 (Preload): Spinning up & checking AprilTag... |
| `1.90s - 3.54s` | `TRAVERSE` | `(32.8, 23.9, 56°)` | `(9.6, 9.4, 271°)` | `32.9"` | `0.71"` | C2: Traversing via CORRIDOR to GARDEN (4x Yellow Pollen (RED Garden))... |
| `3.54s - 3.82s` | `INTAKE_GARDEN_POLLEN` | `(9.6, 9.4, 271°)` | `(8.8, 8.5, 270°)` | `1.2"` | `-0.00"` | C2: Intaking 4x Yellow Pollen in RED Garden (flush wall seat)... |
| `3.82s - 5.49s` | `TRAVERSE` | `(8.8, 8.5, 270°)` | `(32.7, 23.8, 53°)` | `30.5"` | `0.06"` | C2: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `5.49s - 6.74s` | `AIM_AND_SHOOT` | `(32.7, 23.8, 53°)` | `(32.7, 23.8, 55°)` | `0.0"` | `11.78"` | C2: Spinning up & checking AprilTag... |
| `6.74s - 8.16s` | `TRAVERSE` | `(32.7, 23.8, 55°)` | `(20.1, 46.9, 177°)` | `28.3"` | `5.65"` | C3: Traversing via CORRIDOR to RED_GARDEN_SIDE (4x Yellow Pollen (Flower 4 Left))... |
| `8.16s - 9.17s` | `SCOOP_FLOWER_POLLEN` | `(20.1, 46.9, 177°)` | `(11.5, 47.2, 180°)` | `8.7"` | `-0.00"` | C3: Advancing +3.0" scoop flush to wall in RED_GARDEN_SIDE... |
| `9.17s - 9.43s` | `SCOOP_RETRACT` | `(11.5, 47.2, 180°)` | `(19.7, 47.0, 180°)` | `8.2"` | `0.09"` | C3: Backing 8.5" clear of RED_GARDEN_SIDE with intake active... |
| `9.43s - 10.81s` | `TRAVERSE` | `(19.7, 47.0, 180°)` | `(32.7, 24.1, 58°)` | `28.9"` | `6.30"` | C3: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `10.81s - 12.06s` | `AIM_AND_SHOOT` | `(32.7, 24.1, 58°)` | `(32.7, 24.1, 56°)` | `0.0"` | `12.14"` | C3: Spinning up & checking AprilTag... |
| `12.06s - 13.71s` | `TRAVERSE` | `(32.7, 24.1, 56°)` | `(46.5, 123.9, 90°)` | `104.3"` | `3.13"` | C4: Traversing via CORRIDOR to RED_PARK_SIDE (4x Yellow Pollen (Flower 1 Top))... |
| `13.71s - 14.70s` | `SCOOP_FLOWER_POLLEN` | `(46.5, 123.9, 90°)` | `(46.8, 132.5, 90°)` | `8.7"` | `0.00"` | C4: Advancing +3.0" scoop flush to wall in RED_PARK_SIDE... |
| `14.70s - 14.96s` | `SCOOP_RETRACT` | `(46.8, 132.5, 90°)` | `(46.8, 124.3, 90°)` | `8.2"` | `0.09"` | C4: Backing 8.5" clear of RED_PARK_SIDE with intake active... |
| `14.96s - 16.47s` | `TRAVERSE` | `(46.8, 124.3, 90°)` | `(32.8, 120.0, 307°)` | `16.7"` | `6.32"` | C4: Returning via CORRIDOR to FAR_SIDE ANGLED Shoot... |
| `16.47s - 17.72s` | `AIM_AND_SHOOT` | `(32.8, 120.0, 307°)` | `(32.8, 120.0, 305°)` | `0.0"` | `11.18"` | C4: Spinning up & checking AprilTag... |
| `17.72s - 19.57s` | `PARK_TRAVERSE` | `(32.8, 120.0, 305°)` | `(13.9, 123.5, 90°)` | `23.5"` | `5.04"` | Cycles complete! Parking (TOP_HALF via CORRIDOR)... |
| `19.57s - 19.57s` | `PARKED` | `(13.9, 123.5, 90°)` | `(12.7, 123.4, 90°)` | `1.1"` | `3.93"` | Autonomous Complete & Parked (TOP_HALF)! |

### Scoring Events
- Shot #1 @ 1.15s (AUDIENCE, 1442 RPM): Preload (4x Yellow Pollen)
- Shot #2 @ 5.74s (AUDIENCE, 1450 RPM): Collecting 4x Yellow Pollen (RED Garden)
- Shot #3 @ 11.06s (AUDIENCE, 1449 RPM): Collecting 4x Yellow Pollen (RED_GARDEN_SIDE)
- Shot #4 @ 16.72s (FAR_SIDE, 1449 RPM): Collecting 4x Yellow Pollen (RED_PARK_SIDE)
