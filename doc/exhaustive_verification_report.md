# BIOBUZZ Autonomous Exhaustive Closed-Loop Verification Report

## Summary Metrics
- **Total Closed-Loop Trajectories Verified**: `1368`
- **Hard/Soft Collisions (Walls, Hive Legs, Flowers)**: `0`
- **Path Follower 6s Stalls / Timeouts**: `0`
- **30.0s Match Completion & Clean Park Rate**: `100.0%` (`1368 / 1368`)
- **2-Cycle + Park Finish Time Range**: `7.06s` – `11.16s` (avg `9.41s`)
- **3-Cycle + Park Finish Time Range**: `14.58s` – `18.00s` (avg `15.83s`, `224/224` complete all 3 shots before 26.5s cutoff)
- **4-Cycle (16-Pollen Sweep) + Park Finish Time Range**: `19.80s` – `22.34s` (avg `20.89s`, `96/96` fire all 4 shots; optimal Red/Blue sweeps finish 4th shot feed @ `18.00s` before unchanged `<=26.50s` cutoff)
- **26.5s Emergency Cutoff Stress Runs**: `11` tested (all preempted cleanly and parked before `30.0s`)
- **Half-Tile Park Zone (`12" x 24"`) Footprint**: Avg `40.95 sq in` (`14.2%` of park, `7.0" x 5.0"` nominal), `0` opposite-half intrusions (`>= 6.76"` buffer to midline), min `18"x18"` opposite-end partner clearance `0.71"`

## Flagship 4-Cycle 16-Pollen Sweep Timeline (`RED_AUDIENCE_C1_ANGLED__C2_GARDEN_CORRIDOR_AUDIENCE_ANGLED__C3_RED_GARDEN_SIDE_CORRIDOR_AUDIENCE_ANGLED__C4_RED_PARK_SIDE_CORRIDOR_FAR_SIDE_ANGLED__PK_TOP_HALF_CORRIDOR`)

| Time Window | Activity | Start Pose `(X, Y, H°)` | End Pose `(X, Y, H°)` | Dist (`in`) | Min Clear (`in`) | Step Detail |
|---|---|---|---|---|---|---|
| `0.00s - 0.90s` | `TRAVERSE` | `(32.8, 8.5, 90°)` | `(32.8, 23.9, 58°)` | `17.4"` | `0.10"` | C1: Moving off wall to ANGLED Shoot Pos... |
| `0.90s - 1.90s` | `AIM_AND_SHOOT` | `(32.8, 23.9, 58°)` | `(32.8, 23.9, 56°)` | `0.0"` | `12.00"` | C1 (Preload): Spinning up & checking AprilTag... |
| `1.90s - 3.65s` | `TRAVERSE` | `(32.8, 23.9, 56°)` | `(9.6, 9.4, 271°)` | `32.8"` | `0.76"` | C2: Traversing via CORRIDOR to GARDEN (4x Yellow Pollen (RED Garden))... |
| `3.65s - 4.10s` | `INTAKE_GARDEN_POLLEN` | `(9.6, 9.4, 271°)` | `(8.8, 8.5, 270°)` | `1.3"` | `-0.00"` | C2: Intaking 4x Yellow Pollen in RED Garden (flush wall seat)... |
| `4.10s - 5.77s` | `TRAVERSE` | `(8.8, 8.5, 270°)` | `(32.7, 23.9, 53°)` | `30.6"` | `0.06"` | C2: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `5.77s - 7.02s` | `AIM_AND_SHOOT` | `(32.7, 23.9, 53°)` | `(32.7, 23.9, 55°)` | `0.0"` | `11.86"` | C2: Spinning up & checking AprilTag... |
| `7.02s - 8.44s` | `TRAVERSE` | `(32.7, 23.9, 55°)` | `(20.1, 46.9, 177°)` | `28.3"` | `5.66"` | C3: Traversing via CORRIDOR to RED_GARDEN_SIDE (4x Yellow Pollen (Flower 4 Left))... |
| `8.44s - 9.45s` | `SCOOP_FLOWER_POLLEN` | `(20.1, 46.9, 177°)` | `(11.5, 47.2, 180°)` | `8.7"` | `-0.00"` | C3: Advancing +3.0" scoop flush to wall in RED_GARDEN_SIDE... |
| `9.45s - 9.71s` | `SCOOP_RETRACT` | `(11.5, 47.2, 180°)` | `(19.7, 47.0, 180°)` | `8.2"` | `0.09"` | C3: Backing 8.5" clear of RED_GARDEN_SIDE with intake active... |
| `9.71s - 11.09s` | `TRAVERSE` | `(19.7, 47.0, 180°)` | `(32.7, 24.1, 58°)` | `28.9"` | `6.30"` | C3: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `11.09s - 12.34s` | `AIM_AND_SHOOT` | `(32.7, 24.1, 58°)` | `(32.7, 24.1, 56°)` | `0.0"` | `12.14"` | C3: Spinning up & checking AprilTag... |
| `12.34s - 13.99s` | `TRAVERSE` | `(32.7, 24.1, 56°)` | `(46.5, 123.9, 90°)` | `104.3"` | `3.13"` | C4: Traversing via CORRIDOR to RED_PARK_SIDE (4x Yellow Pollen (Flower 1 Top))... |
| `13.99s - 14.98s` | `SCOOP_FLOWER_POLLEN` | `(46.5, 123.9, 90°)` | `(46.8, 132.5, 90°)` | `8.7"` | `0.00"` | C4: Advancing +3.0" scoop flush to wall in RED_PARK_SIDE... |
| `14.98s - 15.24s` | `SCOOP_RETRACT` | `(46.8, 132.5, 90°)` | `(46.8, 124.3, 90°)` | `8.2"` | `0.09"` | C4: Backing 8.5" clear of RED_PARK_SIDE with intake active... |
| `15.24s - 16.75s` | `TRAVERSE` | `(46.8, 124.3, 90°)` | `(32.8, 120.0, 307°)` | `16.7"` | `6.32"` | C4: Returning via CORRIDOR to FAR_SIDE ANGLED Shoot... |
| `16.75s - 18.00s` | `AIM_AND_SHOOT` | `(32.8, 120.0, 307°)` | `(32.8, 120.0, 305°)` | `0.0"` | `11.18"` | C4: Spinning up & checking AprilTag... |
| `18.00s - 19.85s` | `PARK_TRAVERSE` | `(32.8, 120.0, 305°)` | `(13.9, 123.5, 90°)` | `23.5"` | `5.04"` | Cycles complete! Parking (TOP_HALF via CORRIDOR)... |
| `19.85s - 19.85s` | `PARKED` | `(13.9, 123.5, 90°)` | `(12.7, 123.4, 90°)` | `1.1"` | `3.93"` | Autonomous Complete & Parked (TOP_HALF)! |

### Scoring Events
- Shot #1 @ 1.15s (AUDIENCE, 1442 RPM): Preload (4x Yellow Pollen)
- Shot #2 @ 6.02s (AUDIENCE, 1450 RPM): Collecting 4x Yellow Pollen (RED Garden)
- Shot #3 @ 11.34s (AUDIENCE, 1449 RPM): Collecting 4x Yellow Pollen (RED_GARDEN_SIDE)
- Shot #4 @ 17.00s (FAR_SIDE, 1449 RPM): Collecting 4x Yellow Pollen (RED_PARK_SIDE)
