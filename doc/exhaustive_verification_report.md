# BIOBUZZ Autonomous Exhaustive Closed-Loop Verification Report

## Summary Metrics
- **Total Closed-Loop Trajectories Verified**: `1368`
- **Hard/Soft Collisions (Walls, Hive Legs, Flowers)**: `0`
- **Path Follower 6s Stalls / Timeouts**: `0`
- **30.0s Match Completion & Clean Park Rate**: `100.0%` (`1368 / 1368`)
- **2-Cycle + Park Finish Time Range**: `6.82s` – `12.12s` (avg `10.01s`)
- **3-Cycle + Park Finish Time Range**: `14.20s` – `19.78s` (avg `16.77s`, `224/224` complete all 3 shots before 26.5s cutoff)
- **4-Cycle (16-Pollen Sweep) + Park Finish Time Range**: `20.74s` – `23.90s` (avg `22.01s`, `96/96` fire all 4 shots; optimal Red/Blue sweeps finish 4th shot feed @ `19.00s` before unchanged `<=26.50s` cutoff)
- **26.5s Emergency Cutoff Stress Runs**: `14` tested (all preempted cleanly and parked before `30.0s`)
- **Half-Tile Park Zone (`12" x 24"`) Footprint**: Avg `40.67 sq in` (`14.1%` of park, `7.0" x 5.0"` nominal), `0` opposite-half intrusions (`>= 6.76"` buffer to midline), min `18"x18"` opposite-end partner clearance `0.72"`

## Flagship 4-Cycle 16-Pollen Sweep Timeline (`RED_FASTEST_AUDIENCE_C1_ANGLED__C2_GARDEN_CORRIDOR_AUDIENCE_ANGLED__C3_RED_GARDEN_SIDE_CORRIDOR_AUDIENCE_ANGLED__C4_RED_PARK_SIDE_CORRIDOR_FAR_SIDE_ANGLED__PK_TOP_HALF_CORRIDOR`)

| Time Window | Activity | Start Pose `(X, Y, H°)` | End Pose `(X, Y, H°)` | Dist (`in`) | Min Clear (`in`) | Step Detail |
|---|---|---|---|---|---|---|
| `0.00s - 0.90s` | `TRAVERSE` | `(32.8, 8.5, 90°)` | `(32.8, 23.9, 58°)` | `17.4"` | `0.10"` | C1: Moving off wall to ANGLED Shoot Pos... |
| `0.90s - 1.90s` | `AIM_AND_SHOOT` | `(32.8, 23.9, 58°)` | `(32.8, 23.9, 56°)` | `0.0"` | `12.00"` | C1 (Preload): Spinning up & checking AprilTag... |
| `1.90s - 3.54s` | `TRAVERSE` | `(32.8, 23.9, 56°)` | `(9.6, 9.4, 271°)` | `32.9"` | `0.71"` | C2: Traversing via FASTEST to GARDEN (4x Yellow Pollen (RED Garden))... |
| `3.54s - 3.82s` | `INTAKE_GARDEN_POLLEN` | `(9.6, 9.4, 271°)` | `(8.8, 8.5, 270°)` | `1.2"` | `-0.00"` | C2: Intaking 4x Yellow Pollen in RED Garden (flush wall seat)... |
| `3.82s - 5.49s` | `TRAVERSE` | `(8.8, 8.5, 270°)` | `(32.7, 23.8, 53°)` | `30.5"` | `0.06"` | C2: Returning via FASTEST to AUDIENCE ANGLED Shoot... |
| `5.49s - 6.74s` | `AIM_AND_SHOOT` | `(32.7, 23.8, 53°)` | `(32.7, 23.8, 55°)` | `0.0"` | `11.78"` | C2: Spinning up & checking AprilTag... |
| `6.74s - 8.14s` | `TRAVERSE` | `(32.7, 23.8, 55°)` | `(26.5, 47.9, 177°)` | `27.2"` | `8.32"` | C3: Traversing via FASTEST to RED_GARDEN_SIDE (4x Yellow Pollen (Flower 4 Left))... |
| `8.14s - 9.74s` | `SCOOP_FLOWER_POLLEN` | `(26.5, 47.9, 177°)` | `(12.5, 48.2, 180°)` | `14.1"` | `-0.00"` | C3: Advancing +4.0" scoop flush to wall in RED_GARDEN_SIDE... |
| `9.74s - 10.08s` | `SCOOP_RETRACT` | `(12.5, 48.2, 180°)` | `(26.2, 48.0, 180°)` | `13.7"` | `0.09"` | C3: Backing 14.0" clear of RED_GARDEN_SIDE with intake active... |
| `10.08s - 11.45s` | `TRAVERSE` | `(26.2, 48.0, 180°)` | `(32.7, 24.0, 58°)` | `27.2"` | `8.40"` | C3: Returning via FASTEST to AUDIENCE ANGLED Shoot... |
| `11.45s - 12.70s` | `AIM_AND_SHOOT` | `(32.7, 24.0, 58°)` | `(32.7, 24.0, 56°)` | `0.0"` | `12.12"` | C3: Spinning up & checking AprilTag... |
| `12.70s - 14.31s` | `TRAVERSE` | `(32.7, 24.0, 56°)` | `(47.8, 117.6, 90°)` | `100.3"` | `3.14"` | C4: Traversing via FASTEST to RED_PARK_SIDE (4x Yellow Pollen (Flower 1 Top))... |
| `14.31s - 14.32s` | `SCOOP_LOWER` | `(47.8, 117.6, 90°)` | `(47.9, 117.7, 90°)` | `0.2"` | `13.21"` | C4: Lowering scooper for RED_PARK_SIDE... |
| `14.32s - 15.91s` | `SCOOP_FLOWER_POLLEN` | `(47.9, 117.7, 90°)` | `(48.0, 131.5, 90°)` | `13.9"` | `-0.00"` | C4: Advancing +4.0" scoop flush to wall in RED_PARK_SIDE... |
| `15.91s - 16.25s` | `SCOOP_RETRACT` | `(48.0, 131.5, 90°)` | `(48.0, 117.8, 90°)` | `13.7"` | `0.09"` | C4: Backing 14.0" clear of RED_PARK_SIDE with intake active... |
| `16.25s - 17.75s` | `TRAVERSE` | `(48.0, 117.8, 90°)` | `(32.8, 119.9, 307°)` | `17.2"` | `10.46"` | C4: Returning via FASTEST to FAR_SIDE ANGLED Shoot... |
| `17.75s - 19.00s` | `AIM_AND_SHOOT` | `(32.8, 119.9, 307°)` | `(32.8, 119.9, 305°)` | `0.0"` | `12.02"` | C4: Spinning up & checking AprilTag... |
| `19.00s - 20.85s` | `PARK_TRAVERSE` | `(32.8, 119.9, 305°)` | `(13.9, 123.5, 90°)` | `23.5"` | `5.04"` | Cycles complete! Parking (TOP_HALF via FASTEST)... |
| `20.85s - 20.85s` | `PARKED` | `(13.9, 123.5, 90°)` | `(12.7, 123.4, 90°)` | `1.1"` | `3.93"` | Autonomous Complete & Parked (TOP_HALF)! |

### Scoring Events
- Shot #1 @ 1.15s (AUDIENCE, 1442 RPM): Preload (4x Yellow Pollen)
- Shot #2 @ 5.74s (AUDIENCE, 1450 RPM): Collecting 4x Yellow Pollen (RED Garden)
- Shot #3 @ 11.70s (AUDIENCE, 1449 RPM): Collecting 4x Yellow Pollen (RED_GARDEN_SIDE)
- Shot #4 @ 18.00s (FAR_SIDE, 1449 RPM): Collecting 4x Yellow Pollen (RED_PARK_SIDE)
