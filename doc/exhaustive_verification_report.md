# BIOBUZZ Autonomous Exhaustive Closed-Loop Verification Report

## Summary Metrics
- **Total Closed-Loop Trajectories Verified**: `1912`
- **Hard/Soft Collisions (Walls, Hive Legs, Flowers)**: `0`
- **Path Follower 6s Stalls / Timeouts**: `0`
- **30.0s Match Completion & Clean Park Rate**: `100.0%` (`1912 / 1912`)
- **2-Cycle + Park Finish Time Range**: `13.68s` – `23.18s` (avg `18.32s`)
- **3-Cycle + Park Finish Time Range**: `27.04s` – `29.46s` (avg `28.18s`, `80/224` complete all 3 shots before 26.5s cutoff)
- **26.5s Emergency Cutoff Stress Runs**: `248` tested (all preempted cleanly and parked before `30.0s`)

## Sample 3-Cycle Flagship Timeline (`RED_AUDIENCE_C1_ANGLED__C2_GARDEN_CORRIDOR_AUDIENCE_STRAIGHT__C3_RED_PARK_SIDE_CENTER_FAR_SIDE_STRAIGHT__PK_BOTTOM_HALF_CORRIDOR`)

| Time Window | Activity | Start Pose `(X, Y, H°)` | End Pose `(X, Y, H°)` | Dist (`in`) | Min Clear (`in`) | Step Detail |
|---|---|---|---|---|---|---|
| `0.00s - 1.22s` | `TRAVERSE` | `(32.8, 8.5, 90°)` | `(32.8, 23.9, 58°)` | `16.3"` | `0.09"` | C1: Moving off wall to ANGLED Shoot Pos... |
| `1.22s - 3.64s` | `AIM_AND_SHOOT` | `(32.8, 23.9, 58°)` | `(32.8, 23.9, 57°)` | `0.0"` | `12.05"` | C1 (Preload): Spinning up & checking AprilTag... |
| `3.64s - 6.75s` | `TRAVERSE` | `(32.8, 23.9, 57°)` | `(8.8, 8.6, 270°)` | `43.8"` | `0.00"` | C2: Traversing via CORRIDOR to GARDEN (RED Nectar + Yellow Pollen (Garden))... |
| `6.75s - 8.76s` | `INTAKE_GARDEN_NECTAR_POLLEN` | `(8.8, 8.6, 270°)` | `(8.8, 8.5, 270°)` | `0.1"` | `-0.00"` | C2: Intaking Nectar + Pollen in RED Garden (flush wall seat)... |
| `8.76s - 11.94s` | `TRAVERSE` | `(8.8, 8.5, 270°)` | `(57.0, 14.1, 89°)` | `78.8"` | `0.00"` | C2: Returning via CORRIDOR to AUDIENCE STRAIGHT Shoot... |
| `11.94s - 14.42s` | `AIM_AND_SHOOT` | `(57.0, 14.1, 89°)` | `(57.0, 13.3, 89°)` | `0.8"` | `4.69"` | C2: Spinning up & checking AprilTag... |
| `14.42s - 17.43s` | `TRAVERSE` | `(57.0, 13.3, 89°)` | `(46.9, 117.5, 90°)` | `144.3"` | `4.78"` | C3: Traversing via CENTER to RED_PARK_SIDE (4x Yellow Pollen (Flower 1 Top))... |
| `17.43s - 17.84s` | `SCOOP_LOWER` | `(46.9, 117.5, 90°)` | `(46.3, 117.5, 90°)` | `0.6"` | `12.99"` | C3: Lowering scooper for RED_PARK_SIDE... |
| `17.84s - 20.15s` | `SCOOP_FLOWER_POLLEN` | `(46.3, 117.5, 90°)` | `(46.8, 132.5, 90°)` | `15.0"` | `-0.00"` | C3: Advancing +3.0" scoop flush to wall in RED_PARK_SIDE... |
| `20.15s - 20.95s` | `SCOOP_RETRACT` | `(46.8, 132.5, 90°)` | `(46.8, 117.9, 90°)` | `14.6"` | `0.05"` | C3: Backing 15.0" clear of RED_PARK_SIDE with intake active... |
| `20.95s - 21.11s` | `TRAVERSE` | `(46.8, 117.9, 90°)` | `(46.8, 117.6, 90°)` | `0.2"` | `12.66"` | C3: Raising scooper & stowing intake... |
| `21.11s - 23.38s` | `TRAVERSE` | `(46.8, 117.6, 90°)` | `(69.0, 129.9, 271°)` | `35.4"` | `5.45"` | C3: Returning via CENTER to FAR_SIDE STRAIGHT Shoot... |
| `23.38s - 25.72s` | `AIM_AND_SHOOT` | `(69.0, 129.9, 271°)` | `(69.0, 130.7, 271°)` | `0.8"` | `4.67"` | C3: Spinning up & checking AprilTag... |
| `25.72s - 28.79s` | `EMERGENCY_PARK_TRAVERSE` | `(69.0, 130.7, 271°)` | `(14.9, 102.0, 90°)` | `84.5"` | `4.76"` | 26.5s Cutoff! Preempting cycle -> Safe Park (BOTTOM_HALF via CORRIDOR)... |
| `28.79s - 28.79s` | `PARKED` | `(14.9, 102.0, 90°)` | `(14.3, 102.0, 90°)` | `0.6"` | `5.55"` | Autonomous Complete & Parked (BOTTOM_HALF)! |

### Scoring Events
- Shot #1 @ 2.23s (AUDIENCE, 1435 RPM): Preload (Pollen + RED Nectar)
- Shot #2 @ 13.01s (AUDIENCE, 1435 RPM): Collecting RED Nectar + Yellow Pollen (Garden)
- Shot #3 @ 24.56s (FAR_SIDE, 1435 RPM): Collecting 4x Yellow Pollen (RED_PARK_SIDE)
