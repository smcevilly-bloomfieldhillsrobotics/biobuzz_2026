# BIOBUZZ Autonomous Exhaustive Closed-Loop Verification Report

## Summary Metrics
- **Total Closed-Loop Trajectories Verified**: `1272`
- **Hard/Soft Collisions (Walls, Hive Legs, Flowers)**: `0`
- **Path Follower 6s Stalls / Timeouts**: `0`
- **30.0s Match Completion & Clean Park Rate**: `100.0%` (`1272 / 1272`)
- **2-Cycle + Park Finish Time Range**: `10.30s` – `19.70s` (avg `14.81s`)
- **3-Cycle + Park Finish Time Range**: `21.70s` – `28.22s` (avg `25.38s`, `212/224` complete all 3 shots before 26.5s cutoff)
- **26.5s Emergency Cutoff Stress Runs**: `74` tested (all preempted cleanly and parked before `30.0s`)
- **Half-Tile Park Zone (`12" x 24"`) Footprint**: Avg `6.85 sq in` (`2.4%` of park), `0` opposite-half intrusions, min `18"x18"` opposite-side partner clearance `2.78"`

## Sample 3-Cycle Flagship Timeline (`RED_AUDIENCE_C1_ANGLED__C2_GARDEN_CORRIDOR_AUDIENCE_STRAIGHT__C3_RED_PARK_SIDE_CENTER_FAR_SIDE_STRAIGHT__PK_BOTTOM_HALF_CORRIDOR`)

| Time Window | Activity | Start Pose `(X, Y, H°)` | End Pose `(X, Y, H°)` | Dist (`in`) | Min Clear (`in`) | Step Detail |
|---|---|---|---|---|---|---|
| `0.00s - 1.22s` | `TRAVERSE` | `(32.8, 8.5, 90°)` | `(32.8, 23.9, 58°)` | `16.3"` | `0.09"` | C1: Moving off wall to ANGLED Shoot Pos... |
| `1.22s - 2.23s` | `AIM_AND_SHOOT` | `(32.8, 23.9, 58°)` | `(32.8, 23.9, 57°)` | `0.0"` | `12.05"` | C1 (Preload): Spinning up & checking AprilTag... |
| `2.23s - 5.34s` | `TRAVERSE` | `(32.8, 23.9, 57°)` | `(8.8, 8.6, 270°)` | `43.8"` | `0.00"` | C2: Traversing via CORRIDOR to GARDEN (RED Nectar + Yellow Pollen (Garden))... |
| `5.34s - 7.35s` | `INTAKE_GARDEN_NECTAR_POLLEN` | `(8.8, 8.6, 270°)` | `(8.8, 8.5, 270°)` | `0.1"` | `-0.00"` | C2: Intaking Nectar + Pollen in RED Garden (flush wall seat)... |
| `7.35s - 10.53s` | `TRAVERSE` | `(8.8, 8.5, 270°)` | `(57.0, 14.1, 89°)` | `78.8"` | `0.00"` | C2: Returning via CORRIDOR to AUDIENCE STRAIGHT Shoot... |
| `10.53s - 11.79s` | `AIM_AND_SHOOT` | `(57.0, 14.1, 89°)` | `(57.0, 13.3, 89°)` | `0.8"` | `4.69"` | C2: Spinning up & checking AprilTag... |
| `11.79s - 14.80s` | `TRAVERSE` | `(57.0, 13.3, 89°)` | `(46.9, 117.5, 90°)` | `144.3"` | `4.78"` | C3: Traversing via CENTER to RED_PARK_SIDE (4x Yellow Pollen (Flower 1 Top))... |
| `14.80s - 15.01s` | `SCOOP_LOWER` | `(46.9, 117.5, 90°)` | `(46.3, 117.5, 90°)` | `0.6"` | `12.99"` | C3: Lowering scooper for RED_PARK_SIDE... |
| `15.01s - 16.64s` | `SCOOP_FLOWER_POLLEN` | `(46.3, 117.5, 90°)` | `(46.8, 132.5, 90°)` | `15.0"` | `0.00"` | C3: Advancing +3.0" scoop flush to wall in RED_PARK_SIDE... |
| `16.64s - 17.20s` | `SCOOP_RETRACT` | `(46.8, 132.5, 90°)` | `(46.8, 117.8, 90°)` | `14.7"` | `0.06"` | C3: Backing 15.0" clear of RED_PARK_SIDE with intake active... |
| `17.20s - 17.26s` | `TRAVERSE` | `(46.8, 117.8, 90°)` | `(46.8, 117.5, 90°)` | `0.3"` | `12.81"` | C3: Raising scooper & stowing intake... |
| `17.26s - 19.53s` | `TRAVERSE` | `(46.8, 117.5, 90°)` | `(69.0, 129.9, 271°)` | `35.5"` | `5.48"` | C3: Returning via CENTER to FAR_SIDE STRAIGHT Shoot... |
| `19.53s - 20.78s` | `AIM_AND_SHOOT` | `(69.0, 129.9, 271°)` | `(69.0, 130.7, 271°)` | `0.8"` | `4.68"` | C3: Spinning up & checking AprilTag... |
| `20.78s - 24.08s` | `PARK_TRAVERSE` | `(69.0, 130.7, 271°)` | `(18.7, 90.0, 90°)` | `92.7"` | `4.77"` | Cycles complete! Parking (BOTTOM_HALF via CORRIDOR)... |
| `24.08s - 24.08s` | `PARKED` | `(18.7, 90.0, 90°)` | `(18.1, 90.0, 90°)` | `0.6"` | `9.30"` | Autonomous Complete & Parked (BOTTOM_HALF)! |

### Scoring Events
- Shot #1 @ 1.47s (AUDIENCE, 1448 RPM): Preload (Pollen + RED Nectar)
- Shot #2 @ 10.78s (AUDIENCE, 1447 RPM): Collecting RED Nectar + Yellow Pollen (Garden)
- Shot #3 @ 19.78s (FAR_SIDE, 1444 RPM): Collecting 4x Yellow Pollen (RED_PARK_SIDE)
