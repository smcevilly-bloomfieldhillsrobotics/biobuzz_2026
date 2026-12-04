# BIOBUZZ Autonomous Exhaustive Closed-Loop Verification Report

## Summary Metrics
- **Total Closed-Loop Trajectories Verified**: `1368`
- **Hard/Soft Collisions (Walls, Hive Legs, Flowers)**: `0`
- **Path Follower 6s Stalls / Timeouts**: `0`
- **30.0s Match Completion & Clean Park Rate**: `100.0%` (`1368 / 1368`)
- **2-Cycle + Park Finish Time Range**: `9.50s` – `18.40s` (avg `14.16s`)
- **3-Cycle + Park Finish Time Range**: `20.24s` – `27.60s` (avg `24.70s`, `218/224` complete all 3 shots before 26.5s cutoff)
- **4-Cycle (14-Ball Sweep) + Park Finish Time Range**: `27.36s` – `29.22s` (avg `28.32s`, `42/96` fire all 4 shots; optimal Red/Blue sweeps finish 4th shot feed @ `25.91s` before unchanged `<=26.50s` cutoff)
- **26.5s Emergency Cutoff Stress Runs**: `148` tested (all preempted cleanly and parked before `30.0s`)
- **Half-Tile Park Zone (`12" x 24"`) Footprint**: Avg `6.87 sq in` (`2.4%` of park), `0` opposite-half intrusions, min `18"x18"` opposite-side partner clearance `2.46"`

## Flagship 4-Cycle 14-Ball Sweep Timeline (`RED_AUDIENCE_C1_ANGLED__C2_GARDEN_CORRIDOR_AUDIENCE_ANGLED__C3_RED_GARDEN_SIDE_CORRIDOR_AUDIENCE_ANGLED__C4_RED_PARK_SIDE_CORRIDOR_FAR_SIDE_ANGLED__PK_TOP_HALF_CORRIDOR`)

| Time Window | Activity | Start Pose `(X, Y, H°)` | End Pose `(X, Y, H°)` | Dist (`in`) | Min Clear (`in`) | Step Detail |
|---|---|---|---|---|---|---|
| `0.00s - 1.22s` | `TRAVERSE` | `(32.8, 8.5, 90°)` | `(32.8, 23.9, 58°)` | `16.3"` | `0.09"` | C1: Moving off wall to ANGLED Shoot Pos... |
| `1.22s - 2.23s` | `AIM_AND_SHOOT` | `(32.8, 23.9, 58°)` | `(32.8, 23.9, 57°)` | `0.0"` | `12.05"` | C1 (Preload): Spinning up & checking AprilTag... |
| `2.23s - 4.81s` | `TRAVERSE` | `(32.8, 23.9, 57°)` | `(8.8, 8.6, 270°)` | `42.0"` | `0.00"` | C2: Traversing via CORRIDOR to GARDEN (RED Nectar + Yellow Pollen (Garden))... |
| `4.81s - 6.82s` | `INTAKE_GARDEN_NECTAR_POLLEN` | `(8.8, 8.6, 270°)` | `(8.8, 8.5, 270°)` | `0.1"` | `-0.00"` | C2: Intaking Nectar + Pollen in RED Garden (flush wall seat)... |
| `6.82s - 9.40s` | `TRAVERSE` | `(8.8, 8.5, 270°)` | `(32.7, 23.9, 53°)` | `42.2"` | `0.00"` | C2: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `9.40s - 10.66s` | `AIM_AND_SHOOT` | `(32.7, 23.9, 53°)` | `(32.7, 23.9, 54°)` | `0.0"` | `11.87"` | C2: Spinning up & checking AprilTag... |
| `10.66s - 12.50s` | `TRAVERSE` | `(32.7, 23.9, 54°)` | `(26.6, 46.9, 177°)` | `30.5"` | `8.21"` | C3: Traversing via CORRIDOR to RED_GARDEN_SIDE (4x Yellow Pollen (Flower 4 Left))... |
| `12.50s - 12.71s` | `SCOOP_LOWER` | `(26.6, 46.9, 177°)` | `(26.6, 46.9, 178°)` | `0.0"` | `11.52"` | C3: Lowering scooper for RED_GARDEN_SIDE... |
| `12.71s - 14.34s` | `SCOOP_FLOWER_POLLEN` | `(26.6, 46.9, 178°)` | `(11.5, 47.1, 180°)` | `15.2"` | `-0.00"` | C3: Advancing +3.0" scoop flush to wall in RED_GARDEN_SIDE... |
| `14.34s - 14.89s` | `SCOOP_RETRACT` | `(11.5, 47.1, 180°)` | `(26.2, 47.0, 180°)` | `14.7"` | `0.06"` | C3: Backing 15.0" clear of RED_GARDEN_SIDE with intake active... |
| `14.89s - 14.95s` | `TRAVERSE` | `(26.2, 47.0, 180°)` | `(26.4, 47.0, 180°)` | `0.3"` | `12.05"` | C3: Raising scooper & stowing intake... |
| `14.95s - 16.78s` | `TRAVERSE` | `(26.4, 47.0, 180°)` | `(32.5, 24.1, 56°)` | `30.0"` | `10.38"` | C3: Returning via CORRIDOR to AUDIENCE ANGLED Shoot... |
| `16.78s - 18.04s` | `AIM_AND_SHOOT` | `(32.5, 24.1, 56°)` | `(33.1, 24.1, 56°)` | `0.6"` | `12.14"` | C3: Spinning up & checking AprilTag... |
| `18.04s - 20.53s` | `TRAVERSE` | `(33.1, 24.1, 56°)` | `(46.6, 117.5, 90°)` | `120.1"` | `8.77"` | C4: Traversing via CORRIDOR to RED_PARK_SIDE (4x Yellow Pollen (Flower 1 Top))... |
| `20.53s - 20.74s` | `SCOOP_LOWER` | `(46.6, 117.5, 90°)` | `(47.3, 117.5, 90°)` | `0.6"` | `12.99"` | C4: Lowering scooper for RED_PARK_SIDE... |
| `20.74s - 22.37s` | `SCOOP_FLOWER_POLLEN` | `(47.3, 117.5, 90°)` | `(46.8, 132.5, 90°)` | `15.0"` | `-0.00"` | C4: Advancing +3.0" scoop flush to wall in RED_PARK_SIDE... |
| `22.37s - 22.93s` | `SCOOP_RETRACT` | `(46.8, 132.5, 90°)` | `(46.8, 117.8, 90°)` | `14.7"` | `0.06"` | C4: Backing 15.0" clear of RED_PARK_SIDE with intake active... |
| `22.93s - 22.99s` | `TRAVERSE` | `(46.8, 117.8, 90°)` | `(46.8, 117.5, 90°)` | `0.3"` | `12.80"` | C4: Raising scooper & stowing intake... |
| `22.99s - 24.66s` | `TRAVERSE` | `(46.8, 117.5, 90°)` | `(32.8, 119.9, 307°)` | `15.1"` | `9.85"` | C4: Returning via CORRIDOR to FAR_SIDE ANGLED Shoot... |
| `24.66s - 25.91s` | `AIM_AND_SHOOT` | `(32.8, 119.9, 307°)` | `(32.8, 119.9, 306°)` | `0.0"` | `11.45"` | C4: Spinning up & checking AprilTag... |
| `25.91s - 28.52s` | `PARK_TRAVERSE` | `(32.8, 119.9, 306°)` | `(18.7, 126.0, 90°)` | `25.6"` | `5.04"` | Cycles complete! Parking (TOP_HALF via CORRIDOR)... |
| `28.52s - 28.52s` | `PARKED` | `(18.7, 126.0, 90°)` | `(18.1, 126.0, 90°)` | `0.6"` | `9.28"` | Autonomous Complete & Parked (TOP_HALF)! |

### Scoring Events
- Shot #1 @ 1.47s (AUDIENCE, 1448 RPM): Preload (Pollen + RED Nectar)
- Shot #2 @ 9.65s (AUDIENCE, 1450 RPM): Collecting RED Nectar + Yellow Pollen (Garden)
- Shot #3 @ 17.03s (AUDIENCE, 1450 RPM): Collecting 4x Yellow Pollen (RED_GARDEN_SIDE)
- Shot #4 @ 24.91s (FAR_SIDE, 1450 RPM): Collecting 4x Yellow Pollen (RED_PARK_SIDE)
