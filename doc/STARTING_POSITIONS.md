# FTC BIOBUZZ Autonomous — Starting Positions Reference

Authoritative field-setup and code reference for all **8 competition starting positions** (`R1`–`R4` and `B1`–`B4`) used by `UniversalAutoOpMode`, `UniversalRedAutoOpMode`, and `UniversalBlueAutoOpMode`.

> **Sources of Truth**
> - Start & C1 shoot poses: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AutoRoutePlanner.kt` (`getStartPose`, `getShootPose`, `planStartToFirstShootSegments`)
> - Driver Station menu & `Start:` readout: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AutoQuickMenu.kt` (`formatStartPosition`)
> - Alliance-relative side mapping & INIT sync: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/UniversalAutoOpMode.kt`
> - Robot footprint & obstacle bounds: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroConstants.kt`, `BioBuzzFieldGeometry.kt`

---

## 1. Field Coordinates & Robot Footprint

- **Field Dimensions**: `144.0" × 144.0"` (`6 × 6` grid of `24.0"` foam tiles, Tile `1` at bottom-left `[0..24, 0..24]` across to Tile `6`, up to Tile `31`–`36` along the top wall).
- **Axes**:
  - `X`: `0.0"` = West (Left) Wall → `144.0"` = East (Right) Wall
  - `Y`: `0.0"` = South (Audience) Wall → `144.0"` = North (Far) Wall
  - `Heading`: `0°` = East (`+X`), `90°` = North (`+Y`), `180°` = West (`-X`), `270°` = South (`-Y`)
- **Robot Physical Footprint**:
  - **Width (lateral)**: `17.5"` (`±8.75"` from robot center along `X` when facing `90°` or `270°`)
  - **Length (longitudinal)**: `17.0"` (`±8.50"` from robot center along `Y` when facing `90°` or `270°`)
  - **Spin Circumradius**: `12.20"` (`hypot(8.50, 8.75)`)
- **Side Naming in Driver Station Menu (`Start Side`)**:
  - **RED**: `AUDIENCE` (`Y = 0"`) = **`GARDEN SIDE`** | `FAR_SIDE` (`Y = 144"`) = **`PARK SIDE`**
  - **BLUE**: `FAR_SIDE` (`Y = 144"`) = **`GARDEN SIDE`** | `AUDIENCE` (`Y = 0"`) = **`PARK SIDE`**
- **Quick vs. Advanced Mode**:
  - **Quick Mode** presets always use `C1 Shoot Pos = ANGLED` (`R1`, `R3`, `B2`, `B4`).
  - Press **`Y`** during `INIT` to toggle **Advanced Mode** if you need `C1 Shoot Pos = STRAIGHT` (`R2`, `R4`, `B1`, `B3`).

---

## 2. Universal Wall Setup Rules (Applies to All 8 Starts)

1. **Always Square & Flush Against the Wall**:
   - **Audience Wall starts (`R1`, `R2`, `B1`, `B2`)**: Rear bumper flat against `Y = 0.0"` (robot center `Y = 8.50"`), facing square North (`90.0°`, front bumper at `Y = 17.00"`).
   - **Far Wall starts (`R3`, `R4`, `B3`, `B4`)**: Rear bumper flat against `Y = 144.0"` (robot center `Y = 135.50"`), facing square South (`270.0°`, front bumper at `Y = 127.00"`).
2. **Never Pre-Angle the Robot on the Wall**:
   - Even when `C1 Shoot Pos = ANGLED`, place the robot completely square (`90°` or `270°`) against the wall. `planStartToFirstShootSegments` pulls straight forward off the wall to spin-safe `Y = 14.2"` (South) or `Y = 129.8"` (North) before blending the turn into the angled shoot pose so rear corners never clip the perimeter wall.
3. **Live INIT Pose Sync**:
   - `UniversalAutoOpMode.onInitLoop()` calls `follower.setPose(getStartPose())` on every loop while in `INIT`. Changing menu options or nudging the robot flush against the wall/seam during `INIT` updates the Pinpoint starting pose live until **PLAY** is pressed.
4. **Zero-Guesswork Seam Alignment**:
   - **6 of 8 starts** place a side bumper directly **flush on a tile seam**:
     - `R1`, `R3` → `X = 24.0"` seam
     - `B2`, `B4` → `X = 120.0"` seam
     - `R4`, `B1` → `X = 72.0"` center seam
   - Only `R2` (`0.25"` East of `X = 48.0"`) and `B3` (`0.25"` West of `X = 96.0"`) sit a quarter-inch inside a seam.

---

## 3. Field Layout Map of All 8 Starting Positions

```text
Y = 144" (FAR WALL) — Facing 270° South (Rear Bumper Flush on Y = 144")
    0"          24"         48"         72"         96"         120"        144"
    +-----------+-----------+-----------+-----------+-----------+-----------+
    |  Tile 31  |  Tile 32  |  Tile 33  |  Tile 34  |  Tile 35  |  Tile 36  |
    |           |[R3]   [F1]|      [R4] |   [B3]    |      [B4] | BLUE GDN  |
120"+-----------+-----------+-----------+-----------+-----------+-----------+
    | Tile 25   |           |   (Tags   |   (Tags   |           |           |
    | RED PARK  |           |   30-33)  |   42-45)  |           |           |
 96"+-----------+-----------+===HIVE====+===HIVE====+-----------+---[F2]----+
    |           |           |  RED CELL | BLUE CELL |           |           |
 72"|           |           |    (Center 72, 72)    |           |           |
 48"+---[F4]----+-----------+===HIVE====+===HIVE====+-----------+-----------+
    |           |           |   (Tags   |   (Tags   |           | Tile 12   |
    |           |           |   34-37)  |   38-41)  |           | BLUE PARK |
 24"+-----------+-----------+-----------+-----------+-----------+-----------+
    |  Tile 1   |  Tile 2   |  Tile 3   |  Tile 4   |  Tile 5   |  Tile 6   |
    | RED GDN   |[R1]       |  [R2]     |[B1]   [F3]|      [B2] |           |
  0"+-----------+-----------+-----------+-----------+-----------+-----------+
    0"          24"         48"         72"         96"         120"        144"
Y = 0" (AUDIENCE WALL) — Facing 90° North (Rear Bumper Flush on Y = 0")

Legend:
  [R1]–[R4] Red Starts   | [B1]–[B4] Blue Starts
  [F1] Flower 1 (48,144) | [F2] Flower 2 (144,96) | [F3] Flower 3 (96,0) | [F4] Flower 4 (0,48)
```

---

## 4. Quick-Reference Summary Table

| ID | Alliance | Menu `Start Side` (Enum) | `C1 Shoot Pos` | Tile | Start Pose `(X, Y, H°)` | Chassis X Span | Chassis Y Span | Physical Alignment Cue | C1 Shoot Pose `(X, Y, H°)` | Match-Start Cell |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :--- | :---: | :---: |
| **R1** | RED | `GARDEN SIDE` (`AUDIENCE`) | `ANGLED` | Tile 2 | `(32.75", 8.50", 90.0°)` | `[24.00", 41.50"]` | `[0.00", 17.00"]` | Rear on `Y=0"`; **West (left) bumper flush on `X=24"` seam** | `(32.75", 24.00", 55.5°)` | Upright |
| **R2** | RED | `GARDEN SIDE` (`AUDIENCE`) | `STRAIGHT` | Tile 3 | `(57.00", 8.50", 90.0°)` | `[48.25", 65.75"]` | `[0.00", 17.00"]` | Rear on `Y=0"`; **West (left) bumper `0.25"` East of `X=48"` seam** | `(57.00", 14.00", 90.0°)` | Upright |
| **R3** | RED | `PARK SIDE` (`FAR_SIDE`) | `ANGLED` | Tile 32 | `(32.75", 135.50", 270.0°)` | `[24.00", 41.50"]` | `[127.00", 144.00"]` | Rear on `Y=144"`; **West (right) bumper flush on `X=24"` seam** | `(32.75", 120.00", 304.5°)` | Tipped |
| **R4** | RED | `PARK SIDE` (`FAR_SIDE`) | `STRAIGHT` | Tile 33 | `(63.25", 135.50", 270.0°)` | `[54.50", 72.00"]` | `[127.00", 144.00"]` | Rear on `Y=144"`; **East (left) bumper flush on `X=72"` seam** | `(63.25", 130.00", 270.0°)` | Tipped |
| **B1** | BLUE | `PARK SIDE` (`AUDIENCE`) | `STRAIGHT` | Tile 4 | `(80.75", 8.50", 90.0°)` | `[72.00", 89.50"]` | `[0.00", 17.00"]` | Rear on `Y=0"`; **West (left) bumper flush on `X=72"` seam** | `(80.75", 14.00", 90.0°)` | Tipped |
| **B2** | BLUE | `PARK SIDE` (`AUDIENCE`) | `ANGLED` | Tile 5 | `(111.25", 8.50", 90.0°)` | `[102.50", 120.00"]` | `[0.00", 17.00"]` | Rear on `Y=0"`; **East (right) bumper flush on `X=120"` seam** | `(111.25", 24.00", 124.5°)` | Tipped |
| **B3** | BLUE | `GARDEN SIDE` (`FAR_SIDE`) | `STRAIGHT` | Tile 34 | `(87.00", 135.50", 270.0°)` | `[78.25", 95.75"]` | `[127.00", 144.00"]` | Rear on `Y=144"`; **East (left) bumper `0.25"` West of `X=96"` seam** | `(87.00", 130.00", 270.0°)` | Upright |
| **B4** | BLUE | `GARDEN SIDE` (`FAR_SIDE`) | `ANGLED` | Tile 35 | `(111.25", 135.50", 270.0°)` | `[102.50", 120.00"]` | `[127.00", 144.00"]` | Rear on `Y=144"`; **East (left) bumper flush on `X=120"` seam** | `(111.25", 120.00", 235.5°)` | Upright |

---

## 5. Detailed Documentation by Starting Position

### Red Alliance Starting Positions (`R1`–`R4`)

#### `R1` — Red Garden Side, Angled (Primary Red Start)
- **Menu Selection**: `Alliance = RED` | `Start Side = GARDEN SIDE` (`StartSide.AUDIENCE`) | `C1 Shoot Pos = ANGLED` *(default Quick Mode start)*
- **Driver Station Readout**: `Start: GARDEN SIDE | Tile 2, X=24" Seam (Audience Wall)`
- **Start Pose**: `(32.75", 8.50", 90.0°)`
- **Tile & Footprint**: Tile 2 (`X ∈ [24", 48"]`, `Y ∈ [0", 24"]`); chassis occupies `X ∈ [24.00", 41.50"]`, `Y ∈ [0.00", 17.00"]`.
- **Physical Alignment**:
  1. Press the **rear bumper** flat against the **Audience Wall** (`Y = 0.0"`), facing straight North (`90°`) into the field.
  2. Slide the robot West until its **robot-left (West) bumper** is **flush on the Tile 1 | Tile 2 seam (`X = 24.00"`)**.
- **Clearances**: Leaves Tile 1 (`X ∈ [0", 24"]`, Red Corner Garden) completely unobstructed for C2 Garden intake.
- **C1 Opening Maneuver**: Pulls straight forward to `(32.75", 14.20", 90.0°)` (`FAST` pass-through), then drives and rotates concurrently into the C1 Shoot Pose `(32.75", 24.00", 55.5°)` (`SHOOT_STOP`) while flywheels pre-spin.
- **Match-Start Vision**: Red's upright Hive cell faces the Audience side at match start (AprilTags `34–37`, valid Red range `30–37`), enabling an immediate C1 preload shot with no cross-field reroute.

---

#### `R2` — Red Garden Side, Straight
- **Menu Selection**: `Alliance = RED` | `Start Side = GARDEN SIDE` (`StartSide.AUDIENCE`) | `C1 Shoot Pos = STRAIGHT` *(Advanced Mode)*
- **Driver Station Readout**: `Start: GARDEN SIDE | Tile 3, X=48.25" (Audience Wall)`
- **Start Pose**: `(57.00", 8.50", 90.0°)`
- **Tile & Footprint**: Tile 3 (`X ∈ [48", 72"]`, `Y ∈ [0", 24"]`); chassis occupies `X ∈ [48.25", 65.75"]`, `Y ∈ [0.00", 17.00"]`.
- **Physical Alignment**:
  1. Press the **rear bumper** flat against the **Audience Wall** (`Y = 0.0"`), facing straight North (`90°`).
  2. Position the **robot-left (West) bumper** **`0.25"` East (inside Tile 3)** of the Tile 2 | Tile 3 seam (`X = 48.00"`), placing the West edge at `X = 48.25"` and the East edge `6.25"` short of the center `X = 72.00"` seam.
- **Clearances**: Keeps the robot squarely inside Tile 3, aligned with the Red Audience cell straight-on while leaving Tile 1–2 open for an alliance partner.
- **C1 Opening Maneuver**: Pulls straight forward `5.50"` at constant `90.0°` heading to C1 Shoot Pose `(57.00", 14.00", 90.0°)` (`SHOOT_STOP`).
- **Match-Start Vision**: Red's upright Hive cell faces Audience at match start (tags `34–37`); immediate straight-on shot.

---

#### `R3` — Red Park Side, Angled
- **Menu Selection**: `Alliance = RED` | `Start Side = PARK SIDE` (`StartSide.FAR_SIDE`) | `C1 Shoot Pos = ANGLED` *(Quick Mode or Advanced Mode)*
- **Driver Station Readout**: `Start: PARK SIDE | Tile 32, X=24" Seam (Far Wall)`
- **Start Pose**: `(32.75", 135.50", 270.0°)`
- **Tile & Footprint**: Tile 32 (`X ∈ [24", 48"]`, `Y ∈ [120", 144"]`); chassis occupies `X ∈ [24.00", 41.50"]`, `Y ∈ [127.00", 144.00"]`.
- **Physical Alignment**:
  1. Press the **rear bumper** flat against the **Far Wall** (`Y = 144.0"`), facing straight South (`270°`) into the field.
  2. Slide the robot West until its **robot-right (West) bumper** is **flush on the Tile 31 | Tile 32 seam (`X = 24.00"`)**.
- **Clearances**: Clears **Flower 1** (`X ∈ [45.0", 51.0"]`, `Y ∈ [139.0", 144.0"]`) by **`3.50"`** on the East side, and leaves Tile 31 open above Red Park.
- **C1 Opening Maneuver**: Pulls straight forward to `(32.75", 129.80", 270.0°)` (`FAST`), then drives and rotates concurrently into C1 Shoot Pose `(32.75", 120.00", 304.5°)` (`SHOOT_STOP`).
- **Match-Start Vision**: At match reset, Red's Far-Side cell is tipped down. With `AprilTagMode = REROUTE`, the robot checks for `1.0s` and automatically reroutes to the Audience Angled pose `(32.75", 24.00", 55.5°)` unless the Hive has already tipped. With `WAIT_IN_PLACE`, it waits for upright Red Far tags (`30–33`).

---

#### `R4` — Red Park Side, Straight
- **Menu Selection**: `Alliance = RED` | `Start Side = PARK SIDE` (`StartSide.FAR_SIDE`) | `C1 Shoot Pos = STRAIGHT` *(Advanced Mode)*
- **Driver Station Readout**: `Start: PARK SIDE | Tile 33, X=72" Seam (Far Wall)`
- **Start Pose**: `(63.25", 135.50", 270.0°)`
- **Tile & Footprint**: Tile 33 (`X ∈ [48", 72"]`, `Y ∈ [120", 144"]`); chassis occupies `X ∈ [54.50", 72.00"]`, `Y ∈ [127.00", 144.00"]`.
- **Physical Alignment**:
  1. Press the **rear bumper** flat against the **Far Wall** (`Y = 144.0"`), facing straight South (`270°`).
  2. Slide the robot East until its **robot-left (East) bumper** is **flush on the Tile 33 | Tile 34 center field seam (`X = 72.00"`)**.
- **Clearances**: Clears **Flower 1** (`X ∈ [45.0", 51.0"]`, `Y ∈ [139.0", 144.0"]`) by **`3.50"`** on the West side.
- **C1 Opening Maneuver**: Pulls straight forward `5.50"` at constant `270.0°` heading to C1 Shoot Pose `(63.25", 130.00", 270.0°)` (`SHOOT_STOP`).
- **Match-Start Vision**: Red's Far-Side cell starts tipped down; with `REROUTE`, checks for `1.0s` then reroutes to Audience Straight `(57.00", 14.00", 90.0°)`.

---

### Blue Alliance Starting Positions (`B1`–`B4`)

#### `B1` — Blue Park Side, Straight
- **Menu Selection**: `Alliance = BLUE` | `Start Side = PARK SIDE` (`StartSide.AUDIENCE`) | `C1 Shoot Pos = STRAIGHT` *(Advanced Mode)*
- **Driver Station Readout**: `Start: PARK SIDE | Tile 4, X=72" Seam (Audience Wall)`
- **Start Pose**: `(80.75", 8.50", 90.0°)`
- **Tile & Footprint**: Tile 4 (`X ∈ [72", 96"]`, `Y ∈ [0", 24"]`); chassis occupies `X ∈ [72.00", 89.50"]`, `Y ∈ [0.00", 17.00"]`.
- **Physical Alignment**:
  1. Press the **rear bumper** flat against the **Audience Wall** (`Y = 0.0"`), facing straight North (`90°`).
  2. Slide the robot West until its **robot-left (West) bumper** is **flush on the Tile 3 | Tile 4 center field seam (`X = 72.00"`)**.
- **Clearances**: Clears **Flower 3** (`X ∈ [93.0", 99.0"]`, `Y ∈ [0.0", 5.0"]`) by **`3.50"`** on the East side.
- **C1 Opening Maneuver**: Pulls straight forward `5.50"` at constant `90.0°` heading to C1 Shoot Pose `(80.75", 14.00", 90.0°)` (`SHOOT_STOP`).
- **Match-Start Vision**: At match reset, Blue's Audience cell is tipped down. With `REROUTE`, checks for `1.0s` then automatically reroutes to Far-Side Straight `(87.00", 130.00", 270.0°)`. With `WAIT_IN_PLACE`, waits for upright Blue Audience tags (`38–41`).

---

#### `B2` — Blue Park Side, Angled
- **Menu Selection**: `Alliance = BLUE` | `Start Side = PARK SIDE` (`StartSide.AUDIENCE`) | `C1 Shoot Pos = ANGLED` *(Quick Mode or Advanced Mode)*
- **Driver Station Readout**: `Start: PARK SIDE | Tile 5, X=120" Seam (Audience Wall)`
- **Start Pose**: `(111.25", 8.50", 90.0°)`
- **Tile & Footprint**: Tile 5 (`X ∈ [96", 120"]`, `Y ∈ [0", 24"]`); chassis occupies `X ∈ [102.50", 120.00"]`, `Y ∈ [0.00", 17.00"]`.
- **Physical Alignment**:
  1. Press the **rear bumper** flat against the **Audience Wall** (`Y = 0.0"`), facing straight North (`90°`).
  2. Slide the robot East until its **robot-right (East) bumper** is **flush on the Tile 5 | Tile 6 seam (`X = 120.00"`)**.
- **Clearances**: Clears **Flower 3** (`X ∈ [93.0", 99.0"]`, `Y ∈ [0.0", 5.0"]`) by **`3.50"`** on the West side, and leaves Tile 6 open below Blue Park.
- **C1 Opening Maneuver**: Pulls straight forward to `(111.25", 14.20", 90.0°)` (`FAST`), then drives and rotates concurrently into C1 Shoot Pose `(111.25", 24.00", 124.5°)` (`SHOOT_STOP`).
- **Match-Start Vision**: Blue's Audience cell starts tipped down; with `REROUTE`, checks for `1.0s` then reroutes to Far-Side Angled `(111.25", 120.00", 235.5°)`.

---

#### `B3` — Blue Garden Side, Straight
- **Menu Selection**: `Alliance = BLUE` | `Start Side = GARDEN SIDE` (`StartSide.FAR_SIDE`) | `C1 Shoot Pos = STRAIGHT` *(Advanced Mode)*
- **Driver Station Readout**: `Start: GARDEN SIDE | Tile 34, X=95.75" (Far Wall)`
- **Start Pose**: `(87.00", 135.50", 270.0°)`
- **Tile & Footprint**: Tile 34 (`X ∈ [72", 96"]`, `Y ∈ [120", 144"]`); chassis occupies `X ∈ [78.25", 95.75"]`, `Y ∈ [127.00", 144.00"]`.
- **Physical Alignment**:
  1. Press the **rear bumper** flat against the **Far Wall** (`Y = 144.0"`), facing straight South (`270°`).
  2. Position the **robot-left (East) bumper** **`0.25"` West (inside Tile 34)** of the Tile 34 | Tile 35 seam (`X = 96.00"`), placing the East edge at `X = 95.75"` and the West edge `6.25"` short of the center `X = 72.00"` seam.
- **Clearances**: Keeps the robot squarely inside Tile 34, aligned straight-on with the Blue Far-Side cell while leaving Tile 35–36 open for an alliance partner.
- **C1 Opening Maneuver**: Pulls straight forward `5.50"` at constant `270.0°` heading to C1 Shoot Pose `(87.00", 130.00", 270.0°)` (`SHOOT_STOP`).
- **Match-Start Vision**: Blue's upright Hive cell faces the Far Side at match start (AprilTags `42–45`, valid Blue range `38–45`); immediate straight-on C1 preload shot.

---

#### `B4` — Blue Garden Side, Angled (Primary Blue Start)
- **Menu Selection**: `Alliance = BLUE` | `Start Side = GARDEN SIDE` (`StartSide.FAR_SIDE`) | `C1 Shoot Pos = ANGLED` *(default Quick Mode start)*
- **Driver Station Readout**: `Start: GARDEN SIDE | Tile 35, X=120" Seam (Far Wall)`
- **Start Pose**: `(111.25", 135.50", 270.0°)`
- **Tile & Footprint**: Tile 35 (`X ∈ [96", 120"]`, `Y ∈ [120", 144"]`); chassis occupies `X ∈ [102.50", 120.00"]`, `Y ∈ [127.00", 144.00"]`.
- **Physical Alignment**:
  1. Press the **rear bumper** flat against the **Far Wall** (`Y = 144.0"`), facing straight South (`270°`).
  2. Slide the robot East until its **robot-left (East) bumper** is **flush on the Tile 35 | Tile 36 seam (`X = 120.00"`)**.
- **Clearances**: Leaves Tile 36 (`X ∈ [120", 144"]`, Blue Corner Garden) completely unobstructed for C2 Garden intake.
- **C1 Opening Maneuver**: Pulls straight forward to `(111.25", 129.80", 270.0°)` (`FAST`), then drives and rotates concurrently into C1 Shoot Pose `(111.25", 120.00", 235.5°)` (`SHOOT_STOP`) while flywheels pre-spin.
- **Match-Start Vision**: Blue's upright Hive cell faces the Far Side at match start (AprilTags `42–45`), enabling an immediate C1 preload shot with no cross-field reroute.

---

## 6. Note on Legacy (`@Disabled`) OpModes

All standalone autonomous OpModes (`AprilTagRedAutoOpMode`, `AprilTagBlueAutoOpMode`, `AprilTagAltRedAutoOpMode`, `AprilTagAltBlueAutoOpMode`, `AprilTagRedOppositeAutoOpMode`, `AprilTagBlueOppositeAutoOpMode`, `BlueSimpleAutoOpMode`, and `RedIntakeOppositeShootAutoOpMode`) are marked `@Disabled` and superseded by `UniversalAutoOpMode` / `UniversalRedAutoOpMode` / `UniversalBlueAutoOpMode`. Their older hardcoded poses in `PedroPaths.kt` (and older numbers in `TeamCode/README.md` or `doc/generate_manual_visuals.py`) are not used in competition.
