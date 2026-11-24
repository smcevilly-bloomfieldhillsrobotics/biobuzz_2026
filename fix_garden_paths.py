import re

# Fix PedroPaths.kt
with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'r', encoding='utf-8') as f:
    pedro_content = f.read()

new_garden_paths = """
    /**
     * Re-routed Garden trajectory logic to explicitly avoid the side flowers and walls.
     */
    fun shootToOriginCornerPaths(fromPose: Pose): List<Path> {
        val pathList = mutableListOf<Path>()

        // Determine if we are blue based on fromPose's x coordinate
        // Red standard shoot X = 63, Blue standard shoot X = 89
        val isBlue = fromPose.x() > 72.0

        if (!isBlue) {
            // RED: from (63, 9, 90) to (10.5, 10.5, 270)
            // 1. Move North to Y=24 for turning clearance
            val p1 = poseFactory.of(fromPose.x(), 24.0, 90.0)
            pathList.add(Paths.line(fromPose, p1).constant(Math.toRadians(90.0)))

            // 2. Strafe West to X=24 while turning to 270
            val p2 = poseFactory.of(24.0, 24.0, 270.0)
            pathList.add(Paths.line(p1, p2).linear(Math.toRadians(90.0), Math.toRadians(270.0)))

            // 3. Move into the Garden (10.5, 10.5) corner
            pathList.add(Paths.line(p2, originCornerPose).constant(Math.toRadians(270.0)))
        } else {
            // BLUE: from (89, 135, 270) to (133.5, 133.5, 90)
            // 1. Move South to Y=120 for turning clearance
            val p1 = poseFactory.of(fromPose.x(), 120.0, 270.0)
            pathList.add(Paths.line(fromPose, p1).constant(Math.toRadians(270.0)))

            // 2. Strafe East to X=120 while turning to 90
            val p2 = poseFactory.of(120.0, 120.0, 90.0)
            pathList.add(Paths.line(p1, p2).linear(Math.toRadians(270.0), Math.toRadians(90.0)))

            // 3. Move into the Garden (133.5, 133.5) corner
            val blueCorner = poseFactory.of(133.5, 133.5, 90.0)
            pathList.add(Paths.line(p2, blueCorner).constant(Math.toRadians(90.0)))
        }

        return pathList
    }

    fun originCornerToShootPaths(targetShootPose: Pose): List<Path> {
        val pathList = mutableListOf<Path>()
        val isBlue = targetShootPose.x() > 72.0

        if (!isBlue) {
            // RED: from (10.5, 10.5, 270) to (55, 128, 270)
            // 1. Back out to (24, 24)
            val p1 = poseFactory.of(24.0, 24.0, 270.0)
            pathList.add(Paths.line(originCornerPose, p1).constant(Math.toRadians(270.0)))

            // 2. Drive North to target Y
            val p2 = poseFactory.of(24.0, targetShootPose.y(), 270.0)
            pathList.add(Paths.line(p1, p2).constant(Math.toRadians(270.0)))

            // 3. Strafe East to target X
            pathList.add(Paths.line(p2, targetShootPose).constant(Math.toRadians(270.0)))
        } else {
            // BLUE: from (133.5, 133.5, 90) to (89, 16, 90)
            val blueCorner = poseFactory.of(133.5, 133.5, 90.0)
            // 1. Back out to (120, 120)
            val p1 = poseFactory.of(120.0, 120.0, 90.0)
            pathList.add(Paths.line(blueCorner, p1).constant(Math.toRadians(90.0)))

            // 2. Drive South to target Y
            val p2 = poseFactory.of(120.0, targetShootPose.y(), 90.0)
            pathList.add(Paths.line(p1, p2).constant(Math.toRadians(90.0)))

            // 3. Strafe West to target X
            pathList.add(Paths.line(p2, targetShootPose).constant(Math.toRadians(90.0)))
        }

        return pathList
    }
"""

pedro_content = re.sub(
    r'    fun shootToOriginCornerPaths.*?fun aprilTagIntermediatePaths',
    new_garden_paths.strip() + "\n\n    // Red Trajectories (100% Linear & Orthogonal)\n    fun aprilTagIntermediatePaths",
    pedro_content,
    flags=re.DOTALL
)

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'w', encoding='utf-8') as f:
    f.write(pedro_content)

# Fix visualize_auto.py
with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    viz_content = f.read()

new_viz_garden = """
    if garden_pickup:
        if color == "red":
            # Red: (63, 9, 90) -> (10.5, 10.5, 270)
            kf.extend(lerp(shoot1, (shoot1[0], 24.0, 90.0), 10, "DRIVE_UP"))
            kf.extend(lerp((shoot1[0], 24.0, 90.0), (24.0, 24.0, 270.0), 15, "STRAFE_TURN_WEST"))
            kf.extend(lerp((24.0, 24.0, 270.0), corner, 15, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            # Return to Opposite Shoot
            kf.extend(lerp(corner, (24.0, 24.0, 270.0), 12, "PULL_OUT"))
            kf.extend(lerp((24.0, 24.0, 270.0), (24.0, shoot2[1], 270.0), 22, "DRIVE_NORTH"))
            kf.extend(lerp((24.0, shoot2[1], 270.0), shoot2, 15, "STRAFE_EAST"))
        else:
            # Blue: (89, 135, 270) -> (133.5, 133.5, 90)
            kf.extend(lerp(shoot1, (shoot1[0], 120.0, 270.0), 10, "DRIVE_DOWN"))
            kf.extend(lerp((shoot1[0], 120.0, 270.0), (120.0, 120.0, 90.0), 15, "STRAFE_TURN_EAST"))
            kf.extend(lerp((120.0, 120.0, 90.0), corner, 15, "GLIDE_CORNER"))
            for i in range(16):
                kf.append((corner[0], corner[1], corner[2], f"INTAKE_{i}"))
            # Return to Opposite Shoot
            kf.extend(lerp(corner, (120.0, 120.0, 90.0), 12, "PULL_OUT"))
            kf.extend(lerp((120.0, 120.0, 90.0), (120.0, shoot2[1], 90.0), 22, "DRIVE_SOUTH"))
            kf.extend(lerp((120.0, shoot2[1], 90.0), shoot2, 15, "STRAFE_WEST"))

        for i in range(25):
"""

viz_content = re.sub(
    r'    if garden_pickup:.*?for i in range\(25\):',
    new_viz_garden.strip("\n"),
    viz_content,
    flags=re.DOTALL
)

with open('visualize_auto.py', 'w', encoding='utf-8') as f:
    f.write(viz_content)

