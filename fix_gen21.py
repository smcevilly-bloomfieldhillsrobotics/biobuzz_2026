import re
import sys

with open('visualize_auto.py', 'r', encoding='utf-8') as f:
    content = f.read()

# Add the correct garden paths back into PedroPaths
import textwrap

new_garden_paths = """
    /**
     * Re-routed Garden trajectory logic to explicitly avoid the side flowers and walls.
     */
    fun shootToOriginCornerPaths(fromPose: Pose): List<Path> {
        val pathList = mutableListOf<Path>()
        val headingRad = Math.toRadians(270.0)

        // 1. Move up 1 tile (pull away from the Hive to give turning clearance)
        val p1 = poseFactory.of(fromPose.x(), fromPose.y() + 24.0, 90.0)
        pathList.add(Paths.line(fromPose, p1).constant(Math.toRadians(90.0)))

        // 2. Turn to face the garden (270°)
        val p2 = poseFactory.of(fromPose.x(), fromPose.y() + 24.0, 270.0)
        pathList.add(Paths.line(p1, p2).linear(Math.toRadians(90.0), headingRad))

        // 3. Move up to 12 inches away from the horizontal X wall
        val p3 = poseFactory.of(fromPose.x(), 12.0, 270.0)
        pathList.add(Paths.line(p2, p3).constant(headingRad))

        // 4. Move towards the Y wall (X=12.0 for 12" clearance)
        val p4 = poseFactory.of(12.0, 12.0, 270.0)
        pathList.add(Paths.line(p3, p4).constant(headingRad))

        // 5. Move into the Garden (0,0) corner
        pathList.add(Paths.line(p4, originCornerPose).constant(headingRad))

        return pathList
    }

    fun originCornerToShootPaths(targetShootPose: Pose): List<Path> {
        val pathList = mutableListOf<Path>()
        val headingRad = Math.toRadians(270.0)

        // 1. Back out to 12" clearance
        val p1 = poseFactory.of(12.0, 12.0, 270.0)
        pathList.add(Paths.line(originCornerPose, p1).constant(headingRad))

        // 2. Move to original X line
        val p2 = poseFactory.of(targetShootPose.x(), 12.0, 270.0)
        pathList.add(Paths.line(p1, p2).constant(headingRad))

        // 3. Move back up to shooting position
        pathList.add(Paths.line(p2, targetShootPose).constant(headingRad))

        return pathList
    }
"""

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'r', encoding='utf-8') as f:
    pedro_content = f.read()

# Replace the two old methods
pedro_content = re.sub(
    r'    fun shootToOriginCornerPaths.*?fun aprilTagIntermediatePaths',
    new_garden_paths.strip() + "\n\n    // Red Trajectories (100% Linear & Orthogonal)\n    fun aprilTagIntermediatePaths",
    pedro_content,
    flags=re.DOTALL
)

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'w', encoding='utf-8') as f:
    f.write(pedro_content)
