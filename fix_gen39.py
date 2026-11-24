import re

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'r', encoding='utf-8') as f:
    content = f.read()

# I also need to update the actual Kotlin auto so that it does this two-step Y path.
red_replacement = """    fun originCornerToShootPaths(targetShootPose: Pose): List<Path> {
        val pathList = mutableListOf<Path>()
        val isBlue = targetShootPose.x() > 72.0

        if (!isBlue) {
            // RED: from (10.5, 10.5, 270) to (55, 128, 270)
            // 1. Back out to (36, 36)
            val p1 = poseFactory.of(36.0, 36.0, 270.0)
            pathList.add(Paths.line(originCornerPose, p1).constant(Math.toRadians(270.0)))

            // 2. Drive North past the Park Tile edge (Y=96)
            val p2 = poseFactory.of(36.0, 96.0, 270.0)
            pathList.add(Paths.line(p1, p2).constant(Math.toRadians(270.0)))

            // 3. Continue North to actual shoot Y
            val p3 = poseFactory.of(36.0, targetShootPose.y(), 270.0)
            pathList.add(Paths.line(p2, p3).constant(Math.toRadians(270.0)))

            // 4. Strafe East to target X
            pathList.add(Paths.line(p3, targetShootPose).constant(Math.toRadians(270.0)))
        } else {
            // BLUE: from (133.5, 133.5, 90) to (89, 16, 90)
            val blueCorner = poseFactory.of(133.5, 133.5, 90.0)
            // 1. Back out to (108, 108)
            val p1 = poseFactory.of(108.0, 108.0, 90.0)
            pathList.add(Paths.line(blueCorner, p1).constant(Math.toRadians(90.0)))

            // 2. Drive South past the Park Tile edge (Y=48)
            val p2 = poseFactory.of(108.0, 48.0, 90.0)
            pathList.add(Paths.line(p1, p2).constant(Math.toRadians(90.0)))

            // 3. Continue South to actual shoot Y
            val p3 = poseFactory.of(108.0, targetShootPose.y(), 90.0)
            pathList.add(Paths.line(p2, p3).constant(Math.toRadians(90.0)))

            // 4. Strafe West to target X
            pathList.add(Paths.line(p3, targetShootPose).constant(Math.toRadians(90.0)))
        }

        return pathList
    }"""

content = re.sub(
    r'    fun originCornerToShootPaths\(targetShootPose: Pose\): List<Path> \{.*?        return pathList\n    \}',
    red_replacement,
    content,
    flags=re.DOTALL
)

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'w', encoding='utf-8') as f:
    f.write(content)
