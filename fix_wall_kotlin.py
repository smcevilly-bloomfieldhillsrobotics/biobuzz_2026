import re

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'r', encoding='utf-8') as f:
    content = f.read()

# Update the actual physical Kotlin paths to match the 10 inch requirement
content = re.sub(
    r'val altIntermediateTarget: Pose = poseFactory.of\(39.0, 12.0, 65.0\)',
    'val altIntermediateTarget: Pose = poseFactory.of(39.0, 19.0, 65.0)',
    content
)
content = re.sub(
    r'val blueAltIntermediateTarget: Pose = poseFactory.of\(105.0, 132.0, 245.0\)',
    'val blueAltIntermediateTarget: Pose = poseFactory.of(105.0, 125.0, 245.0)',
    content
)

# Insert the explicit pull out method into PedroPaths.kt for the physical robot
pull_out_methods = """
    // Explicit 10" pull off wall before rotation (45 degree start)
    fun redAltInitialAlignPaths(): List<Path> {
        val p1 = poseFactory.of(altStartPose.x(), 19.0, Math.toRadians(90.0))
        return listOf(
            Paths.line(altStartPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, altIntermediateTarget).linear(Math.toRadians(90.0), Math.toRadians(65.0))
        )
    }

    fun blueAltInitialAlignPaths(): List<Path> {
        val p1 = poseFactory.of(blueAltStartPose.x(), 125.0, Math.toRadians(270.0))
        return listOf(
            Paths.line(blueAltStartPose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, blueAltIntermediateTarget).linear(Math.toRadians(270.0), Math.toRadians(245.0))
        )
    }
"""

content = re.sub(
    r'    fun redAltInitialAlignPaths\(\): Path \{.*?    \}',
    '',
    content,
    flags=re.DOTALL
)

content = re.sub(
    r'    fun blueAltInitialAlignPaths\(\): Path \{.*?    \}',
    '',
    content,
    flags=re.DOTALL
)

# Append at the bottom inside class
content = content.replace("}", pull_out_methods + "\n}")

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'w', encoding='utf-8') as f:
    f.write(content)