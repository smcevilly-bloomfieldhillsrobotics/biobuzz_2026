import re

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/UniversalAutoOpMode.kt', 'r', encoding='utf-8') as f:
    content = f.read()

# Update UniversalAutoOpMode to expect a List<Path> instead of a single Path for the alignment
content = re.sub(
    r'routine.add\(followPath\(follower, if \(isBlue\) paths.blueAltInitialAlignPaths\(\) else paths.redAltInitialAlignPaths\(\)\)\)',
    'routine.addAll((if (isBlue) paths.blueAltInitialAlignPaths() else paths.redAltInitialAlignPaths()).map { followPath(follower, it) })',
    content
)

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/UniversalAutoOpMode.kt', 'w', encoding='utf-8') as f:
    f.write(content)