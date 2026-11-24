import re

# 1. Update Kotlin Paths
kotlin_file = 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt'
with open(kotlin_file, 'r', encoding='utf-8') as f:
    kt_content = f.read()

kt_content = kt_content.replace(
    "val blueAprilTagStartPose: Pose = poseFactory.of(89.0, 135.0, 270.0)",
    "val blueAprilTagStartPose: Pose = poseFactory.of(81.0, 135.0, 270.0)"
)
kt_content = kt_content.replace(
    "val blueAprilTagIntermediatePose: Pose = poseFactory.of(89.0, 120.0, 270.0)",
    "val blueAprilTagIntermediatePose: Pose = poseFactory.of(81.0, 120.0, 270.0)"
)
kt_content = kt_content.replace(
    "val blueTopStdStartPose: Pose = poseFactory.of(89.0, 135.0, 270.0)",
    "val blueTopStdStartPose: Pose = poseFactory.of(81.0, 135.0, 270.0)"
)
# Update the comment in shootToOriginCornerPaths
kt_content = kt_content.replace(
    "// Red standard shoot X = 63, Blue standard shoot X = 89",
    "// Red standard shoot X = 63, Blue standard shoot X = 81"
)

with open(kotlin_file, 'w', encoding='utf-8') as f:
    f.write(kt_content)

# 2. Update Generator Script
gen_file = 'generator_script.py'
with open(gen_file, 'r', encoding='utf-8') as f:
    gen_content = f.read()

gen_content = gen_content.replace(
    "start = (89.0, 135.0, 270.0)",
    "start = (81.0, 135.0, 270.0)"
)
gen_content = gen_content.replace(
    "BLUE_STD, BLUE_45, BLUE_OPP = (89.0, 135.0, 270.0)",
    "BLUE_STD, BLUE_45, BLUE_OPP = (81.0, 135.0, 270.0)"
)
gen_content = gen_content.replace(
    "BLUE_SHOOT_STD, BLUE_SHOOT_OPP = (89.0, 135.0, 270.0)",
    "BLUE_SHOOT_STD, BLUE_SHOOT_OPP = (81.0, 135.0, 270.0)"
)

with open(gen_file, 'w', encoding='utf-8') as f:
    f.write(gen_content)
