import re

with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'r', encoding='utf-8') as f:
    kt = f.read()

# Update Red corridor from X=24.0 to X=36.0 (middle of Tile 2/8)
kt = kt.replace("val p1 = poseFactory.of(fromPose.x(), 24.0, 90.0)", "val p1 = poseFactory.of(fromPose.x(), 36.0, 90.0) // Clearance")
kt = kt.replace("val p2 = poseFactory.of(24.0, 24.0, 270.0)", "val p2 = poseFactory.of(36.0, 36.0, 270.0)")
kt = kt.replace("Paths.line(p2, originCornerPose)", "Paths.line(poseFactory.of(36.0, 36.0, 270.0), originCornerPose)")

kt = kt.replace("val p1 = poseFactory.of(24.0, 24.0, 270.0)", "val p1 = poseFactory.of(36.0, 36.0, 270.0)")
kt = kt.replace("val p2 = poseFactory.of(24.0, targetShootPose.y(), 270.0)", "val p2 = poseFactory.of(36.0, targetShootPose.y(), 270.0)")

kt = kt.replace("val p1 = poseFactory.of(24.0, aprilTagStartPose.y(), 90.0)", "val p1 = poseFactory.of(36.0, aprilTagStartPose.y(), 90.0)")
kt = kt.replace("val p1 = poseFactory.of(24.0, aprilTagFinalPose.y(), 90.0)", "val p1 = poseFactory.of(36.0, aprilTagFinalPose.y(), 90.0)")
kt = kt.replace("val aprilTagIntermediatePose: Pose = poseFactory.of(24.0, 120.0, 90.0)", "val aprilTagIntermediatePose: Pose = poseFactory.of(36.0, 120.0, 90.0)")
kt = kt.replace("val altIntermediatePose: Pose = poseFactory.of(24.0, 120.0, 90.0)", "val altIntermediatePose: Pose = poseFactory.of(36.0, 120.0, 90.0)")
kt = kt.replace("val p1 = poseFactory.of(24.0, altIntermediateTarget.y(), 90.0)", "val p1 = poseFactory.of(36.0, altIntermediateTarget.y(), 90.0)")
kt = kt.replace("val p1 = poseFactory.of(24.0, fromPose.y(), Math.toDegrees(headingRad))", "val p1 = poseFactory.of(36.0, fromPose.y(), Math.toDegrees(headingRad))")
kt = kt.replace("val p2 = poseFactory.of(24.0, targetParkY, Math.toDegrees(headingRad))", "val p2 = poseFactory.of(36.0, targetParkY, Math.toDegrees(headingRad))")
kt = kt.replace("fromPose.x() - 24.0", "fromPose.x() - 36.0")

# Update Blue corridor from X=120.0 to X=108.0 (middle of Tile 5/11)
kt = kt.replace("val p2 = poseFactory.of(120.0, 120.0, 90.0)", "val p2 = poseFactory.of(108.0, 108.0, 90.0)")
kt = kt.replace("Paths.line(p2, blueCorner)", "Paths.line(poseFactory.of(108.0, 108.0, 90.0), blueCorner)")

kt = kt.replace("val p1 = poseFactory.of(120.0, 120.0, 90.0)", "val p1 = poseFactory.of(108.0, 108.0, 90.0)")
kt = kt.replace("val p2 = poseFactory.of(120.0, targetShootPose.y(), 90.0)", "val p2 = poseFactory.of(108.0, targetShootPose.y(), 90.0)")

kt = kt.replace("val p1 = poseFactory.of(120.0, blueOppositeParkEndPose.y(), 90.0)", "val p1 = poseFactory.of(108.0, blueOppositeParkEndPose.y(), 90.0)")
kt = kt.replace("val blueAprilTagIntermediatePose: Pose = poseFactory.of(81.0, 120.0, 270.0)", "val blueAprilTagIntermediatePose: Pose = poseFactory.of(81.0, 108.0, 270.0)")
kt = kt.replace("val blueAltIntermediatePose: Pose = poseFactory.of(120.0, 24.0, 270.0)", "val blueAltIntermediatePose: Pose = poseFactory.of(108.0, 24.0, 270.0)")
kt = kt.replace("val p1 = poseFactory.of(120.0, blueAltIntermediateTarget.y(), 270.0)", "val p1 = poseFactory.of(108.0, blueAltIntermediateTarget.y(), 270.0)")
kt = kt.replace("val p2 = poseFactory.of(120.0, 19.0, 270.0)", "val p2 = poseFactory.of(108.0, 19.0, 270.0)")

kt = kt.replace("val p1 = poseFactory.of(120.0, fromPose.y(), Math.toDegrees(headingRad))", "val p1 = poseFactory.of(108.0, fromPose.y(), Math.toDegrees(headingRad))")
kt = kt.replace("val p2 = poseFactory.of(120.0, targetParkY, Math.toDegrees(headingRad))", "val p2 = poseFactory.of(108.0, targetParkY, Math.toDegrees(headingRad))")
kt = kt.replace("fromPose.x() - 120.0", "fromPose.x() - 108.0")


with open('TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PedroPaths.kt', 'w', encoding='utf-8') as f:
    f.write(kt)
