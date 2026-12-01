package org.firstinspires.ftc.teamcode

import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path

/**
 * Defines clean, active 90° orthogonal (axis-aligned) paths for FTC BioBuzz Autonomous routines.
 */
class PedroPaths {

    private val poseFactory = PoseFactory.degrees()

    val startPose: Pose = poseFactory.of(56.0, 14.0, 90.0)
    val shootingPositionPose: Pose = poseFactory.of(56.0, 36.0, 90.0)
    val shootingPositionPath: Path get() = Paths.line(startPose, shootingPositionPose).constant(Math.toRadians(90.0))
    val reloadingStartPath: Path get() = Paths.line(shootingPositionPose, poseFactory.of(34.8, 11.0, 90.0)).constant(Math.toRadians(90.0))
    val loadGardenPath: Path get() = Paths.line(poseFactory.of(34.8, 11.0, 90.0), poseFactory.of(11.0, 14.2, 90.0)).constant(Math.toRadians(90.0))
    val oppositeShootingPositionPath: Path get() = Paths.line(poseFactory.of(11.0, 14.2, 90.0), poseFactory.of(52.8, 126.9, 270.0)).linear(Math.toRadians(90.0), Math.toRadians(270.0))

    // =========================================================================
    // Red Alliance Active Starting Poses & Dest Poses
    // =========================================================================
    val altStartPose: Pose = poseFactory.of(32.75, 8.5, 90.0)
    val altIntermediateTarget: Pose = poseFactory.of(32.75, 24.0, 65.0)

    val aprilTagStartPose: Pose = poseFactory.of(63.0, 14.0, 90.0)
    val aprilTagIntermediatePose: Pose = poseFactory.of(36.0, 130.0, 270.0)
    val aprilTagFinalPose: Pose = poseFactory.of(63.0, 130.0, 270.0)

    // Red Park in Tile 25 (X=18.0"):
    // Bottom Half: Y=102.0" | Top Half: Y=114.0"
    val redParkBottomHalfPose: Pose = poseFactory.of(18.0, 102.0, 90.0)
    val redParkTopHalfPose: Pose = poseFactory.of(18.0, 114.0, 90.0)
    val parkEndPose: Pose get() = redParkBottomHalfPose
    val redOppositeParkEndPose: Pose get() = redParkTopHalfPose

    // Blue Park in Tile 12 (X=126.0"):
    // Bottom Half: Y=30.0" | Top Half: Y=42.0"
    val blueParkBottomHalfPose: Pose = poseFactory.of(126.0, 30.0, 270.0)
    val blueParkTopHalfPose: Pose = poseFactory.of(126.0, 42.0, 270.0)
    val blueParkEndPose: Pose get() = blueParkTopHalfPose
    val blueOppositeParkEndPose: Pose get() = blueParkBottomHalfPose

    val redTopAltStartPose: Pose = poseFactory.of(32.75, 135.5, 225.0)
    val redTopStdStartPose: Pose = poseFactory.of(63.0, 130.0, 270.0)
    val redOppositeShootPose: Pose = poseFactory.of(63.0, 130.0, 270.0)

    // Destination at (0, 0) corner: robot 18x18, center at X=10.5, Y=10.5 gives 1.5" wall buffer
    val originCornerPose: Pose = poseFactory.of(10.5, 10.5, 270.0)

    fun redOppositeBypassPaths(): List<Path> {
        val p1 = poseFactory.of(63.0, 128.0, 270.0)
        return listOf(
            Paths.line(redTopStdStartPose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, redOppositeShootPose).constant(Math.toRadians(270.0))
        )
    }

    fun redAltInitialAlignPaths(): List<Path> {
        val p1 = poseFactory.of(altStartPose.x(), 24.0, Math.toRadians(90.0))
        return listOf(
            Paths.line(altStartPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, altIntermediateTarget).linear(Math.toRadians(90.0), Math.toRadians(65.0))
        )
    }

    fun blueAltInitialAlignPaths(): List<Path> {
        val p1 = poseFactory.of(blueAltStartPose.x(), 120.0, Math.toRadians(270.0))
        return listOf(
            Paths.line(blueAltStartPose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, blueAltIntermediateTarget).linear(Math.toRadians(270.0), Math.toRadians(245.0))
        )
    }

    /**
     * Re-routed Garden trajectory logic:
     * Stays completely clear of outer columns (Tile 25 / Tile 12 column) except at destination.
     */
    fun shootToOriginCornerPaths(fromPose: Pose): List<Path> {
        val pathList = mutableListOf<Path>()
        val isBlue = fromPose.x() > 72.0

        if (!isBlue) {
            // RED: transit through safe corridor (X=36.0, Y=36.0), then enters corner
            val p1 = poseFactory.of(fromPose.x(), 36.0, 90.0)
            val p2 = poseFactory.of(36.0, 36.0, 270.0)
            pathList.add(Paths.line(fromPose, p1).linear(fromPose.heading(), Math.toRadians(90.0)))
            pathList.add(Paths.line(p1, p2).linear(Math.toRadians(90.0), Math.toRadians(270.0)))
            pathList.add(Paths.line(p2, originCornerPose).constant(Math.toRadians(270.0)))
        } else {
            // BLUE: transit through safe corridor (X=108.0, Y=108.0), then enters corner
            val p1 = poseFactory.of(fromPose.x(), 108.0, 270.0)
            val p2 = poseFactory.of(108.0, 108.0, 90.0)
            val blueCorner = poseFactory.of(133.5, 133.5, 90.0)
            pathList.add(Paths.line(fromPose, p1).linear(fromPose.heading(), Math.toRadians(270.0)))
            pathList.add(Paths.line(p1, p2).linear(Math.toRadians(270.0), Math.toRadians(90.0)))
            pathList.add(Paths.line(p2, blueCorner).constant(Math.toRadians(90.0)))
        }

        return pathList
    }

    // =========================================================================
    // Flower 1..4 Geometry & Paths (1=Top, 2=Right, 3=Bottom, 4=Left)
    // Robot 18x18 (half=9"): Facing forward directly at the flower.
    // 12" approach pose: robot center sits 12" back from flower contact.
    // Scoop pose: robot moves right up to flower.
    // =========================================================================

    // Flower 1 (Top Wall): center at (46.8, 140.5). Wall at Y=144. Heading = 90° (Facing North)
    val flower1ApproachPose: Pose = poseFactory.of(46.8, 119.5, 90.0) // 12" back
    val flower1ScoopPose: Pose = poseFactory.of(46.8, 134.0, 90.0)

    // Flower 2 (Right Wall): center at (140.5, 94.8). Wall at X=144. Heading = 0° (Facing East)
    val flower2ApproachPose: Pose = poseFactory.of(119.5, 94.8, 0.0) // 12" back
    val flower2ScoopPose: Pose = poseFactory.of(134.0, 94.8, 0.0)

    // Flower 3 (Bottom Wall): center at (94.5, 3.5). Wall at Y=0. Heading = 270° (Facing South)
    val flower3ApproachPose: Pose = poseFactory.of(94.5, 24.5, 270.0) // 12" back
    val flower3ScoopPose: Pose = poseFactory.of(94.5, 10.0, 270.0)

    // Flower 4 (Left Wall): center at (3.5, 47.0). Wall at X=0. Heading = 180° (Facing West)
    val flower4ApproachPose: Pose = poseFactory.of(24.5, 47.0, 180.0) // 12" back
    val flower4ScoopPose: Pose = poseFactory.of(10.0, 47.0, 180.0)

    fun getFlowerApproachPose(flowerNum: Int): Pose {
        return when (flowerNum) {
            1 -> flower1ApproachPose
            2 -> flower2ApproachPose
            3 -> flower3ApproachPose
            4 -> flower4ApproachPose
            else -> flower1ApproachPose
        }
    }

    fun getFlowerScoopPose(flowerNum: Int): Pose {
        return when (flowerNum) {
            1 -> flower1ScoopPose
            2 -> flower2ScoopPose
            3 -> flower3ScoopPose
            4 -> flower4ScoopPose
            else -> flower1ScoopPose
        }
    }

    /**
     * Transit from shooting position to Flower Approach (12" away, facing forward toward flower)
     */
    fun shootToFlowerApproachPaths(fromPose: Pose, flowerNum: Int): List<Path> {
        val approach = getFlowerApproachPose(flowerNum)
        val pathList = mutableListOf<Path>()
        // Transit through safe corridor
        val corridorX = if (fromPose.x() < 72.0) 36.0 else 108.0
        val p1 = poseFactory.of(corridorX, fromPose.y(), Math.toDegrees(fromPose.heading()))
        val p2 = poseFactory.of(corridorX, approach.y(), Math.toDegrees(approach.heading()))
        pathList.add(Paths.line(fromPose, p1).constant(fromPose.heading()))
        pathList.add(Paths.line(p1, p2).linear(fromPose.heading(), approach.heading()))
        pathList.add(Paths.line(p2, approach).constant(approach.heading()))
        return pathList
    }

    /**
     * Drive from 12" back directly into the flower with scooper down
     */
    fun flowerApproachToScoopPath(flowerNum: Int): Path {
        val approach = getFlowerApproachPose(flowerNum)
        val scoop = getFlowerScoopPose(flowerNum)
        return Paths.line(approach, scoop).constant(approach.heading())
    }

    /**
     * Reverse 12" back away from the flower after scooping
     */
    fun flowerScoopToReversePath(flowerNum: Int): Path {
        val scoop = getFlowerScoopPose(flowerNum)
        val approach = getFlowerApproachPose(flowerNum)
        return Paths.line(scoop, approach).constant(scoop.heading())
    }

    /**
     * Transit from Flower Approach back to the opposite shooting position
     */
    fun flowerApproachToOppositeShootPaths(flowerNum: Int, oppositeShootPose: Pose): List<Path> {
        val approach = getFlowerApproachPose(flowerNum)
        val pathList = mutableListOf<Path>()
        val corridorX = if (oppositeShootPose.x() < 72.0) 36.0 else 108.0
        val p1 = poseFactory.of(corridorX, approach.y(), Math.toDegrees(approach.heading()))
        val p2 = poseFactory.of(corridorX, oppositeShootPose.y(), Math.toDegrees(oppositeShootPose.heading()))
        pathList.add(Paths.line(approach, p1).constant(approach.heading()))
        pathList.add(Paths.line(p1, p2).linear(approach.heading(), oppositeShootPose.heading()))
        pathList.add(Paths.line(p2, oppositeShootPose).constant(oppositeShootPose.heading()))
        return pathList
    }

    fun originCornerToShootPaths(targetShootPose: Pose): List<Path> {
        val pathList = mutableListOf<Path>()
        val isBlue = targetShootPose.x() > 72.0

        if (!isBlue) {
            // RED: pull out to safe corridor (X=36.0), drive to target Y, then strafe East
            val p1 = poseFactory.of(36.0, 36.0, 270.0)
            val p2 = poseFactory.of(36.0, targetShootPose.y(), 270.0)
            pathList.add(Paths.line(originCornerPose, p1).constant(Math.toRadians(270.0)))
            pathList.add(Paths.line(p1, p2).constant(Math.toRadians(270.0)))
            pathList.add(Paths.line(p2, targetShootPose).linear(Math.toRadians(270.0), targetShootPose.heading()))
        } else {
            // BLUE: pull out to safe corridor (X=108.0), drive to target Y, then strafe West
            val blueCorner = poseFactory.of(133.5, 133.5, 90.0)
            val p1 = poseFactory.of(108.0, 108.0, 90.0)
            val p2 = poseFactory.of(108.0, targetShootPose.y(), 90.0)
            pathList.add(Paths.line(blueCorner, p1).constant(Math.toRadians(90.0)))
            pathList.add(Paths.line(p1, p2).constant(Math.toRadians(90.0)))
            pathList.add(Paths.line(p2, targetShootPose).linear(Math.toRadians(90.0), targetShootPose.heading()))
        }

        return pathList
    }

    fun aprilTagIntermediatePaths(): List<Path> {
        val p1 = poseFactory.of(36.0, aprilTagStartPose.y(), 90.0)
        return listOf(
            Paths.line(aprilTagStartPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, aprilTagIntermediatePose).constant(Math.toRadians(90.0))
        )
    }

    fun aprilTagFinalPaths(): List<Path> {
        val p1 = poseFactory.of(36.0, aprilTagFinalPose.y(), 90.0)
        return listOf(
            Paths.line(aprilTagIntermediatePose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, aprilTagFinalPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))
        )
    }

    fun redTopToBottomPaths(): List<Path> {
        val p1 = poseFactory.of(63.0, aprilTagStartPose.y(), 270.0)
        return listOf(
            Paths.line(aprilTagFinalPose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, aprilTagStartPose).linear(Math.toRadians(270.0), Math.toRadians(90.0))
        )
    }

    fun aprilTagStartPaths(): List<Path> {
        val p1 = poseFactory.of(36.0, aprilTagStartPose.y(), 90.0)
        return listOf(
            Paths.line(aprilTagIntermediatePose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, aprilTagStartPose).constant(Math.toRadians(90.0))
        )
    }

    val altIntermediatePose: Pose = poseFactory.of(36.0, 120.0, 90.0)
    val altIntermediatePath: Path get() = Paths.line(altStartPose, altIntermediatePose).constant(Math.toRadians(90.0))
    val altFinalPath: Path get() = Paths.line(altIntermediatePose, aprilTagFinalPose).constant(Math.toRadians(270.0))

    fun redAltToOppositePaths(): List<Path> {
        val p1 = poseFactory.of(36.0, altIntermediateTarget.y(), 90.0)
        val p2 = poseFactory.of(24.0, aprilTagFinalPose.y(), 90.0)
        return listOf(
            Paths.line(altIntermediateTarget, p1).linear(Math.toRadians(65.0), Math.toRadians(90.0)),
            Paths.line(p1, p2).constant(Math.toRadians(90.0)),
            Paths.line(p2, aprilTagFinalPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))
        )
    }

    // =========================================================================
    // Blue Alliance Active Starting Poses & Dest Poses
    // =========================================================================
    val blueAltStartPose: Pose = poseFactory.of(111.25, 135.5, 270.0)
    val blueAltIntermediateTarget: Pose = poseFactory.of(111.25, 125.0, 245.0)

    val blueAprilTagStartPose: Pose = poseFactory.of(81.0, 130.0, 270.0)
    val blueAprilTagIntermediatePose: Pose = poseFactory.of(108.0, 14.0, 90.0)
    val blueAprilTagFinalPose: Pose = poseFactory.of(81.0, 14.0, 90.0)
    val blueOppositeShootPose: Pose = poseFactory.of(81.0, 14.0, 90.0)

    fun blueOppositeBypassPaths(): List<Path> {
        val p1 = poseFactory.of(81.0, 16.0, 90.0)
        return listOf(
            Paths.line(blueAprilTagFinalPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueOppositeShootPose).constant(Math.toRadians(90.0))
        )
    }

    val blueSimpleStartPose: Pose = poseFactory.of(120.0, 14.0, 90.0)

    fun blueSimpleParkPaths(): List<Path> {
        val p1 = poseFactory.of(108.0, blueOppositeParkEndPose.y(), 90.0)
        return listOf(
            Paths.line(blueSimpleStartPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueOppositeParkEndPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))
        )
    }

    val blueTopStdStartPose: Pose = poseFactory.of(81.0, 14.0, 90.0)
    val blueTopAltStartPose: Pose = poseFactory.of(111.25, 8.5, 270.0)

    fun blueAprilTagIntermediatePaths(): List<Path> {
        val p1 = poseFactory.of(108.0, blueAprilTagStartPose.y(), 270.0)
        return listOf(
            Paths.line(blueAprilTagStartPose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, blueAprilTagIntermediatePose).constant(Math.toRadians(270.0))
        )
    }

    fun blueAprilTagFinalPaths(): List<Path> {
        val p1 = poseFactory.of(108.0, blueAprilTagFinalPose.y(), 270.0)
        return listOf(
            Paths.line(blueAprilTagIntermediatePose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, blueAprilTagFinalPose).linear(Math.toRadians(270.0), Math.toRadians(90.0))
        )
    }

    fun blueTopToBottomPaths(): List<Path> {
        val p1 = poseFactory.of(81.0, blueAprilTagStartPose.y(), 90.0)
        return listOf(
            Paths.line(blueAprilTagFinalPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueAprilTagStartPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))
        )
    }

    fun blueAprilTagStartPaths(): List<Path> {
        val p1 = poseFactory.of(blueAprilTagIntermediatePose.x(), blueAprilTagStartPose.y(), 90.0)
        return listOf(
            Paths.line(blueAprilTagIntermediatePose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueAprilTagStartPose).constant(Math.toRadians(270.0))
        )
    }

    val blueAltIntermediatePose: Pose = poseFactory.of(108.0, 24.0, 270.0)
    val blueAltIntermediatePath: Path get() = Paths.line(blueAltStartPose, blueAltIntermediatePose).constant(Math.toRadians(270.0))
    val blueAltFinalPath: Path get() = Paths.line(blueAltIntermediatePose, blueAprilTagFinalPose).constant(Math.toRadians(90.0))

    fun blueAltToOppositePaths(): List<Path> {
        val p1 = poseFactory.of(108.0, blueAltIntermediateTarget.y(), 270.0)
        val p2 = poseFactory.of(108.0, 19.0, 270.0)
        val p3 = poseFactory.of(89.0, 19.0, 90.0)
        return listOf(
            Paths.line(blueAltIntermediateTarget, p1).linear(Math.toRadians(245.0), Math.toRadians(270.0)),
            Paths.line(p1, p2).constant(Math.toRadians(270.0)),
            Paths.line(p2, p3).linear(Math.toRadians(270.0), Math.toRadians(90.0))
        )
    }

    // =========================================================================
    // Park Auto Specific Linear Segments (Used by ParkAutoOpMode)
    // =========================================================================
    val parkStartPose: Pose = poseFactory.of(63.0, 14.0, 90.0)
    val parkPose1: Pose = poseFactory.of(36.0, 14.0, 90.0)
    val parkPose2: Pose = poseFactory.of(36.0, 102.0, 90.0)

    val parkPathSegment1: Path get() = Paths.line(parkStartPose, parkPose1).constant(Math.toRadians(90.0))
    val parkPathSegment2: Path get() = Paths.line(parkPose1, parkPose2).constant(Math.toRadians(90.0))
    val parkPathSegment3: Path get() = Paths.line(parkPose2, parkEndPose).constant(Math.toRadians(90.0))

    /**
     * Pure Orthogonal Parking paths that avoid outer column tiles at all times,
     * aligning at the safe corridor, driving vertically to the selected half of the park tile,
     * and sliding in horizontally.
     *
     * @param useTopHalf If true, parks in the top half of the tile; otherwise bottom half.
     */
    fun createOrthogonalParkPath(
        fromPose: Pose,
        isBlueAlliance: Boolean = false,
        isOppositeAuto: Boolean = false,
        useTopHalf: Boolean = false
    ): List<Path> {
        val pathList = mutableListOf<Path>()
        val startHeadingRad = fromPose.heading()
        val parkPose = if (isBlueAlliance) {
            if (useTopHalf) blueParkTopHalfPose else blueParkBottomHalfPose
        } else {
            if (useTopHalf) redParkTopHalfPose else redParkBottomHalfPose
        }
        val targetHeadingRad = parkPose.heading()

        val corridorX = if (isBlueAlliance) 108.0 else 36.0
        val targetParkY = parkPose.y()

        // Step 1: Strafe to safe corridor X while maintaining initial heading
        // Only trigger this if we are significantly off the route line
        val p1 = poseFactory.of(corridorX, fromPose.y(), Math.toDegrees(startHeadingRad))
        if (Math.abs(fromPose.x() - corridorX) > 1.0) {
            pathList.add(Paths.line(fromPose, p1).constant(startHeadingRad))
        }

        // Step 2: Drive vertically along corridor to target park Y, turning to the right-angle target heading
        val startForStep2 = if (pathList.isNotEmpty()) p1 else fromPose
        val currentHeadingAfterStep1 = startForStep2.heading()
        val p2 = poseFactory.of(corridorX, targetParkY, Math.toDegrees(targetHeadingRad))
        if (Math.abs(startForStep2.y() - targetParkY) > 1.0) {
            if (Math.abs(currentHeadingAfterStep1 - targetHeadingRad) > 1e-3) {
                pathList.add(Paths.line(startForStep2, p2).linear(currentHeadingAfterStep1, targetHeadingRad))
            } else {
                pathList.add(Paths.line(startForStep2, p2).constant(targetHeadingRad))
            }
        }

        // Step 3: Slide horizontally into final park tile at the right-angle target heading
        // Only trigger if we actually need to change X
        val startForStep3 = if (Math.abs(startForStep2.y() - targetParkY) > 1.0) p2 else startForStep2
        val currentHeadingAfterStep2 = startForStep3.heading()
        if (Math.abs(startForStep3.x() - parkPose.x()) > 1.0) {
            if (Math.abs(currentHeadingAfterStep2 - targetHeadingRad) > 1e-3) {
                pathList.add(Paths.line(startForStep3, parkPose).linear(currentHeadingAfterStep2, targetHeadingRad))
            } else {
                pathList.add(Paths.line(startForStep3, parkPose).constant(targetHeadingRad))
            }
        }
        return pathList
    }
}
