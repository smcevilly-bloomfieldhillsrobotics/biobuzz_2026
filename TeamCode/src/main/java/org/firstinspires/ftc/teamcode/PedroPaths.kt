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

    val startPose: Pose = poseFactory.of(56.0, 8.5, 90.0)
    val shootingPositionPose: Pose = poseFactory.of(56.0, 36.0, 90.0)
    val shootingPositionPath: Path get() = Paths.line(startPose, shootingPositionPose).constant(Math.toRadians(90.0))
    val reloadingStartPath: Path get() = Paths.line(shootingPositionPose, poseFactory.of(34.8, 11.0, 90.0)).constant(Math.toRadians(90.0))
    val loadGardenPath: Path get() = Paths.line(poseFactory.of(34.8, 11.0, 90.0), poseFactory.of(8.5, 14.2, 90.0)).constant(Math.toRadians(90.0))
    val oppositeShootingPositionPath: Path get() = Paths.line(poseFactory.of(8.5, 14.2, 90.0), poseFactory.of(52.8, 126.9, 270.0)).linear(Math.toRadians(90.0), Math.toRadians(270.0))

    // =========================================================================
    // Red Alliance Active Starting Poses & Dest Poses
    // =========================================================================
    val altStartPose: Pose = poseFactory.of(32.75, 8.5, 90.0)
    val altIntermediateTarget: Pose = poseFactory.of(32.75, 24.0, 65.0)

    val aprilTagStartPose: Pose = poseFactory.of(63.0, 135.5, 270.0)
    val aprilTagIntermediatePose: Pose = poseFactory.of(36.0, 130.0, 270.0)
    val aprilTagFinalPose: Pose = poseFactory.of(63.0, 130.0, 270.0)

    // Red Park in Tile 25 (Left Wall, Far Side):
    // Left Half = X: 0->12 (Center 6.0") | Right Half = X: 12->24 (Center 18.0")
    // Bottom Half (of tile) = Y: 96->108 (Center 102.0")
    // Top Half (of tile) = Y: 108->120 (Center 114.0")
    // We park on the LEFT half (6 inches from wall) -> X = 6 + 8.75" (Robot Center) = 14.75"
    val redParkBottomHalfPose: Pose = poseFactory.of(14.75, 102.0, 90.0)
    val redParkTopHalfPose: Pose = poseFactory.of(14.75, 114.0, 90.0)
    val parkEndPose: Pose get() = redParkBottomHalfPose
    val redOppositeParkEndPose: Pose get() = redParkTopHalfPose

    // Blue Park in Tile 12 (Right Wall, Audience Side):
    // Left Half = X: 120->132 (Center 126.0") | Right Half = X: 132->144 (Center 138.0")
    // Bottom Half (of tile) = Y: 24->36 (Center 30.0")
    // Top Half (of tile) = Y: 36->48 (Center 42.0")
    // We park on the RIGHT half (6 inches from wall) -> X = 138 - 8.75" (Robot Center) = 129.25"
    val blueParkBottomHalfPose: Pose = poseFactory.of(129.25, 30.0, 270.0)
    val blueParkTopHalfPose: Pose = poseFactory.of(129.25, 42.0, 270.0)
    val blueParkEndPose: Pose get() = blueParkTopHalfPose
    val blueOppositeParkEndPose: Pose get() = blueParkBottomHalfPose

    val redTopAltStartPose: Pose = poseFactory.of(32.75, 135.5, 270.0)
    val redTopStdStartPose: Pose = poseFactory.of(63.0, 135.5, 270.0)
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
     * Helper to safely add paths only if they have non-zero length.
     * Accumulated heading changes are pushed to the next non-zero segment.
     */
    private fun buildSafePaths(points: List<Pose>, targetHeadingsRad: List<Double>): List<Path> {
        val pathList = mutableListOf<Path>()
        if (points.isEmpty()) return pathList

        var lastP = points[0]
        var currentHeading = lastP.heading()
        
        for (i in 1 until points.size) {
            val p = points[i]
            val targetH = targetHeadingsRad[i]
            val dist = Math.hypot(p.x() - lastP.x(), p.y() - lastP.y())
            
            if (dist > 0.1) {
                if (Math.abs(currentHeading - targetH) < 1e-3) {
                    pathList.add(Paths.line(lastP, p).constant(currentHeading))
                } else {
                    pathList.add(Paths.line(lastP, p).linear(currentHeading, targetH))
                }
                lastP = p
                currentHeading = targetH
            } else {
                // Point is too close, skip the line segment but accumulate the intended heading
                currentHeading = targetH
            }
        }
        return pathList
    }

    /**
     * Re-routed Garden trajectory logic:
     * Navigates to the garden using the requested TraverseRoute (CORRIDOR or CENTER).
     */
    fun shootToOriginCornerPaths(fromPose: Pose, route: TraverseRoute): List<Path> {
        val isBlue = fromPose.x() > 72.0
        val rx = if (route == TraverseRoute.CENTER) 72.0 else (if (isBlue) 117.5 else 26.5)

        val startHeadingDeg = Math.toDegrees(fromPose.heading())
        val snappedDeg = Math.round(startHeadingDeg / 90.0) * 90.0
        val snappedRad = Math.toRadians(snappedDeg)

        val points = mutableListOf<Pose>()
        val headings = mutableListOf<Double>()
        points.add(fromPose)
        headings.add(fromPose.heading())

        if (!isBlue) {
            // RED: transit through safe route, then enters corner
            points.add(poseFactory.of(fromPose.x(), 24.0, snappedDeg))
            headings.add(snappedRad)
            
            // Move to safe corridor X
            points.add(poseFactory.of(rx, 24.0, snappedDeg))
            headings.add(snappedRad)
            
            // Turn to 270 while up at Y=24 to safely avoid spinning corners into the X=0 wall
            points.add(poseFactory.of(rx, 24.0, 270.0))
            headings.add(Math.toRadians(270.0))
            
            // Back straight down the safe corridor to a Y=24 position above the garden
            points.add(poseFactory.of(8.5, 24.0, 270.0))
            headings.add(Math.toRadians(270.0))
            
            // Strafe into the final corner vertically
            val adjustedCornerPose = poseFactory.of(8.5, originCornerPose.y(), 270.0)
            points.add(adjustedCornerPose)
            headings.add(Math.toRadians(270.0))
        } else {
            // BLUE: transit through safe route, then enters corner
            val blueCorner = poseFactory.of(133.5, 133.5, 90.0)
            
            points.add(poseFactory.of(fromPose.x(), 120.0, snappedDeg))
            headings.add(snappedRad)
            
            // Move to safe corridor X
            points.add(poseFactory.of(rx, 120.0, snappedDeg))
            headings.add(snappedRad)
            
            // Turn to 90 while up at Y=120 to safely avoid spinning corners into the X=144 wall
            points.add(poseFactory.of(rx, 120.0, 90.0))
            headings.add(Math.toRadians(90.0))
            
            // Back straight up the safe corridor to a Y=120 position above the garden
            points.add(poseFactory.of(135.5, 120.0, 90.0))
            headings.add(Math.toRadians(90.0))
            
            // Strafe into the final corner vertically
            val adjustedBlueCorner = poseFactory.of(135.5, blueCorner.y(), 90.0)
            points.add(adjustedBlueCorner)
            headings.add(Math.toRadians(90.0))
        }

        return buildSafePaths(points, headings)
    }

    // =========================================================================
    // Flower 1..4 Geometry & Paths (1=Top, 2=Right, 3=Bottom, 4=Left)
    // Robot 18x18 (half=9"): Facing forward directly at the flower.
    // 12" approach pose: robot center sits 12" back from flower contact.
    // Scoop pose: robot moves right up to flower.
    // =========================================================================

    // Flower 1 (Top Wall): center at (46.8, 140.5). Wall at Y=144. Heading = 90° (Facing North)
    val flower1ApproachPose: Pose = poseFactory.of(46.8, 111.0, 90.0) // ~24" total away from center, facing it
    val flower1ScoopPose: Pose = poseFactory.of(46.8, 136.0, 90.0)

    // Flower 2 (Right Wall): center at (140.5, 94.8). Wall at X=144. Heading = 0° (Facing East)
    val flower2ApproachPose: Pose = poseFactory.of(111.0, 94.8, 0.0) // ~24" total away from center, facing it
    val flower2ScoopPose: Pose = poseFactory.of(136.0, 94.8, 0.0)

    // Flower 3 (Bottom Wall): center at (94.5, 3.5). Wall at Y=0. Heading = 270° (Facing South)
    val flower3ApproachPose: Pose = poseFactory.of(94.5, 33.0, 270.0) // ~24" total away from center, facing it
    val flower3ScoopPose: Pose = poseFactory.of(94.5, 8.0, 270.0)

    // Flower 4 (Left Wall): center at (3.5, 47.0). Wall at X=0. Heading = 180° (Facing West)
    val flower4ApproachPose: Pose = poseFactory.of(33.0, 47.0, 180.0) // ~24" total away from center, facing it
    val flower4ScoopPose: Pose = poseFactory.of(8.0, 47.0, 180.0)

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
        // Transit through safe corridor
        // Ensure distance from left/right walls is at least 10" (accounting for 8.75" robot half-width)
        val corridorX = if (fromPose.x() < 72.0) 42.75 else 101.25
        
        val points = listOf(
            fromPose,
            poseFactory.of(corridorX, fromPose.y(), Math.toDegrees(fromPose.heading())),
            poseFactory.of(corridorX, approach.y(), Math.toDegrees(approach.heading())),
            approach
        )
        val headings = listOf(
            fromPose.heading(),
            fromPose.heading(),
            approach.heading(),
            approach.heading()
        )
        return buildSafePaths(points, headings)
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
        // Return through safe corridor (26.5 for Red, 117.5 for Blue)
        val isBlue = oppositeShootPose.x() > 72.0
        val corridorX = if (isBlue) 117.5 else 26.5
        
        // Ensure that once we are in the safe corridor, we snap to the correct shooting heading
        val targetHeadingRad = oppositeShootPose.heading()
        val targetHeading = Math.toDegrees(targetHeadingRad)
        
        val points = listOf(
            approach,
            poseFactory.of(corridorX, approach.y(), Math.toDegrees(approach.heading())),
            poseFactory.of(corridorX, oppositeShootPose.y(), targetHeading),
            poseFactory.of(oppositeShootPose.x(), oppositeShootPose.y(), targetHeading),
            oppositeShootPose
        )
        val headings = listOf(
            approach.heading(),
            approach.heading(),
            targetHeadingRad,
            targetHeadingRad,
            targetHeadingRad
        )
        return buildSafePaths(points, headings)
    }

    fun originCornerToShootPaths(targetShootPose: Pose, route: TraverseRoute): List<Path> {
        val isBlue = targetShootPose.x() > 72.0

        // Safe boundaries for pulling out horizontally (Dog-Leg) to avoid Flower 1/3 clipping
        val safeY = if (targetShootPose.y() < 30.0) 30.0 else if (targetShootPose.y() > 114.0) 114.0 else targetShootPose.y()
        val rx = if (route == TraverseRoute.CENTER) 72.0 else (if (isBlue) 117.5 else 26.5)
        
        // Target heading is defined by the destination shoot pose
        val targetHeadingRad = targetShootPose.heading()

        val points = mutableListOf<Pose>()
        val headings = mutableListOf<Double>()

        if (!isBlue) {
            // RED: pull out to safe corridor/center, drive to target Y, then strafe West to target
            points.add(originCornerPose)
            headings.add(Math.toRadians(270.0))
            
            // First, back vertically out of the corner to Y=24 to clear the wall safely
            points.add(poseFactory.of(originCornerPose.x(), 24.0, 270.0))
            headings.add(Math.toRadians(270.0))
            
            // Strafe horizontally out to safe corridor X
            points.add(poseFactory.of(rx, 24.0, 270.0))
            headings.add(Math.toRadians(270.0))
            
            // Snap to final shoot heading while traversing the safe corridor
            points.add(poseFactory.of(rx, safeY, Math.toDegrees(targetHeadingRad)))
            headings.add(targetHeadingRad)
            
            points.add(poseFactory.of(targetShootPose.x(), safeY, Math.toDegrees(targetHeadingRad)))
            headings.add(targetHeadingRad)
            
            points.add(targetShootPose)
            headings.add(targetHeadingRad)
        } else {
            // BLUE: pull out to safe corridor/center, drive to safe target Y, then strafe East
            val blueCorner = poseFactory.of(133.5, 133.5, 90.0)
            val startCornerHeading = 90.0 // Starting facing up
            
            points.add(blueCorner)
            headings.add(Math.toRadians(startCornerHeading))
            
            // First, back vertically out of the corner to Y=120 to clear the wall safely
            points.add(poseFactory.of(blueCorner.x(), 120.0, startCornerHeading))
            headings.add(Math.toRadians(startCornerHeading))
            
            // Strafe horizontally out to safe corridor X
            points.add(poseFactory.of(rx, 120.0, startCornerHeading))
            headings.add(Math.toRadians(startCornerHeading))
            
            // Snap to final shoot heading while traversing the safe corridor
            points.add(poseFactory.of(rx, safeY, Math.toDegrees(targetHeadingRad)))
            headings.add(targetHeadingRad)
            
            points.add(poseFactory.of(targetShootPose.x(), safeY, Math.toDegrees(targetHeadingRad)))
            headings.add(targetHeadingRad)
            
            points.add(targetShootPose)
            headings.add(targetHeadingRad)
        }

        return buildSafePaths(points, headings)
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

    val blueAprilTagStartPose: Pose = poseFactory.of(81.0, 135.5, 270.0)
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

    val blueSimpleStartPose: Pose = poseFactory.of(120.0, 8.5, 90.0)

    fun blueSimpleParkPaths(): List<Path> {
        val p1 = poseFactory.of(108.0, blueOppositeParkEndPose.y(), 90.0)
        return listOf(
            Paths.line(blueSimpleStartPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueOppositeParkEndPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))
        )
    }

    val blueTopStdStartPose: Pose = poseFactory.of(81.0, 8.5, 90.0)
    val blueTopAltStartPose: Pose = poseFactory.of(111.25, 8.5, 90.0)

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
        val points = listOf(
            blueAltIntermediateTarget,
            poseFactory.of(108.0, blueAltIntermediateTarget.y(), 270.0),
            poseFactory.of(108.0, 19.0, 270.0),
            poseFactory.of(89.0, 19.0, 90.0)
        )
        val headings = listOf(
            Math.toRadians(245.0),
            Math.toRadians(270.0),
            Math.toRadians(270.0),
            Math.toRadians(90.0)
        )
        return buildSafePaths(points, headings)
    }

    // =========================================================================
    // Park Auto Specific Linear Segments (Used by ParkAutoOpMode)
    // =========================================================================
    val parkStartPose: Pose = poseFactory.of(63.0, 8.5, 90.0)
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
        useTopHalf: Boolean = false
    ): List<Path> {
        val startHeadingRad = fromPose.heading()
        
        // We now preserve the heading from the previous cycle so the robot simply strafes to park!
        val targetHeadingRad = startHeadingRad
        
        val parkPose = if (isBlueAlliance) {
            if (useTopHalf) blueParkTopHalfPose else blueParkBottomHalfPose
        } else {
            if (useTopHalf) redParkTopHalfPose else redParkBottomHalfPose
        }

        val corridorX = if (isBlueAlliance) 117.5 else 26.5
        val targetParkY = parkPose.y()

        // Dog-leg safety to clear Flower 1 & Flower 3 when departing a shoot position
        val safeFromY = if (fromPose.y() < 30.0) 30.0 else if (fromPose.y() > 114.0) 114.0 else fromPose.y()

        val points = mutableListOf<Pose>()
        val headings = mutableListOf<Double>()
        
        points.add(fromPose)
        headings.add(startHeadingRad)

        // Step 0: Move vertically to safe Y depth first if deep in a pocket
        if (Math.abs(fromPose.y() - safeFromY) > 1.0) {
            points.add(poseFactory.of(fromPose.x(), safeFromY, Math.toDegrees(startHeadingRad)))
            headings.add(startHeadingRad)
        }

        // Step 1: Strafe to safe corridor X while maintaining initial heading
        points.add(poseFactory.of(corridorX, safeFromY, Math.toDegrees(startHeadingRad)))
        headings.add(startHeadingRad)

        // Step 2: Drive vertically along corridor to target park Y
        points.add(poseFactory.of(corridorX, targetParkY, Math.toDegrees(startHeadingRad)))
        headings.add(startHeadingRad)

        // Step 3 & 4: Slide horizontally into final park tile and rotate to final heading
        points.add(poseFactory.of(parkPose.x(), parkPose.y(), Math.toDegrees(targetHeadingRad)))
        headings.add(targetHeadingRad)
        
        return buildSafePaths(points, headings)
    }
}
