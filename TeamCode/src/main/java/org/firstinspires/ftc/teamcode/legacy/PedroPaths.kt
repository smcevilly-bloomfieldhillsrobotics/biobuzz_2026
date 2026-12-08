package org.firstinspires.ftc.teamcode.legacy

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*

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

    val aprilTagStartPose: Pose = poseFactory.of(63.25, 135.5, 270.0)
    val aprilTagIntermediatePose: Pose = poseFactory.of(36.0, 130.0, 270.0)
    val aprilTagFinalPose: Pose = poseFactory.of(63.25, 130.0, 270.0)

    // Red Park in Tile 25 (Left Half ONLY: X in [0.0, 12.0], Y in [96.0, 120.0]):
    // Option B poses place a 7.00" (X) x 5.00" (Y) = 35.0 sq in footprint over the outer corner of Red Park,
    // guaranteeing reliable park entry while staying 7.00" clear of the opposite half (Y=108.0").
    val redParkBottomHalfPose: Pose = AutoRoutePlanner.RED_PARK_BOTTOM
    val redParkTopHalfPose: Pose = AutoRoutePlanner.RED_PARK_TOP
    val parkEndPose: Pose get() = redParkBottomHalfPose
    val redOppositeParkEndPose: Pose get() = redParkTopHalfPose

    // Blue Park in Tile 12 (Right Half ONLY: X in [132.0, 144.0], Y in [24.0, 48.0]):
    val blueParkBottomHalfPose: Pose = AutoRoutePlanner.BLUE_PARK_BOTTOM
    val blueParkTopHalfPose: Pose = AutoRoutePlanner.BLUE_PARK_TOP
    val blueParkEndPose: Pose get() = blueParkTopHalfPose
    val blueOppositeParkEndPose: Pose get() = blueParkBottomHalfPose

    val redTopAltStartPose: Pose = poseFactory.of(32.75, 135.5, 270.0)
    val redTopStdStartPose: Pose = poseFactory.of(63.25, 135.5, 270.0)
    val redOppositeShootPose: Pose = poseFactory.of(63.25, 130.0, 270.0)

    // Destination at (0, 0) Red Garden corner: flush with x=0 and y=0 walls (8.75, 8.50, 270°)
    val originCornerPose: Pose = AutoRoutePlanner.RED_GARDEN_POSE

    fun redOppositeBypassPaths(): List<Path> {
        val p1 = poseFactory.of(63.25, 128.0, 270.0)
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

    fun shootToOriginCornerPaths(
        fromPose: Pose,
        route: TraverseRoute,
        alliance: AllianceColor = if (fromPose.x() > 72.0) AllianceColor.BLUE else AllianceColor.RED
    ): List<Path> = AutoRoutePlanner.planToPickup(fromPose, alliance, PickupTarget.GARDEN, route)

    // =========================================================================
    // Flower 1..4 Geometry & Paths (1=Top, 2=Right, 3=Bottom, 4=Left)
    // =========================================================================
    val flower1ApproachPose: Pose = AutoRoutePlanner.FLOWER_1_APPROACH
    val flower1ScoopPose: Pose = AutoRoutePlanner.FLOWER_1_SCOOP

    val flower2ApproachPose: Pose = AutoRoutePlanner.FLOWER_2_APPROACH
    val flower2ScoopPose: Pose = AutoRoutePlanner.FLOWER_2_SCOOP

    val flower3ApproachPose: Pose = AutoRoutePlanner.FLOWER_3_APPROACH
    val flower3ScoopPose: Pose = AutoRoutePlanner.FLOWER_3_SCOOP

    val flower4ApproachPose: Pose = AutoRoutePlanner.FLOWER_4_APPROACH
    val flower4ScoopPose: Pose = AutoRoutePlanner.FLOWER_4_SCOOP

    fun getFlowerApproachPose(flowerNum: Int): Pose = AutoRoutePlanner.getFlowerApproachPose(flowerNum)

    fun getFlowerScoopPose(flowerNum: Int): Pose = AutoRoutePlanner.getFlowerScoopPose(flowerNum)

    fun shootToFlowerApproachPaths(fromPose: Pose, flowerNum: Int): List<Path> {
        val alliance = if (fromPose.x() > 72.0) AllianceColor.BLUE else AllianceColor.RED
        val target = when (flowerNum) {
            1 -> PickupTarget.RED_PARK_SIDE
            2 -> PickupTarget.BLUE_GARDEN_SIDE
            3 -> PickupTarget.BLUE_PARK_SIDE
            4 -> PickupTarget.RED_GARDEN_SIDE
            else -> PickupTarget.RED_PARK_SIDE
        }
        return AutoRoutePlanner.planToPickup(fromPose, alliance, target, TraverseRoute.CORRIDOR)
    }

    fun flowerApproachToScoopPath(flowerNum: Int): Path {
        val approach = getFlowerApproachPose(flowerNum)
        val scoop = getFlowerScoopPose(flowerNum)
        return Paths.line(approach, scoop).constant(approach.heading())
    }

    fun flowerScoopToReversePath(flowerNum: Int): Path {
        val scoop = getFlowerScoopPose(flowerNum)
        val approach = getFlowerApproachPose(flowerNum)
        return Paths.line(scoop, approach).constant(scoop.heading())
    }

    fun flowerApproachToOppositeShootPaths(flowerNum: Int, oppositeShootPose: Pose): List<Path> {
        val approach = getFlowerApproachPose(flowerNum)
        val alliance = if (oppositeShootPose.x() > 72.0) AllianceColor.BLUE else AllianceColor.RED
        return AutoRoutePlanner.planToShoot(approach, alliance, TraverseRoute.CORRIDOR, oppositeShootPose)
    }

    fun originCornerToShootPaths(
        targetShootPose: Pose,
        route: TraverseRoute,
        alliance: AllianceColor = if (targetShootPose.x() > 72.0) AllianceColor.BLUE else AllianceColor.RED
    ): List<Path> {
        val corner = AutoRoutePlanner.getGardenCornerPose(alliance)
        return AutoRoutePlanner.planToShoot(corner, alliance, route, targetShootPose)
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
        val p1 = poseFactory.of(63.25, aprilTagStartPose.y(), 270.0)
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

    val blueAprilTagStartPose: Pose = poseFactory.of(80.75, 135.5, 270.0)
    val blueAprilTagIntermediatePose: Pose = poseFactory.of(108.0, 14.0, 90.0)
    val blueAprilTagFinalPose: Pose = poseFactory.of(80.75, 14.0, 90.0)
    val blueOppositeShootPose: Pose = poseFactory.of(80.75, 14.0, 90.0)

    fun blueOppositeBypassPaths(): List<Path> {
        val p1 = poseFactory.of(80.75, 16.0, 90.0)
        return listOf(
            Paths.line(blueAprilTagFinalPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueOppositeShootPose).constant(Math.toRadians(90.0))
        )
    }

    val blueSimpleStartPose: Pose = poseFactory.of(120.0, 8.5, 90.0)

    fun blueSimpleParkPaths(): List<Path> {
        val p1 = poseFactory.of(AutoRoutePlanner.BLUE_PARK_BYPASS_X, blueOppositeParkEndPose.y(), 90.0)
        return listOf(
            Paths.line(blueSimpleStartPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueOppositeParkEndPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))
        )
    }

    val blueTopStdStartPose: Pose = poseFactory.of(80.75, 8.5, 90.0)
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
        val p1 = poseFactory.of(80.75, blueAprilTagStartPose.y(), 90.0)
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
    val parkPose2: Pose = poseFactory.of(36.0, redParkBottomHalfPose.y(), 90.0)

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
        useTopHalf: Boolean = false,
        parkRoute: TraverseRoute = TraverseRoute.CORRIDOR
    ): List<Path> {
        val alliance = if (isBlueAlliance) AllianceColor.BLUE else AllianceColor.RED
        val target = if (useTopHalf) ParkTarget.TOP_HALF else ParkTarget.BOTTOM_HALF
        return AutoRoutePlanner.planSafePark(fromPose, alliance, target, parkRoute)
    }
}
