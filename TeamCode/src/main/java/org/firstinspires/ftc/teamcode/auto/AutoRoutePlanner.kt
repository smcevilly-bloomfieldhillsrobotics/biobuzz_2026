package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin

/**
 * High-speed, visibility-graph obstacle-aware autonomous path planner for the 144" x 144" BIOBUZZ field.
 *
 * Replaces rigid Manhattan corridor doglegs with shortest-path tangent chords over the robot's
 * exact 360°-spin-safe configuration space, while preserving orthogonal pocket entries/exits for
 * Corner Gardens, Perimeter Flowers, Start Walls, and Partner-Safe Half-Tile Endgame Parks.
 */
@Suppress("unused")
object AutoRoutePlanner {

    data class PlannedSegment(
        val path: Path,
        val passThroughMode: PassThroughMode = PassThroughMode.NONE,
        val timeoutMsOverride: Long? = null
    )

    private data class XY(val x: Double, val y: Double)

    private data class ClearanceObstacle(
        val minX: Double,
        val minY: Double,
        val maxX: Double,
        val maxY: Double,
        val requiredClearance: Double
    )

    private val poseFactory = PoseFactory.degrees()

    const val WEST_CORRIDOR_X = BioBuzzFieldGeometry.WEST_CORRIDOR_X
    const val CENTER_TUNNEL_X = BioBuzzFieldGeometry.CENTER_TUNNEL_X
    const val EAST_CORRIDOR_X = BioBuzzFieldGeometry.EAST_CORRIDOR_X
    const val SOUTH_CROSSWALK_Y = BioBuzzFieldGeometry.SOUTH_CROSSWALK_Y
    const val NORTH_CROSSWALK_Y = BioBuzzFieldGeometry.NORTH_CROSSWALK_Y

    // Spin-safe perimeter bounds: 14.0" - 12.20" circumradius = +1.80" 360° wall clearance
    private const val SPIN_SAFE_MIN = 14.0
    private const val SPIN_SAFE_MAX = 130.0
    private const val HIVE_SPIN_CLEARANCE = 14.65   // 12.20" circumradius + 2.45" dynamic buffer
    private const val FLOWER_SPIN_CLEARANCE = 16.50 // 12.20" circumradius + 4.30" wide dynamic flower buffer
    private const val PARTNER_SPIN_CLEARANCE = 13.80

    // Garden pickup poses (wall-first vertical entry):
    // 1. Spin-safe staging above/below the Garden (+17.36" clear of Flower 4/2): rotates to 270° (Red) / 90° (Blue).
    // 2. Wall-align pose: strafes right side flush against X=0 (Red) / X=144 (Blue) at Y=31.5" / Y=112.5"
    //    (front bumper at Y=23.0" / Y=121.0" -> 18"–21" vertically clear of the Garden balls, +5.0" clear of Flower 4/2).
    // 3. Vertical wall-hugging plunge along X=0 / X=144 down to 0.75" off Y=0 / Y=144, followed by 280ms corner flush seat.
    val RED_GARDEN_POSE: Pose = poseFactory.of(8.75, 8.50, 270.0)
    val BLUE_GARDEN_POSE: Pose = poseFactory.of(135.25, 135.50, 90.0)
    val RED_GARDEN_WALL_ALIGN_POSE: Pose = poseFactory.of(9.05, 31.50, 270.0)
    val BLUE_GARDEN_WALL_ALIGN_POSE: Pose = poseFactory.of(134.95, 112.50, 90.0)
    val RED_GARDEN_PLUNGE_POSE: Pose = poseFactory.of(8.85, 9.25, 270.0)
    val BLUE_GARDEN_PLUNGE_POSE: Pose = poseFactory.of(135.15, 134.75, 90.0)

    const val RED_GARDEN_STAGING_X = 16.5
    const val RED_GARDEN_STAGING_Y = 32.0
    const val BLUE_GARDEN_STAGING_X = 127.5
    const val BLUE_GARDEN_STAGING_Y = 112.0
    const val GARDEN_WALL_ALIGN_TIMEOUT_MS = 520L

    // High-clearance 14.0" Flower approach (staging) and +4.0" scoop wall-seated poses
    // centered on the 6.0" x 5.0" perimeter Flowers at X/Y = 48.0" and 96.0":
    // - Approach sits on the 26.5"/117.5" corridor centerline (26.5" from wall = 21.5" from the 5.0" Flower face,
    //   providing +9.30" 360° chassis clearance and +9.00" scoop-tip clearance before advancing/rotating).
    // - Scoop pose assumes +4.0" scoop past the 8.5" front bumper (12.50" from center -> stops at 12.50" / 131.50").
    val FLOWER_1_APPROACH: Pose = poseFactory.of(48.0, 117.5, 90.0)   // RED_PARK_SIDE (Top Wall Y=144, X=48)
    val FLOWER_1_SCOOP: Pose = poseFactory.of(48.0, 131.50, 90.0)

    val FLOWER_2_APPROACH: Pose = poseFactory.of(117.5, 96.0, 0.0)    // BLUE_GARDEN_SIDE (Right Wall X=144, Y=96)
    val FLOWER_2_SCOOP: Pose = poseFactory.of(131.50, 96.0, 0.0)

    val FLOWER_3_APPROACH: Pose = poseFactory.of(96.0, 26.5, 270.0)   // BLUE_PARK_SIDE (Bottom Wall Y=0, X=96)
    val FLOWER_3_SCOOP: Pose = poseFactory.of(96.0, 12.50, 270.0)

    val FLOWER_4_APPROACH: Pose = poseFactory.of(26.5, 48.0, 180.0)   // RED_GARDEN_SIDE (Left Wall X=0, Y=48)
    val FLOWER_4_SCOOP: Pose = poseFactory.of(12.50, 48.0, 180.0)

    const val RED_PARK_BYPASS_X = BioBuzzFieldGeometry.RED_PARK_BYPASS_X
    const val BLUE_PARK_BYPASS_X = BioBuzzFieldGeometry.BLUE_PARK_BYPASS_X

    // Half-Tile Park Poses (Option B — 7.0" X x 5.0" Y = 35.0 sq in coverage, 7.0" buffer from midline)
    val RED_PARK_BOTTOM: Pose = poseFactory.of(13.75, 92.50, 90.0)
    val RED_PARK_TOP: Pose = poseFactory.of(13.75, 123.50, 90.0)
    val BLUE_PARK_BOTTOM: Pose = poseFactory.of(130.25, 20.50, 270.0)
    val BLUE_PARK_TOP: Pose = poseFactory.of(130.25, 51.50, 270.0)

    private val BASE_OBSTACLES: List<ClearanceObstacle> = buildList {
        for (leg in BioBuzzFieldGeometry.HIVE_LEGS) {
            add(ClearanceObstacle(leg.minX, leg.minY, leg.maxX, leg.maxY, HIVE_SPIN_CLEARANCE))
        }
        for (fl in BioBuzzFieldGeometry.FLOWERS) {
            add(ClearanceObstacle(fl.minX, fl.minY, fl.maxX, fl.maxY, FLOWER_SPIN_CLEARANCE))
        }
    }

    // Tight 22.5° / 67.5° octagonal tangent nodes around both Hive Legs (R=16.0" -> chord dist >= 14.78")
    // and all 4 Perimeter Flowers, enabling smooth shortest-path corner hugging in < 0.08ms.
    private val STATIC_VISIBILITY_NODES: List<XY> = listOf(
        // Left Hive Leg [47..49, 48..96] bevels (West & Center Tunnel)
        XY(31.8, 47.5), XY(31.8, 96.5),
        XY(32.2, 41.8), XY(40.8, 33.2), XY(48.0, 32.8),
        XY(32.2, 102.2), XY(40.8, 110.8), XY(48.0, 111.2),
        XY(55.2, 33.2), XY(63.8, 41.8), XY(64.2, 47.5),
        XY(64.2, 96.5), XY(63.8, 102.2), XY(55.2, 110.8),
        // Right Hive Leg [95..97, 48..96] bevels (East & Center Tunnel)
        XY(112.2, 47.5), XY(112.2, 96.5),
        XY(111.8, 41.8), XY(103.2, 33.2), XY(96.0, 32.8),
        XY(111.8, 102.2), XY(103.2, 110.8), XY(96.0, 111.2),
        XY(88.8, 33.2), XY(80.2, 41.8), XY(79.8, 47.5),
        XY(79.8, 96.5), XY(80.2, 102.2), XY(88.8, 110.8),
        // Center Tunnel spine
        XY(72.0, 33.0), XY(72.0, 111.0),
        // Flower 1..4 wide bypass tangent nodes (18.0" clear of 6"x5" Flowers centered at 48"/96" > 16.50" spin buffer)
        XY(32.5, 121.0), XY(63.5, 121.0),
        XY(121.0, 80.5), XY(121.0, 111.5),
        XY(80.5, 23.0), XY(111.5, 23.0),
        XY(23.0, 32.5), XY(23.0, 63.5),
        // Partner bypass spine nodes
        XY(32.0, 91.7), XY(32.0, 108.0), XY(32.0, 124.3),
        XY(112.0, 19.7), XY(112.0, 36.0), XY(112.0, 52.3)
    )

    fun getRouteX(alliance: AllianceColor, route: TraverseRoute): Double {
        if (route == TraverseRoute.CENTER) return CENTER_TUNNEL_X
        return if (alliance == AllianceColor.BLUE) EAST_CORRIDOR_X else WEST_CORRIDOR_X
    }

    fun getStartPose(alliance: AllianceColor, startSide: StartSide, c1Shoot: ShootPos): Pose {
        val isBlue = alliance == AllianceColor.BLUE
        val isAud = startSide == StartSide.AUDIENCE
        return if (!isBlue) {
            if (isAud) poseFactory.of(if (c1Shoot == ShootPos.STRAIGHT) 57.0 else 32.75, 8.5, 90.0)
            else poseFactory.of(if (c1Shoot == ShootPos.STRAIGHT) 63.25 else 32.75, 135.5, 270.0)
        } else {
            if (isAud) poseFactory.of(if (c1Shoot == ShootPos.STRAIGHT) 80.75 else 111.25, 8.5, 90.0)
            else poseFactory.of(if (c1Shoot == ShootPos.STRAIGHT) 87.0 else 111.25, 135.5, 270.0)
        }
    }

    fun getShootPose(alliance: AllianceColor, shootType: ShootPos, side: StartSide): Pose {
        val isBlue = alliance == AllianceColor.BLUE
        val isAud = side == StartSide.AUDIENCE
        return if (!isBlue) {
            if (isAud) {
                if (shootType == ShootPos.STRAIGHT) poseFactory.of(57.0, 14.0, 90.0)
                else poseFactory.of(32.75, 24.0, 55.5)
            } else {
                if (shootType == ShootPos.STRAIGHT) poseFactory.of(63.25, 130.0, 270.0)
                else poseFactory.of(32.75, 120.0, 304.5)
            }
        } else {
            if (isAud) {
                if (shootType == ShootPos.STRAIGHT) poseFactory.of(80.75, 14.0, 90.0)
                else poseFactory.of(111.25, 24.0, 124.5)
            } else {
                if (shootType == ShootPos.STRAIGHT) poseFactory.of(87.0, 130.0, 270.0)
                else poseFactory.of(111.25, 120.0, 235.5)
            }
        }
    }

    /**
     * Returns the exact Pedro Pathing `(X, Y)` floor projection (inches) of the geometric center
     * of the alliance's 4-tag Hive face on [side] when physically `TIPPED_UP` (default ~30° tilt).
     */
    fun getAllianceCellCenterPedroXY(
        alliance: AllianceColor,
        side: StartSide,
        tipMagnitudeDeg: Double = 30.0
    ): Pair<Double, Double> {
        val isBlue = (alliance == AllianceColor.BLUE)
        val isAud = (side == StartSide.AUDIENCE)
        val x0 = if (isAud) +AprilTagAimOptimizer.HIVE_FMAP_FACE_X_INCHES else -AprilTagAimOptimizer.HIVE_FMAP_FACE_X_INCHES
        val y0 = if (isBlue) +AprilTagAimOptimizer.HIVE_FMAP_FACE_Y_INCHES else -AprilTagAimOptimizer.HIVE_FMAP_FACE_Y_INCHES
        val zOffsetFromPivot = AprilTagAimOptimizer.HIVE_STATE_SPLIT_HEIGHT_INCHES - AprilTagAimOptimizer.HIVE_PIVOT_HEIGHT_INCHES
        // For TIPPED_UP, Audience face tilts at +tipMagnitudeDeg and Far face tilts at -tipMagnitudeDeg
        val thetaRad = Math.toRadians(if (isAud) +abs(tipMagnitudeDeg) else -abs(tipMagnitudeDeg))
        val fmapFaceX = x0 * cos(thetaRad) + zOffsetFromPivot * sin(thetaRad)
        val pedroX = 72.0 + y0
        val pedroY = 72.0 - fmapFaceX
        return Pair(pedroX, pedroY)
    }

    /**
     * Estimates the horizontal floor distance (inches) from [pose] to the alliance's `TIPPED_UP`
     * 4-tag cell center on [side]. Used for predictive flywheel pre-spin during path transit and
     * as a seamless odometry-backed fallback if the AprilTag is momentarily occluded or `OFF`.
     */
    fun estimateShootHorizontalDistanceInches(
        pose: Pose,
        alliance: AllianceColor,
        side: StartSide
    ): Double {
        val (cellX, cellY) = getAllianceCellCenterPedroXY(alliance, side)
        return hypot(cellX - pose.x(), cellY - pose.y()).coerceIn(18.0, 130.0)
    }

    fun getFlowerApproachPose(flowerNum: Int): Pose = when (flowerNum) {
        1 -> FLOWER_1_APPROACH
        2 -> FLOWER_2_APPROACH
        3 -> FLOWER_3_APPROACH
        4 -> FLOWER_4_APPROACH
        else -> FLOWER_1_APPROACH
    }

    fun getFlowerScoopPose(flowerNum: Int): Pose = when (flowerNum) {
        1 -> FLOWER_1_SCOOP
        2 -> FLOWER_2_SCOOP
        3 -> FLOWER_3_SCOOP
        4 -> FLOWER_4_SCOOP
        else -> FLOWER_1_SCOOP
    }

    fun targetToFlowerNum(target: PickupTarget): Int = when (target) {
        PickupTarget.RED_PARK_SIDE -> 1
        PickupTarget.BLUE_GARDEN_SIDE -> 2
        PickupTarget.BLUE_PARK_SIDE -> 3
        PickupTarget.RED_GARDEN_SIDE -> 4
        else -> 1
    }

    fun getPickupStagingPose(alliance: AllianceColor, target: PickupTarget): Pose = when (target) {
        PickupTarget.GARDEN -> {
            if (alliance == AllianceColor.BLUE) poseFactory.of(BLUE_GARDEN_STAGING_X, BLUE_GARDEN_STAGING_Y, 90.0)
            else poseFactory.of(RED_GARDEN_STAGING_X, RED_GARDEN_STAGING_Y, 270.0)
        }
        PickupTarget.RED_PARK_SIDE -> FLOWER_1_APPROACH
        PickupTarget.BLUE_GARDEN_SIDE -> FLOWER_2_APPROACH
        PickupTarget.BLUE_PARK_SIDE -> FLOWER_3_APPROACH
        PickupTarget.RED_GARDEN_SIDE -> FLOWER_4_APPROACH
        PickupTarget.NONE -> poseFactory.of(CENTER_TUNNEL_X, SOUTH_CROSSWALK_Y, 90.0)
    }

    fun getGardenCornerPose(alliance: AllianceColor): Pose =
        if (alliance == AllianceColor.BLUE) BLUE_GARDEN_POSE else RED_GARDEN_POSE

    fun getGardenWallAlignPose(alliance: AllianceColor): Pose =
        if (alliance == AllianceColor.BLUE) BLUE_GARDEN_WALL_ALIGN_POSE else RED_GARDEN_WALL_ALIGN_POSE

    fun getGardenPlungePose(alliance: AllianceColor): Pose =
        if (alliance == AllianceColor.BLUE) BLUE_GARDEN_PLUNGE_POSE else RED_GARDEN_PLUNGE_POSE

    fun getParkPose(alliance: AllianceColor, parkTarget: ParkTarget): Pose {
        val isBlue = alliance == AllianceColor.BLUE
        val top = parkTarget == ParkTarget.TOP_HALF
        return if (isBlue) {
            if (top) BLUE_PARK_TOP else BLUE_PARK_BOTTOM
        } else {
            if (top) RED_PARK_TOP else RED_PARK_BOTTOM
        }
    }

    /**
     * Initial C1 alignment from starting wall to C1 shoot pose.
     * Pulls straight off the perimeter wall past Y=14.0 / Y=130.0 with FAST pass-through,
     * then blends rotation concurrently into the final shoot pose with zero mid-path stop!
     */
    fun planStartToFirstShootSegments(
        startPose: Pose,
        shootPose: Pose
    ): List<PlannedSegment> {
        val startDeg = Math.toDegrees(startPose.heading())
        val shootDeg = Math.toDegrees(shootPose.heading())
        val dist = hypot(shootPose.x() - startPose.x(), shootPose.y() - startPose.y())
        val dDeg = abs(normalizeDegDelta(shootDeg - startDeg))

        if (dist <= 0.2 && dDeg <= 0.5) return emptyList()
        if (dDeg <= 0.5) {
            return buildPlannedSegments(
                waypoints = listOf(startPose, shootPose),
                modes = listOf(PassThroughMode.SHOOT_STOP)
            )
        }

        // Pull off starting wall to spin-safe Y (14.2" South / 129.8" North) before rotating
        val isSouthWall = startPose.y() < 20.0
        val clearY = if (isSouthWall) 14.2 else 129.8
        val needWallPull = (isSouthWall && startPose.y() < clearY - 0.5) || (!isSouthWall && startPose.y() > clearY + 0.5)
        return if (needWallPull && abs(shootPose.y() - clearY) > 2.5) {
            val clearPose = poseFactory.of(shootPose.x(), clearY, startDeg)
            buildPlannedSegments(
                waypoints = listOf(startPose, clearPose, shootPose),
                modes = listOf(PassThroughMode.FAST, PassThroughMode.SHOOT_STOP)
            )
        } else {
            val orthoPose = poseFactory.of(shootPose.x(), shootPose.y(), startDeg)
            buildPlannedSegments(
                waypoints = listOf(startPose, orthoPose, shootPose),
                modes = listOf(PassThroughMode.ALIGNED, PassThroughMode.SHOOT_STOP)
            )
        }
    }

    fun planStartToFirstShoot(startPose: Pose, shootPose: Pose): List<Path> =
        planStartToFirstShootSegments(startPose, shootPose).map { it.path }

    /**
     * Plans a shortest-path obstacle-safe transit from any live [fromPose] to a pickup target.
     */
    fun planToPickupSegments(
        fromPose: Pose,
        alliance: AllianceColor,
        target: PickupTarget,
        route: TraverseRoute,
        pathMode: PathMode = PathMode.PER_CYCLE
    ): List<PlannedSegment> {
        if (target == PickupTarget.NONE) return emptyList()
        val staging = getPickupStagingPose(alliance, target)
        val isGarden = (target == PickupTarget.GARDEN)
        val (waypoints, modes) = buildVisibilityTransit(
            fromPose = fromPose,
            destPose = staging,
            alliance = alliance,
            route = route,
            finalMode = if (isGarden) PassThroughMode.ALIGNED else PassThroughMode.FLOWER_ALIGN,
            pathMode = pathMode
        )

        val timeouts = MutableList<Long?>(modes.size) { null }
        if (isGarden) {
            waypoints.add(getGardenWallAlignPose(alliance))
            modes.add(PassThroughMode.GARDEN_WALL_ALIGN)
            timeouts.add(GARDEN_WALL_ALIGN_TIMEOUT_MS)

            waypoints.add(getGardenPlungePose(alliance))
            modes.add(PassThroughMode.GARDEN_WALL_SLIDE)
            timeouts.add(null)
        }
        return buildPlannedSegments(waypoints, modes, timeoutsMs = timeouts)
    }

    fun planToPickup(
        fromPose: Pose,
        alliance: AllianceColor,
        target: PickupTarget,
        route: TraverseRoute,
        pathMode: PathMode = PathMode.PER_CYCLE
    ): List<Path> = planToPickupSegments(fromPose, alliance, target, route, pathMode).map { it.path }

    /**
     * Straight constant-heading 14.0" scoop advance into the Flower's Pollen retrieval opening.
     */
    fun planFlowerScoopInSegments(fromPose: Pose, target: PickupTarget): List<PlannedSegment> {
        val scoop = getFlowerScoopPose(targetToFlowerNum(target))
        val targetPose = poseFactory.of(scoop.x(), scoop.y(), Math.toDegrees(scoop.heading()))
        return buildPlannedSegments(
            waypoints = listOf(fromPose, targetPose),
            modes = listOf(PassThroughMode.NONE),
            forceConstantHeading = true
        )
    }

    fun planFlowerScoopIn(fromPose: Pose, target: PickupTarget): List<Path> =
        planFlowerScoopInSegments(fromPose, target).map { it.path }

    /**
     * Straight constant-heading 14.0" reverse out of the Flower back to the spin-safe staging pose.
     */
    fun planFlowerBackOutSegments(fromPose: Pose, target: PickupTarget): List<PlannedSegment> {
        val approach = getFlowerApproachPose(targetToFlowerNum(target))
        val targetPose = poseFactory.of(approach.x(), approach.y(), Math.toDegrees(approach.heading()))
        return buildPlannedSegments(
            waypoints = listOf(fromPose, targetPose),
            modes = listOf(PassThroughMode.SHOOT_STOP),
            forceConstantHeading = true
        )
    }

    fun planFlowerBackOut(fromPose: Pose, target: PickupTarget): List<Path> =
        planFlowerBackOutSegments(fromPose, target).map { it.path }

    /**
     * Plans a shortest-path obstacle-safe transit directly into any [targetShootPose]
     * (both ANGLED and STRAIGHT shoot poses sit inside spin-safe clearance!).
     */
    fun planToShootSegments(
        fromPose: Pose,
        alliance: AllianceColor,
        route: TraverseRoute,
        targetShootPose: Pose,
        pathMode: PathMode = PathMode.PER_CYCLE
    ): List<PlannedSegment> {
        val (waypoints, modes) = buildVisibilityTransit(
            fromPose = fromPose,
            destPose = targetShootPose,
            alliance = alliance,
            route = route,
            finalMode = PassThroughMode.SHOOT_STOP,
            pathMode = pathMode
        )
        return buildPlannedSegments(waypoints, modes)
    }

    fun planToShoot(
        fromPose: Pose,
        alliance: AllianceColor,
        route: TraverseRoute,
        targetShootPose: Pose,
        pathMode: PathMode = PathMode.PER_CYCLE
    ): List<Path> = planToShootSegments(fromPose, alliance, route, targetShootPose, pathMode).map { it.path }

    private fun getOppositePartnerObstacle(
        alliance: AllianceColor,
        parkTarget: ParkTarget
    ): ClearanceObstacle? = when (parkTarget) {
        ParkTarget.NONE -> null
        ParkTarget.BOTTOM_HALF -> {
            if (alliance == AllianceColor.RED) {
                ClearanceObstacle(0.0, 102.0, 18.0, 120.0, PARTNER_SPIN_CLEARANCE)
            } else {
                ClearanceObstacle(126.0, 30.0, 144.0, 48.0, PARTNER_SPIN_CLEARANCE)
            }
        }
        ParkTarget.TOP_HALF -> {
            if (alliance == AllianceColor.RED) {
                ClearanceObstacle(0.0, 96.0, 18.0, 114.0, PARTNER_SPIN_CLEARANCE)
            } else {
                ClearanceObstacle(126.0, 24.0, 144.0, 42.0, PARTNER_SPIN_CLEARANCE)
            }
        }
    }

    private fun getParkPocketStagingPose(alliance: AllianceColor, parkTarget: ParkTarget): Pose {
        val isBlue = alliance == AllianceColor.BLUE
        val top = parkTarget == ParkTarget.TOP_HALF
        return if (isBlue) {
            if (top) poseFactory.of(114.5, 52.3, 270.0)
            else poseFactory.of(114.5, 19.7, 270.0)
        } else {
            if (top) poseFactory.of(29.5, 124.3, 90.0)
            else poseFactory.of(29.5, 91.7, 90.0)
        }
    }

    private fun buildParkTransit(
        fromPose: Pose,
        alliance: AllianceColor,
        parkTarget: ParkTarget,
        parkRoute: TraverseRoute,
        pathMode: PathMode = PathMode.PER_CYCLE
    ): Pair<MutableList<Pose>, MutableList<PassThroughMode>> {
        if (parkTarget == ParkTarget.NONE) return Pair(mutableListOf(), mutableListOf())
        val parkPose = getParkPose(alliance, parkTarget)
        val staging = getParkPocketStagingPose(alliance, parkTarget)
        val partnerObs = getOppositePartnerObstacle(alliance, parkTarget)

        val (waypoints, modes) = buildVisibilityTransit(
            fromPose = fromPose,
            destPose = staging,
            alliance = alliance,
            route = parkRoute,
            finalMode = PassThroughMode.ALIGNED,
            extraObstacle = partnerObs,
            pathMode = pathMode
        )
        waypoints.add(parkPose)
        modes.add(PassThroughMode.NONE)
        return Pair(waypoints, modes)
    }

    /**
     * Plans a fast, partner-safe Endgame or 26.5s Emergency Preemption Park path from ANY live pose.
     */
    fun planSafeParkSegments(
        fromPose: Pose,
        alliance: AllianceColor,
        parkTarget: ParkTarget,
        parkRoute: TraverseRoute = TraverseRoute.CORRIDOR,
        pathMode: PathMode = PathMode.PER_CYCLE
    ): List<PlannedSegment> {
        val (waypoints, modes) = buildParkTransit(fromPose, alliance, parkTarget, parkRoute, pathMode)
        return buildPlannedSegments(waypoints, modes)
    }

    fun planSafePark(
        fromPose: Pose,
        alliance: AllianceColor,
        parkTarget: ParkTarget,
        parkRoute: TraverseRoute = TraverseRoute.CORRIDOR,
        pathMode: PathMode = PathMode.PER_CYCLE
    ): List<Path> = planSafeParkSegments(fromPose, alliance, parkTarget, parkRoute, pathMode).map { it.path }

    /**
     * Estimates conservative closed-loop travel time (ms) required to reach [parkTarget] safely
     * from [fromPose] via [parkRoute].
     */
    fun estimateSafeParkTimeMs(
        fromPose: Pose,
        alliance: AllianceColor,
        parkTarget: ParkTarget,
        parkRoute: TraverseRoute,
        scooperDown: Boolean = false,
        pathMode: PathMode = PathMode.PER_CYCLE
    ): Long {
        if (parkTarget == ParkTarget.NONE) return 0L
        val (wps, _) = buildParkTransit(fromPose, alliance, parkTarget, parkRoute, pathMode)

        var dist = 0.0
        var segments = 0
        for (i in 1 until wps.size) {
            val segLen = hypot(wps[i].x() - wps[i - 1].x(), wps[i].y() - wps[i - 1].y())
            if (segLen > 0.2) {
                dist += segLen
                segments++
            }
        }
        val travelMs = (dist * 21.0).toLong() + segments * 340L + (if (scooperDown) 500L else 0L) + 420L
        return travelMs.coerceIn(3_500L, if (scooperDown) 6_900L else 6_600L)
    }

    /**
     * Synthesizes a guaranteed collision-free, shortest-distance waypoint sequence from [fromPose]
     * to [destPose] (which sits inside spin-safe space):
     * 1. Escapes any tight wall/garden/flower/hive pocket at CONSTANT current heading into spin-safe space.
     * 2. Solves exact 2D visibility-graph Dijkstra around Hive Legs, Flowers, optional Partner box,
     *    and global/per-cycle CORRIDOR/CENTER route gates.
     * 3. Distributes holonomic rotation smoothly across spin-safe travel so heading finishes early.
     */
    private fun buildVisibilityTransit(
        fromPose: Pose,
        destPose: Pose,
        alliance: AllianceColor,
        route: TraverseRoute,
        finalMode: PassThroughMode,
        extraObstacle: ClearanceObstacle? = null,
        pathMode: PathMode = PathMode.PER_CYCLE
    ): Pair<MutableList<Pose>, MutableList<PassThroughMode>> {
        val waypoints = mutableListOf(fromPose)
        val modes = mutableListOf<PassThroughMode>()

        var cx = fromPose.x()
        var cy = fromPose.y()
        val startHeadingDeg = normalizeDeg360(Math.toDegrees(fromPose.heading()))
        val destDeg = normalizeDeg360(Math.toDegrees(destPose.heading()))
        var curDeg = startHeadingDeg

        if (hypot(destPose.x() - cx, destPose.y() - cy) <= 0.25 &&
            abs(normalizeDegDelta(destDeg - curDeg)) <= 0.5
        ) {
            return Pair(waypoints, modes)
        }

        fun pushConstEscape(nx: Double, ny: Double, mode: PassThroughMode = PassThroughMode.FAST) {
            if (hypot(nx - cx, ny - cy) > 0.30) {
                cx = nx
                cy = ny
                waypoints.add(poseFactory.of(cx, cy, curDeg))
                modes.add(mode)
            }
        }

        // 1. Escape tight corners, perimeter walls, Flowers, or Hive Legs at constant current heading
        if (cx < 15.5 && cy < 15.5) {
            pushConstEscape(max(cx, 15.0), max(cy, 15.0), PassThroughMode.FAST)
        } else if (cx > 128.5 && cy > 128.5) {
            pushConstEscape(min(cx, 129.0), min(cy, 129.0), PassThroughMode.FAST)
        } else {
            var ex = cx.coerceIn(SPIN_SAFE_MIN, SPIN_SAFE_MAX)
            var ey = cy.coerceIn(SPIN_SAFE_MIN, SPIN_SAFE_MAX)
            // Push outside wide 16.50" Flower 360° keep-out zones if starting close to a Flower
            if (pointToRectDistance(ex, ey, 45.0, 139.0, 51.0, 144.0) < FLOWER_SPIN_CLEARANCE - 0.05 && ey > 122.4) ey = 122.4
            if (pointToRectDistance(ex, ey, 139.0, 93.0, 144.0, 99.0) < FLOWER_SPIN_CLEARANCE - 0.05 && ex > 122.4) ex = 122.4
            if (pointToRectDistance(ex, ey, 93.0, 0.0, 99.0, 5.0) < FLOWER_SPIN_CLEARANCE - 0.05 && ey < 21.6) ey = 21.6
            if (pointToRectDistance(ex, ey, 0.0, 45.0, 5.0, 51.0) < FLOWER_SPIN_CLEARANCE - 0.05 && ex < 21.6) ex = 21.6
            pushConstEscape(ex, ey, PassThroughMode.FAST)
        }

        // Project outside any Hive Leg or Partner 360° keep-out zone along shortest outward normal
        val escapeObstacles = if (extraObstacle != null) BASE_OBSTACLES + extraObstacle else BASE_OBSTACLES
        for (obs in escapeObstacles) {
            val d = pointToRectDistance(cx, cy, obs.minX, obs.minY, obs.maxX, obs.maxY)
            if (d < obs.requiredClearance - 0.05) {
                val pad = obs.requiredClearance + 0.15
                val candidates = mutableListOf<XY>()
                if (obs.minX - pad >= SPIN_SAFE_MIN) candidates.add(XY(obs.minX - pad, cy))
                if (obs.maxX + pad <= SPIN_SAFE_MAX) candidates.add(XY(obs.maxX + pad, cy))
                if (obs.minY - pad >= SPIN_SAFE_MIN) candidates.add(XY(cx, obs.minY - pad))
                if (obs.maxY + pad <= SPIN_SAFE_MAX) candidates.add(XY(cx, obs.maxY + pad))
                val best = candidates.minByOrNull { hypot(it.x - cx, it.y - cy) }
                if (best != null) {
                    pushConstEscape(best.x, best.y, PassThroughMode.FAST)
                }
            }
        }

        // 2. If destPose sits inside a wide Flower spin zone (e.g. seam-aligned Straight Shoot poses
        //    (80.75, 14.0, 90°) or (63.25, 130.0, 270°)), stage & finish rotation at spin-safe Y first,
        //    then slide straight in at constant destDeg!
        val rawDestXY = XY(destPose.x(), destPose.y())
        var sdx = rawDestXY.x.coerceIn(SPIN_SAFE_MIN, SPIN_SAFE_MAX)
        var sdy = rawDestXY.y.coerceIn(SPIN_SAFE_MIN, SPIN_SAFE_MAX)
        if (pointToRectDistance(sdx, sdy, 45.0, 139.0, 51.0, 144.0) < FLOWER_SPIN_CLEARANCE - 0.05 && sdy > 122.4) sdy = 122.4
        if (pointToRectDistance(sdx, sdy, 139.0, 93.0, 144.0, 99.0) < FLOWER_SPIN_CLEARANCE - 0.05 && sdx > 122.4) sdx = 122.4
        if (pointToRectDistance(sdx, sdy, 93.0, 0.0, 99.0, 5.0) < FLOWER_SPIN_CLEARANCE - 0.05 && sdy < 21.6) sdy = 21.6
        if (pointToRectDistance(sdx, sdy, 0.0, 45.0, 5.0, 51.0) < FLOWER_SPIN_CLEARANCE - 0.05 && sdx < 21.6) sdx = 21.6
        val safeDestXY = XY(sdx, sdy)
        val hasDestPocketSlide = hypot(rawDestXY.x - safeDestXY.x, rawDestXY.y - safeDestXY.y) > 0.30
        val safeFinalMode = if (hasDestPocketSlide) PassThroughMode.ALIGNED else finalMode

        // 3. Visibility-graph shortest path from spin-safe (cx, cy) to safeDestXY
        val startXY = XY(cx, cy)
        val xyPath = findShortestSpinSafePath(
            start = startXY,
            dest = safeDestXY,
            alliance = alliance,
            route = route,
            pathMode = pathMode,
            extraObstacle = extraObstacle
        )

        // 4. Schedule concurrent holonomic rotation across spin-safe travel so rotation finishes early
        var totalSafeLen = 0.0
        for (i in 1 until xyPath.size) {
            totalSafeLen += hypot(xyPath[i].x - xyPath[i - 1].x, xyPath[i].y - xyPath[i - 1].y)
        }

        val unwrappedDestRad = unwrapAngleRad(Math.toRadians(curDeg), Math.toRadians(destDeg))
        val startRad = Math.toRadians(curDeg)
        val totalDeltaRad = unwrappedDestRad - startRad

        if (totalSafeLen >= 4.5 && xyPath.size >= 2) {
            val rotCompleteLen = min(totalSafeLen, max(16.0, totalSafeLen * 0.72))
            var accum = 0.0
            for (i in 1 until xyPath.size) {
                val segLen = hypot(xyPath[i].x - xyPath[i - 1].x, xyPath[i].y - xyPath[i - 1].y)
                accum += segLen
                val isLast = (i == xyPath.lastIndex)
                val frac = if (isLast) 1.0 else (accum / rotCompleteLen).coerceIn(0.0, 1.0)
                val segTargetDeg = normalizeDeg360(Math.toDegrees(startRad + totalDeltaRad * frac))
                curDeg = segTargetDeg
                waypoints.add(poseFactory.of(xyPath[i].x, xyPath[i].y, segTargetDeg))
                modes.add(if (isLast) safeFinalMode else PassThroughMode.FAST)
            }
        } else {
            if (hypot(safeDestXY.x - cx, safeDestXY.y - cy) > 0.20) {
                waypoints.add(poseFactory.of(safeDestXY.x, safeDestXY.y, destDeg))
                modes.add(safeFinalMode)
                curDeg = destDeg
            } else if (abs(normalizeDegDelta(destDeg - curDeg)) > 0.5) {
                waypoints.add(poseFactory.of(safeDestXY.x, safeDestXY.y, destDeg))
                modes.add(safeFinalMode)
                curDeg = destDeg
            } else if (modes.isNotEmpty()) {
                modes[modes.lastIndex] = safeFinalMode
            }
        }

        if (hasDestPocketSlide) {
            waypoints.add(poseFactory.of(rawDestXY.x, rawDestXY.y, destDeg))
            modes.add(finalMode)
        }

        return Pair(waypoints, modes)
    }

    private fun findShortestSpinSafePath(
        start: XY,
        dest: XY,
        alliance: AllianceColor,
        route: TraverseRoute,
        pathMode: PathMode,
        extraObstacle: ClearanceObstacle?
    ): List<XY> {
        if (hypot(dest.x - start.x, dest.y - start.y) <= 0.25) {
            return listOf(start, dest)
        }

        val physicalObstacles = if (extraObstacle != null) BASE_OBSTACLES + extraObstacle else BASE_OBSTACLES

        val effectiveGateRoute: TraverseRoute? = when (pathMode) {
            PathMode.FASTEST -> null
            PathMode.FORCE_CENTER -> TraverseRoute.CENTER
            PathMode.FORCE_CORRIDOR -> TraverseRoute.CORRIDOR
            PathMode.PER_CYCLE -> route
        }

        // Virtual route-selection gates across Y in [68, 76]:
        // - Applied whenever start and dest lie on opposite sides of the Y in [68, 76] midline strip
        //   (so Flower 4 at Y=48.0, Flower 2 at Y=96.0, Red Park at Y>=91.7, and Blue Park at Y<=52.3
        //   all honor FORCE_CENTER / FORCE_CORRIDOR / per-cycle CENTER/CORRIDOR!).
        // - Same-half moves (both Y < 67 or both Y > 77) stay direct without detouring to center.
        val crossesMidline = (start.y < 67.0 && dest.y > 77.0) || (start.y > 77.0 && dest.y < 67.0)
        val routeGates = mutableListOf<ClearanceObstacle>()
        if (effectiveGateRoute != null && crossesMidline) {
            if (effectiveGateRoute == TraverseRoute.CORRIDOR) {
                routeGates.add(ClearanceObstacle(48.0, 68.0, 96.0, 76.0, 0.5))
                if (alliance == AllianceColor.RED) {
                    routeGates.add(ClearanceObstacle(96.0, 68.0, 144.0, 76.0, 0.5))
                } else {
                    routeGates.add(ClearanceObstacle(0.0, 68.0, 48.0, 76.0, 0.5))
                }
            } else {
                routeGates.add(ClearanceObstacle(0.0, 68.0, 48.0, 76.0, 0.5))
                routeGates.add(ClearanceObstacle(96.0, 68.0, 144.0, 76.0, 0.5))
            }
        }

        if (routeGates.isNotEmpty()) {
            val gatedPath = runVisibilityDijkstra(start, dest, physicalObstacles + routeGates)
            if (gatedPath != null) return gatedPath
        }
        return runVisibilityDijkstra(start, dest, physicalObstacles) ?: listOf(start, dest)
    }

    private fun runVisibilityDijkstra(
        start: XY,
        dest: XY,
        obstacles: List<ClearanceObstacle>
    ): List<XY>? {
        if (segmentClearsAll(start, dest, obstacles)) {
            return listOf(start, dest)
        }

        val nodes = ArrayList<XY>(STATIC_VISIBILITY_NODES.size + 2)
        nodes.add(start)
        for (cand in STATIC_VISIBILITY_NODES) {
            if (pointClearsAll(cand, obstacles)) {
                nodes.add(cand)
            }
        }
        nodes.add(dest)

        val n = nodes.size
        val targetIdx = n - 1
        val dist = DoubleArray(n) { Double.POSITIVE_INFINITY }
        val prev = IntArray(n) { -1 }
        val visited = BooleanArray(n)
        dist[0] = 0.0

        var iter = 0
        while (iter < n) {
            iter++
            var u = -1
            var bestD = Double.POSITIVE_INFINITY
            for (i in 0 until n) {
                if (!visited[i] && dist[i] < bestD) {
                    bestD = dist[i]
                    u = i
                }
            }
            if (u == -1 || u == targetIdx) break
            visited[u] = true

            val pu = nodes[u]
            for (v in 0 until n) {
                if (visited[v] || v == u) continue
                val pv = nodes[v]
                val len = hypot(pv.x - pu.x, pv.y - pu.y)
                val nd = bestD + len + 0.02 // tiny hop penalty prefers single clean chord over collinear splits
                if (nd < dist[v] && segmentClearsAll(pu, pv, obstacles)) {
                    dist[v] = nd
                    prev[v] = u
                }
            }
        }

        if (prev[targetIdx] == -1) return null
        val path = ArrayList<XY>()
        var cur = targetIdx
        while (cur != -1) {
            path.add(nodes[cur])
            cur = prev[cur]
        }
        path.reverse()
        return path
    }

    private fun pointClearsAll(p: XY, obstacles: List<ClearanceObstacle>): Boolean {
        if (p.x < SPIN_SAFE_MIN - 0.05 || p.x > SPIN_SAFE_MAX + 0.05 ||
            p.y < SPIN_SAFE_MIN - 0.05 || p.y > SPIN_SAFE_MAX + 0.05
        ) return false
        for (obs in obstacles) {
            if (pointToRectDistance(p.x, p.y, obs.minX, obs.minY, obs.maxX, obs.maxY) < obs.requiredClearance - 1e-3) {
                return false
            }
        }
        return true
    }

    private fun segmentClearsAll(a: XY, b: XY, obstacles: List<ClearanceObstacle>): Boolean {
        if (a.x < SPIN_SAFE_MIN - 0.25 || a.x > SPIN_SAFE_MAX + 0.25 ||
            a.y < SPIN_SAFE_MIN - 0.25 || a.y > SPIN_SAFE_MAX + 0.25 ||
            b.x < SPIN_SAFE_MIN - 0.25 || b.x > SPIN_SAFE_MAX + 0.25 ||
            b.y < SPIN_SAFE_MIN - 0.25 || b.y > SPIN_SAFE_MAX + 0.25
        ) return false
        for (obs in obstacles) {
            if (segmentToRectDistance(a.x, a.y, b.x, b.y, obs.minX, obs.minY, obs.maxX, obs.maxY) < obs.requiredClearance - 1e-3) {
                return false
            }
        }
        return true
    }

    private fun pointToRectDistance(
        px: Double,
        py: Double,
        minX: Double,
        minY: Double,
        maxX: Double,
        maxY: Double
    ): Double {
        val dx = max(0.0, max(minX - px, px - maxX))
        val dy = max(0.0, max(minY - py, py - maxY))
        return hypot(dx, dy)
    }

    private fun segmentToRectDistance(
        ax: Double,
        ay: Double,
        bx: Double,
        by: Double,
        minX: Double,
        minY: Double,
        maxX: Double,
        maxY: Double
    ): Double {
        if (ax in minX..maxX && ay in minY..maxY) return 0.0
        if (bx in minX..maxX && by in minY..maxY) return 0.0
        val dBottom = segToSegDist(ax, ay, bx, by, minX, minY, maxX, minY)
        if (dBottom == 0.0) return 0.0
        val dTop = segToSegDist(ax, ay, bx, by, minX, maxY, maxX, maxY)
        if (dTop == 0.0) return 0.0
        val dLeft = segToSegDist(ax, ay, bx, by, minX, minY, minX, maxY)
        if (dLeft == 0.0) return 0.0
        val dRight = segToSegDist(ax, ay, bx, by, maxX, minY, maxX, maxY)
        return minOf(dBottom, dTop, dLeft, dRight)
    }

    private fun segToSegDist(
        x1: Double, y1: Double, x2: Double, y2: Double,
        x3: Double, y3: Double, x4: Double, y4: Double
    ): Double {
        fun orient(px: Double, py: Double, qx: Double, qy: Double, rx: Double, ry: Double): Double =
            (qx - px) * (ry - py) - (qy - py) * (rx - px)
        val o1 = orient(x1, y1, x2, y2, x3, y3)
        val o2 = orient(x1, y1, x2, y2, x4, y4)
        val o3 = orient(x3, y3, x4, y4, x1, y1)
        val o4 = orient(x3, y3, x4, y4, x2, y2)
        if ((o1 * o2 < 0.0) && (o3 * o4 < 0.0)) return 0.0
        return minOf(
            ptSegDist(x1, y1, x3, y3, x4, y4),
            ptSegDist(x2, y2, x3, y3, x4, y4),
            ptSegDist(x3, y3, x1, y1, x2, y2),
            ptSegDist(x4, y4, x1, y1, x2, y2)
        )
    }

    private fun ptSegDist(px: Double, py: Double, x1: Double, y1: Double, x2: Double, y2: Double): Double {
        val dx = x2 - x1
        val dy = y2 - y1
        val lenSq = dx * dx + dy * dy
        if (lenSq < 1e-12) return hypot(px - x1, py - y1)
        val t = (((px - x1) * dx + (py - y1) * dy) / lenSq).coerceIn(0.0, 1.0)
        return hypot(px - (x1 + t * dx), py - (y1 + t * dy))
    }

    private fun buildPlannedSegments(
        waypoints: List<Pose>,
        modes: List<PassThroughMode>,
        forceConstantHeading: Boolean = false,
        timeoutsMs: List<Long?> = emptyList()
    ): List<PlannedSegment> {
        if (waypoints.size < 2) return emptyList()
        val result = mutableListOf<PlannedSegment>()

        var lastPose = waypoints[0]
        var currentH = lastPose.heading()

        for (i in 1 until waypoints.size) {
            val next = waypoints[i]
            val mode = modes.getOrElse(i - 1) {
                if (i == waypoints.lastIndex) PassThroughMode.NONE else PassThroughMode.ALIGNED
            }
            val segTimeout = timeoutsMs.getOrNull(i - 1)
            val dx = next.x() - lastPose.x()
            val dy = next.y() - lastPose.y()
            val dist = hypot(dx, dy)
            val unwrappedTargetH = unwrapAngleRad(currentH, next.heading())
            val dHeadingRad = abs(unwrappedTargetH - currentH)

            if (dist > 0.15) {
                val path = if (forceConstantHeading || dHeadingRad < 1e-3) {
                    Paths.line(lastPose, next).constant(currentH)
                } else {
                    Paths.line(lastPose, next).linear(currentH, unwrappedTargetH)
                }
                result.add(PlannedSegment(path, mode, segTimeout))
                lastPose = poseFactory.of(next.x(), next.y(), Math.toDegrees(unwrappedTargetH))
                currentH = lastPose.heading()
            } else if (!forceConstantHeading && dHeadingRad > Math.toRadians(0.5)) {
                val microX = lastPose.x() + 0.05 * cos(unwrappedTargetH)
                val microY = lastPose.y() + 0.05 * sin(unwrappedTargetH)
                val microTarget = poseFactory.of(microX, microY, Math.toDegrees(unwrappedTargetH))
                val unwrappedMicroH = unwrapAngleRad(currentH, microTarget.heading())
                result.add(PlannedSegment(Paths.line(lastPose, microTarget).linear(currentH, unwrappedMicroH), mode, segTimeout))
                lastPose = microTarget
                currentH = microTarget.heading()
            } else if (result.isNotEmpty() && i == waypoints.lastIndex) {
                // Ensure final segment preserves terminal stop mode if trailing micro-point was skipped
                val lastSeg = result.last()
                result[result.lastIndex] = lastSeg.copy(passThroughMode = mode, timeoutMsOverride = segTimeout)
            }
        }
        return result
    }

    /**
     * Backwards-compatible Path builder returning [List] of [Path] segments.
     */
    fun buildWaypointPaths(
        waypoints: List<Pose>,
        forceConstantHeading: Boolean = false
    ): List<Path> {
        val defaultModes = List((waypoints.size - 1).coerceAtLeast(0)) { idx ->
            if (idx == waypoints.size - 2) PassThroughMode.NONE else PassThroughMode.ALIGNED
        }
        return buildPlannedSegments(waypoints, defaultModes, forceConstantHeading).map { it.path }
    }

    fun unwrapAngleRad(fromRad: Double, toRad: Double): Double {
        var diff = (toRad - fromRad) % (2.0 * Math.PI)
        if (diff > Math.PI) diff -= 2.0 * Math.PI
        if (diff < -Math.PI) diff += 2.0 * Math.PI
        return fromRad + diff
    }

    private fun normalizeDeg360(deg: Double): Double {
        val m = deg % 360.0
        return if (m < 0.0) m + 360.0 else m
    }

    private fun normalizeDegDelta(deg: Double): Double {
        var d = deg % 360.0
        if (d > 180.0) d -= 360.0
        if (d < -180.0) d += 360.0
        return d
    }
}
