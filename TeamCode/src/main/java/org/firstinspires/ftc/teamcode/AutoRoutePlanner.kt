package org.firstinspires.ftc.teamcode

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
 * Unified, obstacle-aware autonomous path planner for the 144" x 144" BIOBUZZ field.
 *
 * Uses the symmetric Highway + Crosswalk + Pocket architecture:
 * - Vertical Highways: West Corridor (X=26.5), Center Tunnel (X=72.0), East Corridor (X=117.5)
 * - Horizontal Crosswalks: South Crosswalk (Y=26.5), North Crosswalk (Y=117.5)
 * - Pocket Entry/Retract: Orthogonal constant-heading slides into/out of Gardens, Flowers,
 *   Start/Shoot walls, and Endgame Park zones, so diagonal bounding boxes never clip walls,
 *   perimeter Flowers, or Submersible Hive Legs (X=48, X=96, Y=48..96).
 */
object AutoRoutePlanner {

    private val poseFactory = PoseFactory.degrees()

    const val WEST_CORRIDOR_X = BioBuzzFieldGeometry.WEST_CORRIDOR_X
    const val CENTER_TUNNEL_X = BioBuzzFieldGeometry.CENTER_TUNNEL_X
    const val EAST_CORRIDOR_X = BioBuzzFieldGeometry.EAST_CORRIDOR_X
    const val SOUTH_CROSSWALK_Y = BioBuzzFieldGeometry.SOUTH_CROSSWALK_Y
    const val NORTH_CROSSWALK_Y = BioBuzzFieldGeometry.NORTH_CROSSWALK_Y

    // Garden pickup poses:
    // - Seated physical pose: robot perimeter flush against BOTH corner walls!
    //   Chassis is 17.5" wide (halfWidth = 8.75") x 17.0" long (halfLength = 8.50"):
    //   Red Garden (270°): right side hits x = 0 (center X = 8.75"), front intake hits y = 0 (center Y = 8.50")
    //   Blue Garden (90°): right side hits x = 144 (center X = 135.25"), front intake hits y = 144 (center Y = 135.50")
    // - Plunge PID target pose: 0.75" cushion off both walls so PedroAlgorithm hits < 0.50" cleanly at speed
    //   without wall-stall crawling, followed immediately by open-loop wall-seat push into the flush corner.
    val RED_GARDEN_POSE: Pose = poseFactory.of(8.75, 8.50, 270.0)
    val BLUE_GARDEN_POSE: Pose = poseFactory.of(135.25, 135.50, 90.0)
    val RED_GARDEN_PLUNGE_POSE: Pose = poseFactory.of(9.50, 9.25, 270.0)
    val BLUE_GARDEN_PLUNGE_POSE: Pose = poseFactory.of(134.50, 134.75, 90.0)

    // Spin-safe Garden crosswalk staging X (+4.80" 360° diagonal clearance from X=0 / X=144 walls):
    // Lengthens the approach/return straightaway to Angled Shoot by +9.5" so rotations finish while moving.
    const val RED_GARDEN_STAGING_X = 17.0
    const val BLUE_GARDEN_STAGING_X = 127.0

    // Flower approach (staging) and scoop poses:
    // Approach sits on the adjacent Highway/Crosswalk (>12" clearance for 360° rotation).
    // Chassis half-length (8.5") + lowered front scoop (+3.0") = 11.5" ahead of robot center.
    // Scoop advances 15.0" straight at constant heading to 11.5" from the perimeter wall (132.5" / 11.5")
    // so the +3.0" scoop passes through the Flower's floor gap and hits the wall flush (0.00").
    val FLOWER_1_APPROACH: Pose = poseFactory.of(46.8, NORTH_CROSSWALK_Y, 90.0)   // RED_PARK_SIDE (Top Wall Y=144)
    val FLOWER_1_SCOOP: Pose = poseFactory.of(46.8, 132.50, 90.0)

    val FLOWER_2_APPROACH: Pose = poseFactory.of(EAST_CORRIDOR_X, 94.8, 0.0)      // BLUE_GARDEN_SIDE (Right Wall X=144)
    val FLOWER_2_SCOOP: Pose = poseFactory.of(132.50, 94.8, 0.0)

    val FLOWER_3_APPROACH: Pose = poseFactory.of(94.5, SOUTH_CROSSWALK_Y, 270.0)  // BLUE_PARK_SIDE (Bottom Wall Y=0)
    val FLOWER_3_SCOOP: Pose = poseFactory.of(94.5, 11.50, 270.0)

    val FLOWER_4_APPROACH: Pose = poseFactory.of(WEST_CORRIDOR_X, 47.0, 180.0)    // RED_GARDEN_SIDE (Left Wall X=0)
    val FLOWER_4_SCOOP: Pose = poseFactory.of(11.50, 47.0, 180.0)

    const val RED_PARK_BYPASS_X = BioBuzzFieldGeometry.RED_PARK_BYPASS_X
    const val BLUE_PARK_BYPASS_X = BioBuzzFieldGeometry.BLUE_PARK_BYPASS_X

    // Park Poses (Option B — 7.0" X x 5.0" Y = 35.0 sq in coverage, 7.0" buffer from opposite half):
    // Red Park is ONLY the left horizontal half of Tile 25: X in [0.0, 12.0], Y in [96.0, 120.0] (midline Y=108.0).
    // Blue Park is ONLY the right horizontal half of Tile 12: X in [132.0, 144.0], Y in [24.0, 48.0] (midline Y=36.0).
    // With a 17.5" wide (half = 8.75") x 17.0" long (half = 8.50") chassis:
    // - Places a solid 7.00" (X) x 5.00" (Y) = 35.0 sq in footprint over our outer park corner (5.00" off outer wall)
    //   so real-world wheel slip or odometry drift never misses the park zone.
    // - Stops 7.00" short of the opposite-half midline (and clears even a full 18" partner tucked inside the opposite end).
    val RED_PARK_BOTTOM: Pose = poseFactory.of(13.75, 92.50, 90.0)    // X=[5.00..22.50], Y=[84.00..101.00] -> 7"x5" in [0..12, 96..108]
    val RED_PARK_TOP: Pose = poseFactory.of(13.75, 123.50, 90.0)      // X=[5.00..22.50], Y=[115.00..132.00] -> 7"x5" in [0..12, 108..120]
    val BLUE_PARK_BOTTOM: Pose = poseFactory.of(130.25, 20.50, 270.0) // X=[121.50..139.00], Y=[12.00..29.00] -> 7"x5" in [132..144, 24..36]
    val BLUE_PARK_TOP: Pose = poseFactory.of(130.25, 51.50, 270.0)    // X=[121.50..139.00], Y=[43.00..60.00] -> 7"x5" in [132..144, 36..48]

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
            if (alliance == AllianceColor.BLUE) poseFactory.of(BLUE_GARDEN_STAGING_X, NORTH_CROSSWALK_Y, 90.0)
            else poseFactory.of(RED_GARDEN_STAGING_X, SOUTH_CROSSWALK_Y, 270.0)
        }
        PickupTarget.RED_PARK_SIDE -> FLOWER_1_APPROACH
        PickupTarget.BLUE_GARDEN_SIDE -> FLOWER_2_APPROACH
        PickupTarget.BLUE_PARK_SIDE -> FLOWER_3_APPROACH
        PickupTarget.RED_GARDEN_SIDE -> FLOWER_4_APPROACH
        PickupTarget.NONE -> poseFactory.of(CENTER_TUNNEL_X, SOUTH_CROSSWALK_Y, 90.0)
    }

    fun getGardenCornerPose(alliance: AllianceColor): Pose =
        if (alliance == AllianceColor.BLUE) BLUE_GARDEN_POSE else RED_GARDEN_POSE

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
     * Pulls straight off the perimeter wall at orthogonal heading FIRST before any angled rotation,
     * preventing rear bumper corners from kicking the starting wall.
     */
    fun planStartToFirstShoot(
        startPose: Pose,
        shootPose: Pose
    ): List<Path> {
        val waypoints = mutableListOf<Pose>()
        waypoints.add(startPose)
        val startDeg = Math.toDegrees(startPose.heading())
        val shootDeg = Math.toDegrees(shootPose.heading())
        if (hypot(shootPose.x() - startPose.x(), shootPose.y() - startPose.y()) > 0.2) {
            waypoints.add(poseFactory.of(shootPose.x(), shootPose.y(), startDeg))
        }
        if (abs(normalizeDegDelta(shootDeg - startDeg)) > 0.5) {
            waypoints.add(shootPose)
        }
        return buildWaypointPaths(waypoints)
    }

    /**
     * Plans a guaranteed obstacle-safe transit from any live [fromPose] to a pickup target
     * (Garden corner or Flower 1..4 approach pose).
     */
    fun planToPickup(
        fromPose: Pose,
        alliance: AllianceColor,
        target: PickupTarget,
        route: TraverseRoute
    ): List<Path> {
        if (target == PickupTarget.NONE) return emptyList()
        val staging = getPickupStagingPose(alliance, target)
        val waypoints = buildHighwayTransitWaypoints(fromPose, staging, alliance, route)

        if (target == PickupTarget.GARDEN) {
            val corner = getGardenCornerPose(alliance)
            val plunge = getGardenPlungePose(alliance)
            val cornerDeg = Math.toDegrees(corner.heading())
            // Align 1.0" clear of the side wall at the crosswalk so the front intake sweeps straight down
            // over all 4 Pollen balls without side-pushing them, then hit the 0.75"-cushioned plunge target
            // cleanly before the 450ms open-loop wall-seat push seats flush into (x=0,y=0)/(x=144,y=144).
            val preWallX = if (alliance == AllianceColor.BLUE) corner.x() - 1.0 else corner.x() + 1.0
            val prev = if (waypoints.size >= 2) waypoints[waypoints.size - 2] else null
            val last = waypoints.last()
            val collinearHorizontal = prev != null &&
                abs(prev.y() - staging.y()) < 0.2 &&
                abs(last.y() - staging.y()) < 0.2 &&
                (last.x() - prev.x()) * (preWallX - last.x()) > 0.0 &&
                abs(normalizeDegDelta(Math.toDegrees(prev.heading()) - cornerDeg)) < 0.5 &&
                abs(normalizeDegDelta(Math.toDegrees(last.heading()) - cornerDeg)) < 0.5
            if (collinearHorizontal) {
                waypoints[waypoints.lastIndex] = poseFactory.of(preWallX, staging.y(), cornerDeg)
            } else {
                waypoints.add(poseFactory.of(preWallX, staging.y(), cornerDeg))
            }
            waypoints.add(plunge)
        }
        return buildWaypointPaths(waypoints)
    }

    /**
     * Straight constant-heading 12.5" scoop advance into the Flower's Pollen retrieval opening.
     */
    fun planFlowerScoopIn(fromPose: Pose, target: PickupTarget): List<Path> {
        val scoop = getFlowerScoopPose(targetToFlowerNum(target))
        return buildWaypointPaths(
            listOf(
                fromPose,
                poseFactory.of(scoop.x(), scoop.y(), Math.toDegrees(scoop.heading()))
            ),
            forceConstantHeading = true
        )
    }

    /**
     * Straight constant-heading 12.5" reverse out of the Flower back to the safe staging pose.
     */
    fun planFlowerBackOut(fromPose: Pose, target: PickupTarget): List<Path> {
        val approach = getFlowerApproachPose(targetToFlowerNum(target))
        return buildWaypointPaths(
            listOf(
                fromPose,
                poseFactory.of(approach.x(), approach.y(), Math.toDegrees(approach.heading()))
            ),
            forceConstantHeading = true
        )
    }

    /**
     * Plans a guaranteed obstacle-safe transit from any pickup location (Garden or Flower)
     * or failed-tag shoot pose to [targetShootPose].
     */
    fun planToShoot(
        fromPose: Pose,
        alliance: AllianceColor,
        route: TraverseRoute,
        targetShootPose: Pose
    ): List<Path> {
        val isAud = targetShootPose.y() < 72.0
        val orthoShootDeg = if (isAud) 90.0 else 270.0
        val crosswalkY = if (isAud) SOUTH_CROSSWALK_Y else NORTH_CROSSWALK_Y
        val finalDeg = Math.toDegrees(targetShootPose.heading())

        // Angled shoot poses sit at Y=24.0 / Y=120.0 (24" off the wall, > +3.0" 360° clearance),
        // so transit directly into targetShootPose without overshooting to 90°/270° and turning back!
        if (abs(targetShootPose.y() - crosswalkY) <= 3.0) {
            val waypoints = buildHighwayTransitWaypoints(fromPose, targetShootPose, alliance, route)
            return buildWaypointPaths(waypoints)
        }

        // Arrive at crosswalk directly above/below shoot X at orthogonal heading first
        val shootStaging = poseFactory.of(targetShootPose.x(), crosswalkY, orthoShootDeg)
        val waypoints = buildHighwayTransitWaypoints(fromPose, shootStaging, alliance, route)

        // Step into final shoot Y while keeping orthogonal heading, then rotate in place if needed
        waypoints.add(poseFactory.of(targetShootPose.x(), targetShootPose.y(), orthoShootDeg))
        if (abs(normalizeDegDelta(finalDeg - orthoShootDeg)) > 0.5) {
            waypoints.add(targetShootPose)
        }
        return buildWaypointPaths(waypoints)
    }

    private fun buildParkWaypoints(
        fromPose: Pose,
        alliance: AllianceColor,
        parkTarget: ParkTarget,
        parkRoute: TraverseRoute
    ): List<Pose> {
        if (parkTarget == ParkTarget.NONE) return emptyList()
        val parkPose = getParkPose(alliance, parkTarget)
        val parkBypassX = if (alliance == AllianceColor.BLUE) BLUE_PARK_BYPASS_X else RED_PARK_BYPASS_X
        val parkOrthoDeg = normalizeDeg360(Math.toDegrees(parkPose.heading()))
        val stagingY = parkPose.y().coerceIn(SOUTH_CROSSWALK_Y, NORTH_CROSSWALK_Y)
        val parkStaging = poseFactory.of(parkBypassX, stagingY, parkOrthoDeg)

        val waypoints = buildHighwayTransitWaypoints(
            fromPose = fromPose,
            destStaging = parkStaging,
            alliance = alliance,
            route = parkRoute,
            corridorXOverride = parkBypassX
        )

        // Step vertically along the wide park-bypass lane (X=31.5 / X=112.5) to exact park Y first
        // (merging into a single straightaway if already traveling collinearly along parkBypassX),
        // then slide horizontally into the outer corner of the chosen park half!
        if (abs(parkPose.y() - stagingY) > 0.25) {
            val prev = if (waypoints.size >= 2) waypoints[waypoints.size - 2] else null
            val last = waypoints.last()
            val sameVerticalCollinear = prev != null &&
                abs(prev.x() - parkBypassX) < 0.2 &&
                abs(last.x() - parkBypassX) < 0.2 &&
                (last.y() - prev.y()) * (parkPose.y() - last.y()) > 0.0 &&
                abs(normalizeDegDelta(Math.toDegrees(last.heading()) - parkOrthoDeg)) < 0.5
            if (sameVerticalCollinear) {
                waypoints[waypoints.lastIndex] = poseFactory.of(parkBypassX, parkPose.y(), parkOrthoDeg)
            } else {
                waypoints.add(poseFactory.of(parkBypassX, parkPose.y(), parkOrthoDeg))
            }
        }
        waypoints.add(parkPose)
        return waypoints
    }

    /**
     * Plans an obstacle-safe Endgame or 26.5s Emergency Preemption Park path from ANY live pose
     * on the 144" x 144" field (including mid-tunnel, mid-corridor, Garden corner, or Flower scoop).
     * Bypasses any partner robot parked on the opposite half along X=31.5" (Red) / X=112.5" (Blue)
     * before sliding horizontally into the outer corner of the selected half.
     */
    fun planSafePark(
        fromPose: Pose,
        alliance: AllianceColor,
        parkTarget: ParkTarget,
        parkRoute: TraverseRoute = TraverseRoute.CORRIDOR
    ): List<Path> {
        val waypoints = buildParkWaypoints(fromPose, alliance, parkTarget, parkRoute)
        return buildWaypointPaths(waypoints)
    }

    /**
     * Estimates conservative closed-loop travel time (ms) required to reach [parkTarget] safely
     * from [fromPose] via [parkRoute], so long cross-field emergency parks initiate early enough
     * to beat the 30.0s autonomous buzzer while nearby parks keep working up to 26.5s.
     */
    fun estimateSafeParkTimeMs(
        fromPose: Pose,
        alliance: AllianceColor,
        parkTarget: ParkTarget,
        parkRoute: TraverseRoute,
        scooperDown: Boolean = false
    ): Long {
        if (parkTarget == ParkTarget.NONE) return 0L
        val wps = buildParkWaypoints(fromPose, alliance, parkTarget, parkRoute)

        var dist = 0.0
        var segments = 0
        for (i in 1 until wps.size) {
            val segLen = hypot(wps[i].x() - wps[i - 1].x(), wps[i].y() - wps[i - 1].y())
            if (segLen > 0.2) {
                dist += segLen
                segments++
            }
        }
        val travelMs = (dist * 24.0).toLong() + segments * 460L + (if (scooperDown) 600L else 0L) + 450L
        return travelMs.coerceIn(3_500L, if (scooperDown) 7_200L else 6_900L)
    }

    /**
     * Core Highway + Crosswalk + Pocket waypoint synthesizer.
     *
     * Guarantees:
     * 1. Retracts out of any tight wall/flower/garden pocket at CONSTANT current heading BEFORE turning.
     * 2. Rotates concurrently to [destStaging] heading along the longest spin-safe Highway/Crosswalk
     *    segment (where minimum 360° circumcircle clearance to all walls, Flowers, and Hive legs is >= +3.30"),
     *    eliminating 2-second stationary spins.
     * 3. Never crosses Hive Legs (X=48 or X=96) while Y is in [35.5, 108.5].
     * 4. Uses requested [route] (CORRIDOR vs CENTER) for cross-field North/South travel.
     */
    private fun buildHighwayTransitWaypoints(
        fromPose: Pose,
        destStaging: Pose,
        alliance: AllianceColor,
        route: TraverseRoute,
        corridorXOverride: Double? = null
    ): MutableList<Pose> {
        val pts = mutableListOf<Pose>()
        pts.add(fromPose)

        var cx = fromPose.x()
        var cy = fromPose.y()
        var chDeg = normalizeDeg360(Math.toDegrees(fromPose.heading()))

        fun addConstantHeadingPt(nx: Double, ny: Double) {
            if (hypot(nx - cx, ny - cy) > 0.25) {
                cx = nx
                cy = ny
                pts.add(poseFactory.of(cx, cy, chDeg))
            }
        }

        // 1. Escape tight corners & perimeter pockets at CONSTANT current heading onto spin-safe staging:
        //    From Garden corners, glide diagonally in ONE smooth constant-heading move directly to
        //    (15.5, 26.5) / (128.5, 117.5) (+3.30" 360° wall clearance) so return rotation starts 11" earlier!
        if (cx < 20.0 && cy < 20.0) {
            addConstantHeadingPt(cx.coerceAtLeast(RED_GARDEN_STAGING_X), SOUTH_CROSSWALK_Y)
        } else if (cx > 124.0 && cy > 124.0) {
            addConstantHeadingPt(cx.coerceAtMost(BLUE_GARDEN_STAGING_X), NORTH_CROSSWALK_Y)
        } else {
            if (cy < 22.5) {
                addConstantHeadingPt(cx, SOUTH_CROSSWALK_Y)
            } else if (cy > 121.5) {
                addConstantHeadingPt(cx, NORTH_CROSSWALK_Y)
            }
            if (cx < WEST_CORRIDOR_X - 0.5) {
                addConstantHeadingPt(WEST_CORRIDOR_X, cy)
            } else if (cx > EAST_CORRIDOR_X + 0.5) {
                addConstantHeadingPt(EAST_CORRIDOR_X, cy)
            }
        }

        // 2. If preempted inside Hive-leg Y band [34.0, 110.0] near X=48 or X=96,
        //    slide vertically at constant heading to nearest crosswalk BEFORE any rotation!
        val nearHiveLegForSpin = cy in 34.0..110.0 && (abs(cx - 48.0) < 13.5 || abs(cx - 96.0) < 13.5)
        if (nearHiveLegForSpin) {
            val escapeY = if (cy >= 72.0) NORTH_CROSSWALK_Y else SOUTH_CROSSWALK_Y
            addConstantHeadingPt(cx, escapeY)
        }

        // 3. Collect spin-safe Highway/Crosswalk XY waypoints from (cx, cy) to (dx, dy)
        val safeXY = mutableListOf<Pair<Double, Double>>()
        fun addSafeXY(nx: Double, ny: Double) {
            if (hypot(nx - cx, ny - cy) > 0.4) {
                // Merge collinear consecutive segments going in the same direction
                if (safeXY.isNotEmpty()) {
                    val prevX = if (safeXY.size >= 2) safeXY[safeXY.size - 2].first else pts.last().x()
                    val prevY = if (safeXY.size >= 2) safeXY[safeXY.size - 2].second else pts.last().y()
                    val sameVertical = abs(prevX - cx) < 0.2 && abs(cx - nx) < 0.2 && (cy - prevY) * (ny - cy) >= 0.0
                    val sameHorizontal = abs(prevY - cy) < 0.2 && abs(cy - ny) < 0.2 && (cx - prevX) * (nx - cx) >= 0.0
                    if (sameVertical || sameHorizontal) {
                        safeXY[safeXY.lastIndex] = Pair(nx, ny)
                        cx = nx
                        cy = ny
                        return
                    }
                }
                cx = nx
                cy = ny
                safeXY.add(Pair(cx, cy))
            }
        }

        val highwayX = if (route == TraverseRoute.CENTER) {
            CENTER_TUNNEL_X
        } else {
            corridorXOverride ?: getRouteX(alliance, route)
        }
        val dx = destStaging.x()
        val dy = destStaging.y()
        val destDeg = normalizeDeg360(Math.toDegrees(destStaging.heading()))

        fun crossesHiveLegAtY(x1: Double, x2: Double, y: Double): Boolean {
            if (y !in 35.5..108.5) return false
            val lo = min(x1, x2) - 9.75
            val hi = max(x1, x2) + 9.75
            val hitsLeft = lo <= 49.0 && hi >= 47.0
            val hitsRight = lo <= 97.0 && hi >= 95.0
            return hitsLeft || hitsRight
        }

        fun laneXFor(x: Double): Double = when {
            x < 47.0 -> corridorXOverride?.takeIf { alliance == AllianceColor.RED } ?: WEST_CORRIDOR_X
            x > 97.0 -> corridorXOverride?.takeIf { alliance == AllianceColor.BLUE } ?: EAST_CORRIDOR_X
            else -> CENTER_TUNNEL_X
        }

        val needHighway = abs(cy - dy) > 4.0 || crossesHiveLegAtY(cx, dx, cy)

        if (needHighway) {
            if (crossesHiveLegAtY(cx, highwayX, cy)) {
                val safeLaneX = laneXFor(cx)
                if (abs(cx - safeLaneX) > 0.5) {
                    addSafeXY(safeLaneX, cy)
                }
                val entryCrosswalkY = chooseBestCrosswalk(cy, dy)
                addSafeXY(cx, entryCrosswalkY)
            }
            val stillNeedVertical = abs(cy - dy) > 0.5 || crossesHiveLegAtY(cx, dx, cy)
            if (stillNeedVertical && abs(cx - highwayX) > 0.5) {
                addSafeXY(highwayX, cy)
            }

            if (abs(cy - dy) > 0.5 || crossesHiveLegAtY(cx, dx, dy)) {
                if (crossesHiveLegAtY(cx, dx, dy)) {
                    val exitCrosswalkY = if (dy >= 72.0) NORTH_CROSSWALK_Y else SOUTH_CROSSWALK_Y
                    if (abs(cy - exitCrosswalkY) > 0.5) {
                        addSafeXY(cx, exitCrosswalkY)
                    }
                    val destLaneX = laneXFor(dx)
                    if (abs(cx - destLaneX) > 0.5) {
                        addSafeXY(destLaneX, cy)
                    }
                    if (abs(cy - dy) > 0.5) {
                        addSafeXY(cx, dy)
                    }
                } else if (abs(cy - dy) > 0.5) {
                    addSafeXY(cx, dy)
                }
            }
            if (abs(cx - dx) > 0.5) {
                addSafeXY(dx, cy)
            }
            if (abs(cy - dy) > 0.5) {
                addSafeXY(cx, dy)
            }
        } else {
            addSafeXY(dx, dy)
        }

        // 4. Assign smooth holonomic rotation (chDeg -> destDeg) onto the longest spin-safe segment
        //    so rotation happens concurrently with translation with zero extra turn stop!
        var longestIdx = -1
        var longestLen = 0.0
        var prevX = pts.last().x()
        var prevY = pts.last().y()
        for (i in safeXY.indices) {
            val len = hypot(safeXY[i].first - prevX, safeXY[i].second - prevY)
            if (len > longestLen) {
                longestLen = len
                longestIdx = i
            }
            prevX = safeXY[i].first
            prevY = safeXY[i].second
        }

        for (i in safeXY.indices) {
            if (i == longestIdx && longestLen >= 5.5) {
                chDeg = destDeg
            }
            pts.add(poseFactory.of(safeXY[i].first, safeXY[i].second, chDeg))
        }

        // 5. If all safe segments were < 8.0" (or already at staging), finish heading rotation in place
        if (abs(normalizeDegDelta(destDeg - chDeg)) > 0.5) {
            chDeg = destDeg
            pts.add(poseFactory.of(dx, dy, destDeg))
        }

        return pts
    }

    private fun chooseBestCrosswalk(currY: Double, destY: Double): Double {
        val viaNorth = abs(currY - NORTH_CROSSWALK_Y) + abs(NORTH_CROSSWALK_Y - destY)
        val viaSouth = abs(currY - SOUTH_CROSSWALK_Y) + abs(SOUTH_CROSSWALK_Y - destY)
        return if (viaNorth <= viaSouth) NORTH_CROSSWALK_Y else SOUTH_CROSSWALK_Y
    }

    /**
     * Converts a sequence of Poses into Pedro Pathing [Path] segments WITHOUT ever dropping
     * pure in-place rotations, and always unwrapping linear heading interpolation along the
     * shortest angular arc (-180°..+180°).
     */
    fun buildWaypointPaths(
        waypoints: List<Pose>,
        forceConstantHeading: Boolean = false
    ): List<Path> {
        if (waypoints.size < 2) return emptyList()
        val result = mutableListOf<Path>()

        var lastPose = waypoints[0]
        var currentH = lastPose.heading()

        for (i in 1 until waypoints.size) {
            val next = waypoints[i]
            val dx = next.x() - lastPose.x()
            val dy = next.y() - lastPose.y()
            val dist = hypot(dx, dy)
            val unwrappedTargetH = unwrapAngleRad(currentH, next.heading())
            val dHeadingRad = abs(unwrappedTargetH - currentH)

            if (dist > 0.15) {
                if (forceConstantHeading || dHeadingRad < 1e-3) {
                    result.add(Paths.line(lastPose, next).constant(currentH))
                } else {
                    result.add(Paths.line(lastPose, next).linear(currentH, unwrappedTargetH))
                }
                lastPose = poseFactory.of(next.x(), next.y(), Math.toDegrees(unwrappedTargetH))
                currentH = lastPose.heading()
            } else if (!forceConstantHeading && dHeadingRad > Math.toRadians(0.5)) {
                // Pure in-place rotation: use a 0.05" micro-segment so Pedro Pathing's Bezier
                // curve stays non-degenerate while PedroAlgorithm holds X/Y steady and turns in place.
                val microX = lastPose.x() + 0.05 * cos(unwrappedTargetH)
                val microY = lastPose.y() + 0.05 * sin(unwrappedTargetH)
                val microTarget = poseFactory.of(microX, microY, Math.toDegrees(unwrappedTargetH))
                val unwrappedMicroH = unwrapAngleRad(currentH, microTarget.heading())
                result.add(Paths.line(lastPose, microTarget).linear(currentH, unwrappedMicroH))
                lastPose = microTarget
                currentH = microTarget.heading()
            }
        }
        return result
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
