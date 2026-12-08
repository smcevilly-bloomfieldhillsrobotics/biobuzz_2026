package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import java.util.Locale
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.min
import kotlin.math.sin

/**
 * Authoritative 144" x 144" FTC BIOBUZZ Field & Robot Physical Envelope Model.
 *
 * Used identically by path planning, safety validation, and closed-loop simulation so that
 * clearances, obstacle footprints, and robot bounding polygons never diverge.
 */
object BioBuzzFieldGeometry {

    const val FIELD_SIZE_INCHES = 144.0
    const val TILE_SIZE_INCHES = 24.0

    // Physical Robot Footprint (matches PedroConstants & physical chassis measurements)
    val ROBOT_WIDTH_INCHES: Double get() = PedroConstants.ROBOT_WIDTH_INCHES   // 17.5" lateral (half = 8.75")
    val ROBOT_LENGTH_INCHES: Double get() = PedroConstants.ROBOT_LENGTH_INCHES // 17.0" longitudinal (half = 8.5")
    const val SCOOPER_EXTENSION_INCHES = 4.0 // Reaches +4.0" past front bumper (12.5" from center) flush to wall
    const val SCOOPER_WIDTH_INCHES = 6.0

    val HALF_WIDTH: Double get() = ROBOT_WIDTH_INCHES / 2.0
    val HALF_LENGTH: Double get() = ROBOT_LENGTH_INCHES / 2.0
    val DIAGONAL_RADIUS: Double get() = hypot(HALF_LENGTH, HALF_WIDTH) // ~12.20"

    // Safe Highway Coordinates (midpoints of obstacle-free corridors & crosswalks)
    const val WEST_CORRIDOR_X = 26.5   // Midpoint between Left Flower (X=5.0) and Left Hive Leg (X=48.0)
    const val CENTER_TUNNEL_X = 72.0   // Midpoint between Left Hive Leg (X=48.0) and Right Hive Leg (X=96.0)
    const val EAST_CORRIDOR_X = 117.5  // Midpoint between Right Hive Leg (X=96.0) and Right Flower (X=139.0)
    const val SOUTH_CROSSWALK_Y = 26.5 // Midpoint between Bottom Flower (Y=5.0) and Hive Legs (Y=48.0)
    const val NORTH_CROSSWALK_Y = 117.5 // Midpoint between Hive Legs (Y=96.0) and Top Flower (Y=139.0)

    // Wide Park-Bypass Corridor Coordinates: keeps chassis 12.25" outside the 12" park boundary
    // (and +6.25" clear of an 18" partner robot overhanging the opposite park half) while staying
    // +5.25" clear of the Hive Legs at X=47 / X=97.
    const val RED_PARK_BYPASS_X = 33.0
    const val BLUE_PARK_BYPASS_X = 111.0

    data class ParkZone(
        val alliance: AllianceColor,
        val minX: Double,
        val minY: Double,
        val maxX: Double,
        val maxY: Double
    ) {
        val midY: Double get() = 0.5 * (minY + maxY)
        val widthInches: Double get() = maxX - minX
        val heightInches: Double get() = maxY - minY
        val areaSqInches: Double get() = widthInches * heightInches
    }

    // Park Zones are half of a 24" tile horizontally (12" wide against the outer perimeter wall)
    // by 1 full tile vertically (24" tall):
    // - Red Park (Tile 25 Left Half): X in [0.0, 12.0], Y in [96.0, 120.0] (midline Y = 108.0)
    // - Blue Park (Tile 12 Right Half): X in [132.0, 144.0], Y in [24.0, 48.0] (midline Y = 36.0)
    val RED_PARK_ZONE = ParkZone(AllianceColor.RED, minX = 0.0, minY = 96.0, maxX = 12.0, maxY = 120.0)
    val BLUE_PARK_ZONE = ParkZone(AllianceColor.BLUE, minX = 132.0, minY = 24.0, maxX = 144.0, maxY = 48.0)

    fun getParkZone(alliance: AllianceColor): ParkZone =
        if (alliance == AllianceColor.BLUE) BLUE_PARK_ZONE else RED_PARK_ZONE

    data class ParkPlacementReport(
        val overlapXInches: Double,
        val overlapYInches: Double,
        val overlapAreaSqInches: Double,
        val oppositeHalfOverlapYInches: Double,
        val oppositeHalfMarginYInches: Double,
        val oppositePartnerClearanceYInches: Double
    ) {
        val isInsidePark: Boolean get() = overlapXInches >= 4.0 && overlapYInches >= 3.0
        val avoidsOppositeHalf: Boolean get() = oppositeHalfOverlapYInches <= 0.0 && oppositeHalfMarginYInches >= 5.0
    }

    data class Point(val x: Double, val y: Double)

    data class RectObstacle(
        val name: String,
        val minX: Double,
        val minY: Double,
        val maxX: Double,
        val maxY: Double,
        val kind: ObstacleKind,
        val flowerTarget: PickupTarget? = null
    ) {
        fun toPolygon(): List<Point> = listOf(
            Point(minX, minY),
            Point(maxX, minY),
            Point(maxX, maxY),
            Point(minX, maxY)
        )
    }

    enum class ObstacleKind {
        HIVE_LEG,
        FLOWER
    }

    // Submersible / Hive vertical support legs on the floor (2" wide frames at X=48 and X=96, Y=48..96)
    val HIVE_LEGS = listOf(
        RectObstacle("Left Hive Leg (X=48)", 47.0, 48.0, 49.0, 96.0, ObstacleKind.HIVE_LEG),
        RectObstacle("Right Hive Leg (X=96)", 95.0, 48.0, 97.0, 96.0, ObstacleKind.HIVE_LEG)
    )

    // Four perimeter wall Flower assemblies (6.0" width along wall x 5.0" length into field,
    // centered on respective tile seams at X/Y = 48.0" and 96.0"):
    // Pre-loaded with 4 Yellow Pollen balls each; bottom Retrieval Opening is 3.57" deep.
    val FLOWERS = listOf(
        RectObstacle(
            name = "Flower 1 (Top / Red Park Side)",
            minX = 45.0, minY = 139.0, maxX = 51.0, maxY = 144.0,
            kind = ObstacleKind.FLOWER, flowerTarget = PickupTarget.RED_PARK_SIDE
        ),
        RectObstacle(
            name = "Flower 2 (Right / Blue Garden Side)",
            minX = 139.0, minY = 93.0, maxX = 144.0, maxY = 99.0,
            kind = ObstacleKind.FLOWER, flowerTarget = PickupTarget.BLUE_GARDEN_SIDE
        ),
        RectObstacle(
            name = "Flower 3 (Bottom / Blue Park Side)",
            minX = 93.0, minY = 0.0, maxX = 99.0, maxY = 5.0,
            kind = ObstacleKind.FLOWER, flowerTarget = PickupTarget.BLUE_PARK_SIDE
        ),
        RectObstacle(
            name = "Flower 4 (Left / Red Garden Side)",
            minX = 0.0, minY = 45.0, maxX = 5.0, maxY = 51.0,
            kind = ObstacleKind.FLOWER, flowerTarget = PickupTarget.RED_GARDEN_SIDE
        )
    )

    data class ClearanceReport(
        val wallClearanceInches: Double,
        val hiveLegClearanceInches: Double,
        val flowerClearanceInches: Double,
        val collisionDescriptions: List<String>
    ) {
        val hasCollision: Boolean get() = collisionDescriptions.isNotEmpty()
        val minClearanceInches: Double
            get() = minOf(wallClearanceInches, hiveLegClearanceInches, flowerClearanceInches)
    }

    /**
     * Returns the 4 corners [FL, FR, BR, BL] of the robot chassis in field inches.
     * Heading 0 rad = +X (East), 90 deg = +Y (North), CCW positive.
     */
    fun getChassisCorners(x: Double, y: Double, headingRad: Double): List<Point> {
        val c = cos(headingRad)
        val s = sin(headingRad)
        val hl = HALF_LENGTH
        val hw = HALF_WIDTH
        fun tf(fwd: Double, left: Double) = Point(
            x + fwd * c - left * s,
            y + fwd * s + left * c
        )
        return listOf(
            tf(hl, hw),   // Front-Left
            tf(hl, -hw),  // Front-Right
            tf(-hl, -hw), // Back-Right
            tf(-hl, hw)   // Back-Left
        )
    }

    /**
     * Returns the 4 corners of the front scooper extension when deployed.
     */
    fun getScooperCorners(x: Double, y: Double, headingRad: Double): List<Point> {
        val c = cos(headingRad)
        val s = sin(headingRad)
        val hl = HALF_LENGTH
        val sw = SCOOPER_WIDTH_INCHES / 2.0
        val ext = hl + SCOOPER_EXTENSION_INCHES
        fun tf(fwd: Double, left: Double) = Point(
            x + fwd * c - left * s,
            y + fwd * s + left * c
        )
        return listOf(
            tf(ext, sw),
            tf(ext, -sw),
            tf(hl, -sw),
            tf(hl, sw)
        )
    }

    /**
     * Evaluates exact signed/unsigned clearances of the robot chassis (and deployed scooper)
     * against all walls, submersible Hive legs, and perimeter Flowers.
     *
     * Note: When [scooperDown] is true and [activeFlowerTarget] matches a Flower, the scooper
     * polygon is expected to reach up to 3.57" into that Flower's bottom Retrieval Opening
     * while the rigid chassis body must still remain outside the Flower ring.
     */
    fun evaluateClearance(
        x: Double,
        y: Double,
        headingRad: Double,
        scooperDown: Boolean = false,
        activeFlowerTarget: PickupTarget? = null,
        wallToleranceInches: Double = 0.05
    ): ClearanceReport {
        val chassis = getChassisCorners(x, y, headingRad)
        val scooper = if (scooperDown) getScooperCorners(x, y, headingRad) else emptyList()
        val allPts = chassis + scooper

        val collisions = mutableListOf<String>()

        // 1. Field Perimeter Walls [0, 144] x [0, 144]
        var minWall = Double.POSITIVE_INFINITY
        for (p in allPts) {
            val dLeft = p.x
            val dRight = FIELD_SIZE_INCHES - p.x
            val dBottom = p.y
            val dTop = FIELD_SIZE_INCHES - p.y
            val d = minOf(dLeft, dRight, dBottom, dTop)
            if (d < minWall) minWall = d
        }
        if (minWall < -wallToleranceInches) {
            collisions.add("Wall penetration (${String.format(Locale.US, "%.2f", -minWall)}\")")
        }

        // 2. Submersible Hive Legs
        var minHive = Double.POSITIVE_INFINITY
        for (leg in HIVE_LEGS) {
            val poly = leg.toPolygon()
            val dChassis = polygonDistance(chassis, poly)
            val dScooper = if (scooper.isNotEmpty()) polygonDistance(scooper, poly) else Double.POSITIVE_INFINITY
            val d = min(dChassis, dScooper)
            if (d < minHive) minHive = d
            if (d <= 0.01) {
                collisions.add("Collision with ${leg.name}")
            }
        }

        // 3. Perimeter Wall Flowers
        // When actively scooping the target Flower at orthogonal alignment, the Flower's 3.57" deep
        // floor Retrieval Opening + bottom wall gap allows the +4.0" scoop (12.5" from center) to go
        // flush (0.0") with the perimeter wall while the 17.0" chassis bumper stops 4.0" off the wall
        // (2.5" clear of the Flower's 1.5" inner wall mount). Non-target Flowers enforce their full 5.0" envelope.
        var minFlower = Double.POSITIVE_INFINITY
        for (flower in FLOWERS) {
            val isActiveScoopTarget = scooperDown && flower.flowerTarget == activeFlowerTarget
            val chassisPoly = if (isActiveScoopTarget) {
                activeFlowerInnerMountPolygon(flower)
            } else {
                flower.toPolygon()
            }
            val dChassis = polygonDistance(chassis, chassisPoly)
            if (dChassis < minFlower) minFlower = dChassis
            if (dChassis <= 0.01) {
                collisions.add("Chassis collision with ${flower.name}")
            }
            if (scooper.isNotEmpty() && !isActiveScoopTarget) {
                val dScoop = polygonDistance(scooper, flower.toPolygon())
                if (dScoop < minFlower) minFlower = dScoop
                if (dScoop <= 0.01) {
                    collisions.add("Deployed scooper hit non-target ${flower.name}")
                }
            }
        }

        return ClearanceReport(
            wallClearanceInches = minWall,
            hiveLegClearanceInches = minHive,
            flowerClearanceInches = minFlower,
            collisionDescriptions = collisions
        )
    }

    private fun activeFlowerInnerMountPolygon(flower: RectObstacle): List<Point> = when (flower.flowerTarget) {
        PickupTarget.RED_PARK_SIDE -> RectObstacle(flower.name, flower.minX, 142.5, flower.maxX, 144.0, ObstacleKind.FLOWER).toPolygon()
        PickupTarget.BLUE_GARDEN_SIDE -> RectObstacle(flower.name, 142.5, flower.minY, 144.0, flower.maxY, ObstacleKind.FLOWER).toPolygon()
        PickupTarget.BLUE_PARK_SIDE -> RectObstacle(flower.name, flower.minX, 0.0, flower.maxX, 1.5, ObstacleKind.FLOWER).toPolygon()
        PickupTarget.RED_GARDEN_SIDE -> RectObstacle(flower.name, 0.0, flower.minY, 1.5, flower.maxY, ObstacleKind.FLOWER).toPolygon()
        else -> flower.toPolygon()
    }

    /**
     * Evaluates how much of the robot chassis enters the alliance's 12" x 24" Park Zone
     * and verifies separation from the opposite half where an alliance partner may be parked.
     */
    fun evaluateParkPlacement(
        x: Double,
        y: Double,
        headingRad: Double,
        alliance: AllianceColor,
        parkTarget: ParkTarget
    ): ParkPlacementReport {
        val zone = getParkZone(alliance)
        val corners = getChassisCorners(x, y, headingRad)
        val cMinX = corners.minOf { it.x }
        val cMaxX = corners.maxOf { it.x }
        val cMinY = corners.minOf { it.y }
        val cMaxY = corners.maxOf { it.y }

        val overlapX = (minOf(cMaxX, zone.maxX) - maxOf(cMinX, zone.minX)).coerceAtLeast(0.0)
        val overlapY = (minOf(cMaxY, zone.maxY) - maxOf(cMinY, zone.minY)).coerceAtLeast(0.0)

        val oppMinY = if (parkTarget == ParkTarget.BOTTOM_HALF) zone.midY else zone.minY
        val oppMaxY = if (parkTarget == ParkTarget.BOTTOM_HALF) zone.maxY else zone.midY
        val oppOverlapY = if (overlapX > 0.0) {
            (minOf(cMaxY, oppMaxY) - maxOf(cMinY, oppMinY)).coerceAtLeast(0.0)
        } else {
            0.0
        }

        // Positive Y buffer before reaching the midline of the opposite half (Y=108.0 Red / Y=36.0 Blue)
        val oppositeHalfMarginY = when (parkTarget) {
            ParkTarget.BOTTOM_HALF -> zone.midY - cMaxY
            ParkTarget.TOP_HALF -> cMinY - zone.midY
            ParkTarget.NONE -> Double.POSITIVE_INFINITY
        }

        // Clearance in Y to an 18" partner robot seated inside the opposite end of the 24" park
        // (e.g. [maxY - 18, maxY] when we choose BOTTOM_HALF, or [minY, minY + 18] when we choose TOP_HALF)
        val partnerSeparationY = when (parkTarget) {
            ParkTarget.BOTTOM_HALF -> (zone.maxY - 18.0) - cMaxY
            ParkTarget.TOP_HALF -> cMinY - (zone.minY + 18.0)
            ParkTarget.NONE -> Double.POSITIVE_INFINITY
        }

        return ParkPlacementReport(
            overlapXInches = overlapX,
            overlapYInches = overlapY,
            overlapAreaSqInches = overlapX * overlapY,
            oppositeHalfOverlapYInches = oppOverlapY,
            oppositeHalfMarginYInches = oppositeHalfMarginY,
            oppositePartnerClearanceYInches = partnerSeparationY
        )
    }

    /**
     * Exact Euclidean distance between two convex polygons in 2D (0.0 if overlapping or touching).
     */
    fun polygonDistance(polyA: List<Point>, polyB: List<Point>): Double {
        if (polygonsOverlapSAT(polyA, polyB)) return 0.0
        var best = Double.POSITIVE_INFINITY
        for (i in polyA.indices) {
            val a1 = polyA[i]
            val a2 = polyA[(i + 1) % polyA.size]
            for (j in polyB.indices) {
                val b1 = polyB[j]
                val b2 = polyB[(j + 1) % polyB.size]
                val d = segmentToSegmentDistance(a1, a2, b1, b2)
                if (d < best) best = d
            }
        }
        return best
    }

    private fun polygonsOverlapSAT(a: List<Point>, b: List<Point>): Boolean {
        for (poly in listOf(a, b)) {
            for (i in poly.indices) {
                val p1 = poly[i]
                val p2 = poly[(i + 1) % poly.size]
                val nx = p1.y - p2.y
                val ny = p2.x - p1.x
                val len = hypot(nx, ny)
                if (len < 1e-9) continue
                var minA = Double.POSITIVE_INFINITY
                var maxA = Double.NEGATIVE_INFINITY
                for (p in a) {
                    val proj = (p.x * nx + p.y * ny) / len
                    if (proj < minA) minA = proj
                    if (proj > maxA) maxA = proj
                }
                var minB = Double.POSITIVE_INFINITY
                var maxB = Double.NEGATIVE_INFINITY
                for (p in b) {
                    val proj = (p.x * nx + p.y * ny) / len
                    if (proj < minB) minB = proj
                    if (proj > maxB) maxB = proj
                }
                if (maxA < minB || maxB < minA) return false
            }
        }
        return true
    }

    private fun segmentToSegmentDistance(a1: Point, a2: Point, b1: Point, b2: Point): Double {
        if (segmentsIntersect(a1, a2, b1, b2)) return 0.0
        return minOf(
            pointToSegmentDistance(a1, b1, b2),
            pointToSegmentDistance(a2, b1, b2),
            pointToSegmentDistance(b1, a1, a2),
            pointToSegmentDistance(b2, a1, a2)
        )
    }

    private fun pointToSegmentDistance(p: Point, a: Point, b: Point): Double {
        val dx = b.x - a.x
        val dy = b.y - a.y
        val lenSq = dx * dx + dy * dy
        if (lenSq < 1e-12) return hypot(p.x - a.x, p.y - a.y)
        val t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / lenSq).coerceIn(0.0, 1.0)
        return hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy))
    }

    private fun segmentsIntersect(a: Point, b: Point, c: Point, d: Point): Boolean {
        fun orient(p: Point, q: Point, r: Point): Double =
            (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x)
        val o1 = orient(a, b, c)
        val o2 = orient(a, b, d)
        val o3 = orient(c, d, a)
        val o4 = orient(c, d, b)
        return (o1 * o2 < 0.0) && (o3 * o4 < 0.0)
    }
}
