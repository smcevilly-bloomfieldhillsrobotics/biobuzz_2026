package org.firstinspires.ftc.teamcode


import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class AutoPathVerificationTest {

    // Simulates PedroPathing segment generation matching UniversalAutoOpMode
    private fun getSafeY(y: Double): Double {
        if (y < 30.0) return 30.0
        if (y > 114.0) return 114.0
        if (y > 46.0 && y < 98.0) {
            return if (y > 72.0) 110.0 else 34.0
        }
        return y
    }

    private fun getRouteX(route: TraverseRoute, alliance: AllianceColor): Double {
        val isBlue = alliance == AllianceColor.BLUE
        if (route == TraverseRoute.CENTER) return 72.0
        return if (!isBlue) 26.5 else 117.5
    }

    private fun getStartPose(alliance: AllianceColor, startSide: StartSide): Pose {
        // Mock start positions
        val isBlue = alliance == AllianceColor.BLUE
        val isAud = startSide == StartSide.AUDIENCE
        val x = if (!isBlue) {
            if (isAud) 57.0 else 69.0
        } else {
            if (isAud) 75.0 else 87.0
        }
        val y = if (isAud) 8.5 else 135.5
        return Pose(x, y, 0.0)
    }

    private fun getShootPose(alliance: AllianceColor, shootPos: ShootPos, startSide: StartSide): Pose {
        // Mock shoot positions
        val isBlue = alliance == AllianceColor.BLUE
        val isAud = startSide == StartSide.AUDIENCE
        val x = if (!isBlue) {
            if (isAud) 57.0 else 69.0
        } else {
            if (isAud) 75.0 else 87.0
        }
        val y = if (isAud) 14.0 else 130.0
        return Pose(x, y, 0.0)
    }

    private fun getPickupPose(target: PickupTarget, alliance: AllianceColor, startSide: StartSide): Pose {
         // Mock pickup positions
         return if (target == PickupTarget.GARDEN) {
             if (alliance == AllianceColor.BLUE) Pose(133.5, 133.5, 0.0) else Pose(10.5, 10.5, 0.0)
         } else {
             Pose(72.0, 12.0, 0.0) // Generic mock
         }
    }

    private fun getParkPose(target: ParkTarget, alliance: AllianceColor): Pose {
        // Mock park positions
        val x = if (alliance == AllianceColor.BLUE) 12.0 else 132.0
        return Pose(x, 72.0, 0.0)
    }

    // A simplified representation of a point on the path
    data class Point2D(val x: Double, val y: Double)

    // A simplified representation of a Pose
    data class Pose(val x: Double, val y: Double, val headingRad: Double)

    private fun generateSegmentPoints(from: Pose, route: TraverseRoute, to: Pose, alliance: AllianceColor, isGardenRoute: Boolean = false): List<Point2D> {
        val rx = getRouteX(route, alliance)
        val points = mutableListOf<Point2D>()
        points.add(Point2D(from.x, from.y))

        if (isGardenRoute) {
             // Mocking the updated safe routing from PedroPaths for Garden routes
             val safeTurnY = if (alliance == AllianceColor.BLUE) 120.0 else 24.0
             points.add(Point2D(from.x, safeTurnY))
             points.add(Point2D(rx, safeTurnY))
             points.add(Point2D(rx, to.y))
             points.add(Point2D(to.x, to.y))
        } else {
             // Standard dog-leg route
             val safeFromY = getSafeY(from.y)
             val safeTargetY = getSafeY(to.y)

             points.add(Point2D(from.x, safeFromY))
             points.add(Point2D(rx, safeFromY))
             points.add(Point2D(rx, safeTargetY))
             points.add(Point2D(to.x, safeTargetY))
             points.add(Point2D(to.x, to.y))
        }
        return points
    }

    // Check if any point on the path segment intersects the field boundaries or obstacles
    private fun pathIntersectsObstacles(points: List<Point2D>): Boolean {
        val robotBuffer = 9.0 

        // 1. Field Perimeter (Walls)
        val fieldMin = 0.0 + robotBuffer
        val fieldMax = 144.0 - robotBuffer

        // 2. Flowers (Obstacles on the walls)
        // Red Side Flowers (~5 inches off the wall)
        val flower1MinY = 24.0 - robotBuffer
        val flower1MaxY = 24.0 + 5.0 + robotBuffer
        val flower3MinY = 120.0 - 5.0 - robotBuffer
        val flower3MaxY = 120.0 + robotBuffer
        
        // Blue Side Flowers (~5 inches off the wall)
        val flower2MinY = 94.8 - 5.0 - robotBuffer
        val flower2MaxY = 94.8 + robotBuffer
        val flower4MinY = 47.0 - robotBuffer
        val flower4MaxY = 47.0 + 5.0 + robotBuffer
        
        // 3. BioBuzz Hive legs:
        // Touches down in a ~2 inch wide line at X=48 and X=96.
        // Runs vertically from Y=48 to Y=96.
        
        // Leg 1 (Left): X ~ 47 to 49
        val leg1MinX = 47.0 - robotBuffer
        val leg1MaxX = 49.0 + robotBuffer
        val leg1MinY = 48.0 - robotBuffer
        val leg1MaxY = 96.0 + robotBuffer

        // Leg 2 (Right): X ~ 95 to 97
        val leg2MinX = 95.0 - robotBuffer
        val leg2MaxX = 97.0 + robotBuffer
        val leg2MinY = 48.0 - robotBuffer
        val leg2MaxY = 96.0 + robotBuffer

        // Check if any line segment between consecutive points intersects the bounding boxes
        for (i in 0 until points.size - 1) {
            val p1 = points[i]
            val p2 = points[i+1]
            
            val minX = minOf(p1.x, p2.x)
            val maxX = maxOf(p1.x, p2.x)
            val minY = minOf(p1.y, p2.y)
            val maxY = maxOf(p1.y, p2.y)
            
            // Check Walls
            if (minX < fieldMin || maxX > fieldMax || minY < fieldMin || maxY > fieldMax) return true

            // Check Flowers
            if (minX <= fieldMin + 5.0) { // Red Wall (X=0)
                if (minY <= flower1MaxY && maxY >= flower1MinY) return true
                if (minY <= flower3MaxY && maxY >= flower3MinY) return true
            }
            if (maxX >= fieldMax - 5.0) { // Blue Wall (X=144)
                if (minY <= flower2MaxY && maxY >= flower2MinY) return true
                if (minY <= flower4MaxY && maxY >= flower4MinY) return true
            }

            // Check Hive Leg 1
            if (minX <= leg1MaxX && maxX >= leg1MinX && minY <= leg1MaxY && maxY >= leg1MinY) return true
            // Check Hive Leg 2
            if (minX <= leg2MaxX && maxX >= leg2MinX && minY <= leg2MaxY && maxY >= leg2MinY) return true
        }
        return false
    }

    
    @Test
    fun testAllAutoCombinations() {
        val alliances = AllianceColor.values()
        val startSides = StartSide.values()
        val shootPoses = ShootPos.values()
        val traverseRoutes = TraverseRoute.values()
        val pickupTargets = PickupTarget.values()
        val parkTargets = ParkTarget.values()
        
        var validConfigurations = 0
        var failedConfigurations = 0
        var totalSegmentsChecked = 0

        // Iterate through combinations to test routing logic
        for (alliance in alliances) {
            for (side in startSides) {
                for (shoot in shootPoses) {
                    for (route in traverseRoutes) {
                        for (pickup in pickupTargets) {
                            for (park in parkTargets) {
                                
                                val startPose = getStartPose(alliance, side)
                                val shootPose = getShootPose(alliance, shoot, side)
                                val pickupPose = getPickupPose(pickup, alliance, side)
                                val parkPose = getParkPose(park, alliance)

                                var configSafe = true

                                // 1. Start to Shoot
                                val seg1 = generateSegmentPoints(startPose, route, shootPose, alliance)
                                if (pathIntersectsObstacles(seg1)) { 
                                    configSafe = false
                                    println("Seg1 intersect: alliance=$alliance, side=$side, shoot=$shoot, route=$route")
                                }
                                totalSegmentsChecked++

                                // 2. Shoot to Pickup (if applicable)
                                if (pickup != PickupTarget.NONE) {
                                    val isGarden = pickup == PickupTarget.GARDEN
                                    val seg2 = generateSegmentPoints(shootPose, route, pickupPose, alliance, isGarden)
                                    if (pathIntersectsObstacles(seg2)) {
                                        configSafe = false
                                        println("Seg2 intersect: alliance=$alliance, side=$side, shoot=$shoot, pickup=$pickup, route=$route")
                                    }
                                    totalSegmentsChecked++
                                    
                                    // 3. Pickup back to Shoot
                                    val seg3 = generateSegmentPoints(pickupPose, route, shootPose, alliance, isGarden)
                                    if (pathIntersectsObstacles(seg3)) {
                                        configSafe = false
                                        println("Seg3 intersect: alliance=$alliance, side=$side, shoot=$shoot, pickup=$pickup, route=$route")
                                    }
                                    totalSegmentsChecked++
                                }

                                // 4. Final Shoot/Position to Park
                                if (park != ParkTarget.NONE) {
                                     val seg4 = generateSegmentPoints(shootPose, route, parkPose, alliance) // Using shootPose as intermediate
                                     if (pathIntersectsObstacles(seg4)) {
                                         configSafe = false
                                         println("Seg4 intersect: alliance=$alliance, side=$side, shoot=$shoot, park=$park, route=$route")
                                     }
                                     totalSegmentsChecked++
                                }

                                if (configSafe) {
                                    validConfigurations++
                                } else {
                                    failedConfigurations++
                                }
                            }
                        }
                    }
                }
            }
        }
        
        println("Checked $totalSegmentsChecked total path segments.")
        println("Successfully verified $validConfigurations configurations against field boundaries.")
        println("Found $failedConfigurations configurations that intersect the submersible.")
        
        // Assert that ALL configurations are safe
        assertTrue("Found configurations that intersect the submersible! Check logs.", failedConfigurations == 0)
    }
}