package org.firstinspires.ftc.teamcode

import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path

/**
 * Defines clean, active 90° orthogonal (axis-aligned) paths for FTC BioBuzz Autonomous routines.
 * All unused legacy poses and curves have been purged.
 */
class PedroPaths {

    private val poseFactory = PoseFactory.degrees()

    val centerHiveStartPose: Pose = poseFactory.of(72.0, 9.0, 90.0)
    val centerHiveIntermediatePose: Pose = poseFactory.of(72.0, 120.0, 90.0)
    val centerHiveFinalPose: Pose = poseFactory.of(53.0, 120.0, 270.0)
    val centerHiveIntermediatePath: Path get() = Paths.line(centerHiveStartPose, centerHiveIntermediatePose).constant(Math.toRadians(90.0))
    val centerHiveFinalPath: Path get() = Paths.line(centerHiveIntermediatePose, centerHiveFinalPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))

    val startPose: Pose = poseFactory.of(56.0, 8.0, 90.0)
    val shootingPositionPose: Pose = poseFactory.of(56.0, 36.0, 90.0)
    val shootingPositionPath: Path get() = Paths.line(startPose, shootingPositionPose).constant(Math.toRadians(90.0))
    val reloadingStartPath: Path get() = Paths.line(shootingPositionPose, poseFactory.of(34.8, 11.0, 90.0)).constant(Math.toRadians(90.0))
    val loadGardenPath: Path get() = Paths.line(poseFactory.of(34.8, 11.0, 90.0), poseFactory.of(11.0, 14.2, 90.0)).constant(Math.toRadians(90.0))
    val oppositeShootingPositionPath: Path get() = Paths.line(poseFactory.of(11.0, 14.2, 90.0), poseFactory.of(52.8, 126.9, 270.0)).linear(Math.toRadians(90.0), Math.toRadians(270.0))

    // =========================================================================
    // Red Alliance Active Starting Poses & Dest Poses
    // =========================================================================
    // altStartPose: Red alt start, bottom wall against glass.
    val altStartPose: Pose = poseFactory.of(39.0, 14.0, 90.0) // Pulled 5" off wall to prevent grinding
    val altIntermediateTarget: Pose = poseFactory.of(39.0, 24.0, 65.0) // Pulled off wall, angled 25° to hive (90° -> 65°)

    val aprilTagStartPose: Pose = poseFactory.of(63.0, 14.0, 90.0) // Pulled 5" off wall
    val aprilTagIntermediatePose: Pose = poseFactory.of(36.0, 120.0, 90.0)
    val aprilTagFinalPose: Pose = poseFactory.of(55.0, 125.0, 270.0)
    val parkEndPose: Pose = poseFactory.of(18.0, 94.0, 90.0) // Red Park (Mirrored: X=18.0", Y=94.0")

    val redOppositeParkEndPose: Pose = poseFactory.of(18.0, 124.0, 270.0) // Red Opposite Park (Touching Tile 25 top half)
    val blueOppositeParkEndPose: Pose = poseFactory.of(126.0, 20.0, 90.0) // Blue Opposite Park (Touching Tile 12 bottom half)

    val redTopAltStartPose: Pose = poseFactory.of(39.0, 130.0, 278.0) // Pulled 5" off wall
    // Red Opposite Standard Start:
    // Left side of robot along seam of Tile 34 (X=72.0) with majority in Tile 33.
    // Robot width = 17.75" (half = 8.875"). Left side in 270° heading is +X -> center X = 72.0 - 8.875 = 63.125" (or 63.0")
    val redTopStdStartPose: Pose = poseFactory.of(63.0, 130.0, 270.0) // Pulled 5" off wall
    val redOppositeShootPose: Pose = poseFactory.of(55.0, 128.0, 270.0) // 7" forward (Y=128), X=55

    // Destination at (0, 0) corner: robot 18x18, center at X=10.5, Y=10.5 gives 1.5" wall buffer
    val originCornerPose: Pose = poseFactory.of(10.5, 10.5, 270.0)

    fun redOppositeBypassPaths(): List<Path> {
        val p1 = poseFactory.of(63.0, 128.0, 270.0) // Forward 7" to Y=128
        return listOf(
            Paths.line(redTopStdStartPose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, redOppositeShootPose).constant(Math.toRadians(270.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    /**
     * Orthogonal trajectory from shooting position through Tile 7 to the (0, 0) corner.
     * Stays at 270° angle throughout the entire movement.
     */
/**
     * Re-routed Garden trajectory logic to explicitly avoid the side flowers and walls.
     */
/**
     * Re-routed Garden trajectory logic to explicitly avoid the side flowers and walls.
     */
    fun shootToOriginCornerPaths(fromPose: Pose): List<Path> {
        val pathList = mutableListOf<Path>()

        // Determine if we are blue based on fromPose's x coordinate
        // Red standard shoot X = 63, Blue standard shoot X = 81
        val isBlue = fromPose.x() > 72.0

        if (!isBlue) {
            // RED: from (63, 14, 90) to (10.5, 10.5, 270)
            // 1. Move North to Y=24 for turning clearance
            val p1 = poseFactory.of(fromPose.x(), 36.0, 90.0) // Clearance
            pathList.add(Paths.line(fromPose, p1).constant(Math.toRadians(90.0)))

            // 2. Strafe West to X=36 while turning to 270 (X=36 stays perfectly clear of flowers!)
            val p2 = poseFactory.of(36.0, 36.0, 270.0)
            pathList.add(Paths.line(p1, p2).linear(Math.toRadians(90.0), Math.toRadians(270.0)))

            // 3. Move into the Garden (10.5, 10.5) corner
            pathList.add(Paths.line(poseFactory.of(36.0, 36.0, 270.0), originCornerPose).constant(Math.toRadians(270.0)))
        
    // Explicit 10" pull off wall before rotation (45 degree start)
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

} else {
            // BLUE: from (89, 135, 270) to (133.5, 133.5, 90)
            // 1. Move South to Y=120 for turning clearance
            val p1 = poseFactory.of(fromPose.x(), 120.0, 270.0)
            pathList.add(Paths.line(fromPose, p1).constant(Math.toRadians(270.0)))

            // 2. Strafe East to X=120 while turning to 90
            val p2 = poseFactory.of(108.0, 108.0, 90.0)
            pathList.add(Paths.line(p1, p2).linear(Math.toRadians(270.0), Math.toRadians(90.0)))

            // 3. Move into the Garden (133.5, 133.5) corner
            val blueCorner = poseFactory.of(133.5, 133.5, 90.0)
            pathList.add(Paths.line(poseFactory.of(108.0, 108.0, 90.0), blueCorner).constant(Math.toRadians(90.0)))
        
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

        return pathList
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    fun originCornerToShootPaths(targetShootPose: Pose): List<Path> {
        val pathList = mutableListOf<Path>()
        val isBlue = targetShootPose.x() > 72.0

        if (!isBlue) {
            // RED: from (10.5, 10.5, 270) to (55, 128, 270)
            // 1. Back out to (24, 24)
            val p1 = poseFactory.of(36.0, 36.0, 270.0)
            pathList.add(Paths.line(originCornerPose, p1).constant(Math.toRadians(270.0)))

            // 2. Drive North to target Y
            val p2 = poseFactory.of(36.0, targetShootPose.y(), 270.0)
            pathList.add(Paths.line(p1, p2).constant(Math.toRadians(270.0)))

            // 3. Strafe East to target X
            pathList.add(Paths.line(p2, targetShootPose).constant(Math.toRadians(270.0)))
        
    // Explicit 10" pull off wall before rotation (45 degree start)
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

} else {
            // BLUE: from (133.5, 133.5, 90) to (89, 16, 90)
            val blueCorner = poseFactory.of(133.5, 133.5, 90.0)
            // 1. Back out to (120, 120)
            val p1 = poseFactory.of(108.0, 108.0, 90.0)
            pathList.add(Paths.line(blueCorner, p1).constant(Math.toRadians(90.0)))

            // 2. Drive South to target Y
            val p2 = poseFactory.of(108.0, targetShootPose.y(), 90.0)
            pathList.add(Paths.line(p1, p2).constant(Math.toRadians(90.0)))

            // 3. Strafe West to target X
            pathList.add(Paths.line(p2, targetShootPose).constant(Math.toRadians(90.0)))
        
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

        return pathList
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    // Red Trajectories (100% Linear & Orthogonal)
    fun aprilTagIntermediatePaths(): List<Path> {
        val p1 = poseFactory.of(36.0, aprilTagStartPose.y(), 90.0)
        return listOf(
            Paths.line(aprilTagStartPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, aprilTagIntermediatePose).constant(Math.toRadians(90.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    fun aprilTagFinalPaths(): List<Path> {
        val p1 = poseFactory.of(36.0, aprilTagFinalPose.y(), 90.0)
        return listOf(
            Paths.line(aprilTagIntermediatePose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, aprilTagFinalPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    fun redTopToBottomPaths(): List<Path> {
        val p1 = poseFactory.of(55.0, aprilTagStartPose.y(), 270.0)
        return listOf(
            Paths.line(aprilTagFinalPose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, aprilTagStartPose).linear(Math.toRadians(270.0), Math.toRadians(90.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    fun aprilTagStartPaths(): List<Path> {
        val p1 = poseFactory.of(36.0, aprilTagStartPose.y(), 90.0)
        return listOf(
            Paths.line(aprilTagIntermediatePose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, aprilTagStartPose).constant(Math.toRadians(90.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    val altIntermediatePose: Pose = poseFactory.of(36.0, 120.0, 90.0)
    val altIntermediatePath: Path get() = Paths.line(altStartPose, altIntermediatePose).constant(Math.toRadians(90.0))
    val altFinalPath: Path get() = Paths.line(altIntermediatePose, aprilTagFinalPose).constant(Math.toRadians(270.0))
    
    // Create an explicit 3-step orthogonal bypass for the Angled Start (Tag Lost) Traverse
    fun redAltToOppositePaths(): List<Path> {
        val p1 = poseFactory.of(36.0, altIntermediateTarget.y(), 90.0) 
        val p2 = poseFactory.of(24.0, aprilTagFinalPose.y(), 90.0)
        return listOf(
            Paths.line(altIntermediateTarget, p1).linear(Math.toRadians(65.0), Math.toRadians(90.0)),
            Paths.line(p1, p2).constant(Math.toRadians(90.0)),
            Paths.line(p2, aprilTagFinalPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}



    // =========================================================================
    // Blue Alliance Active Starting Poses & Dest Poses
    // =========================================================================
    // blueAltStartPose: Blue alt start, Tile 35 top scoring wall against glass.
    val blueAltStartPose: Pose = poseFactory.of(105.0, 135.0, 270.0) // Flat against top wall facing South
    val blueAltIntermediateTarget: Pose = poseFactory.of(105.0, 125.0, 245.0) // Pulled 3" off wall (Y=132), angled 25° to hive (270° -> 245°)

    val blueAprilTagStartPose: Pose = poseFactory.of(81.0, 135.0, 270.0)
    val blueAprilTagIntermediatePose: Pose = poseFactory.of(81.0, 108.0, 270.0)
    // Blue Opposite Standard Start (Flipped concept from Red: Left side along seam of Tile 3 at X=72.0 with majority on Tile 4):
    // In 90° heading, Left side is -X -> center X = 72.0 + 8.875 = 80.875" (or 81.0"), Y=9.0", 90°
    val blueAprilTagFinalPose: Pose = poseFactory.of(81.0, 9.0, 90.0)
    val blueOppositeShootPose: Pose = poseFactory.of(89.0, 16.0, 90.0) // 7" forward (Y=16), X=89

    fun blueOppositeBypassPaths(): List<Path> {
        val p1 = poseFactory.of(81.0, 16.0, 90.0) // Forward 7" to Y=16
        return listOf(
            Paths.line(blueAprilTagFinalPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueOppositeShootPose).constant(Math.toRadians(90.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}
    val blueParkEndPose: Pose = poseFactory.of(126.0, 50.0, 270.0) // Blue Park (X=126.0", Y=50.0", 270°)

    // Blue Simple Start Pose & Path:
    // Centered on Tile 5/6 seam (X=120.0), rear flush on glass (Y=9.0", Heading=90.0° facing North)
    val blueSimpleStartPose: Pose = poseFactory.of(120.0, 9.0, 90.0)

    fun blueSimpleParkPaths(): List<Path> {
        val p1 = poseFactory.of(108.0, blueOppositeParkEndPose.y(), 90.0) // Drive forward along X=120 to Y=20.0
        return listOf(
            Paths.line(blueSimpleStartPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueOppositeParkEndPose).constant(Math.toRadians(90.0)) // Slide into Blue Park near Tile 6 (132.0, 20.0)
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    val blueTopStdStartPose: Pose = poseFactory.of(81.0, 135.0, 270.0)
    val blueTopAltStartPose: Pose = poseFactory.of(105.0, 135.0, 270.0)

    // Blue Trajectories (100% Linear & Orthogonal)
    fun blueAprilTagIntermediatePaths(): List<Path> {
        val p1 = poseFactory.of(blueAprilTagStartPose.x(), blueAprilTagIntermediatePose.y(), 270.0)
        return listOf(
            Paths.line(blueAprilTagStartPose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, blueAprilTagIntermediatePose).constant(Math.toRadians(270.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    fun blueAprilTagFinalPaths(): List<Path> {
        val p1 = poseFactory.of(blueAprilTagIntermediatePose.x(), blueAprilTagFinalPose.y(), 270.0)
        return listOf(
            Paths.line(blueAprilTagIntermediatePose, p1).constant(Math.toRadians(270.0)),
            Paths.line(p1, blueAprilTagFinalPose).linear(Math.toRadians(270.0), Math.toRadians(90.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    fun blueTopToBottomPaths(): List<Path> {
        val p1 = poseFactory.of(blueAprilTagFinalPose.x(), blueAprilTagStartPose.y(), 90.0)
        return listOf(
            Paths.line(blueAprilTagFinalPose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueAprilTagStartPose).linear(Math.toRadians(90.0), Math.toRadians(270.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    fun blueAprilTagStartPaths(): List<Path> {
        val p1 = poseFactory.of(blueAprilTagIntermediatePose.x(), blueAprilTagStartPose.y(), 90.0)
        return listOf(
            Paths.line(blueAprilTagIntermediatePose, p1).constant(Math.toRadians(90.0)),
            Paths.line(p1, blueAprilTagStartPose).constant(Math.toRadians(270.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    val blueAltIntermediatePose: Pose = poseFactory.of(108.0, 24.0, 270.0)
    val blueAltIntermediatePath: Path get() = Paths.line(blueAltStartPose, blueAltIntermediatePose).constant(Math.toRadians(270.0))
    val blueAltFinalPath: Path get() = Paths.line(blueAltIntermediatePose, blueAprilTagFinalPose).constant(Math.toRadians(90.0))

    // 3-step orthogonal bypass for Blue Alt Start (Tag Lost) Traverse to opposite side (bottom wall)
    // Step 1: Strafe East to X=120.0 (Y remains at 132.0, rotate heading from 245° to 270°)
    // Step 2: Drive South along X=120.0 corridor to Y=19.0 (heading remains 270°)
    // Step 3: Strafe West to Opposite Launch at (89.0, 19.0), rotating to 90° (face Hive from bottom)
    fun blueAltToOppositePaths(): List<Path> {
        val p1 = poseFactory.of(108.0, blueAltIntermediateTarget.y(), 270.0) 
        val p2 = poseFactory.of(108.0, 19.0, 270.0)
        val p3 = poseFactory.of(89.0, 19.0, 90.0)
        return listOf(
            Paths.line(blueAltIntermediateTarget, p1).linear(Math.toRadians(245.0), Math.toRadians(270.0)),
            Paths.line(p1, p2).constant(Math.toRadians(270.0)),
            Paths.line(p2, p3).linear(Math.toRadians(270.0), Math.toRadians(90.0))
        )
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    // Pull 3" off top wall (135 -> 132) and turn 25° toward Hive (270° -> 245°)


    // =========================================================================
    // Park Auto Specific Linear Segments (Used by ParkAutoOpMode)
    // =========================================================================
    val parkStartPose: Pose = poseFactory.of(63.0, 9.0, 90.0)
    val parkPose1: Pose = poseFactory.of(28.0, 9.0, 90.0)
    val parkPose2: Pose = poseFactory.of(28.0, 96.0, 90.0)

    val parkPathSegment1: Path get() = Paths.line(parkStartPose, parkPose1).constant(Math.toRadians(90.0))
    val parkPathSegment2: Path get() = Paths.line(parkPose1, parkPose2).constant(Math.toRadians(90.0))
    val parkPathSegment3: Path get() = Paths.line(parkPose2, parkEndPose).constant(Math.toRadians(90.0))

    // Pure Orthogonal Line Commands for Parking (safely filters out zero-length segments)
    fun createOrthogonalParkPath(fromPose: Pose, isBlueAlliance: Boolean = false, isOppositeAuto: Boolean = false): List<Path> {
        val pathList = mutableListOf<Path>()
        if (isBlueAlliance) {
            val headingRad = fromPose.heading()
            val targetParkY = if (isOppositeAuto) 20.0 else 50.0
            val p1 = poseFactory.of(108.0, fromPose.y(), Math.toDegrees(headingRad))
            val p2 = poseFactory.of(108.0, targetParkY, Math.toDegrees(headingRad))
            val parkPose = if (isOppositeAuto) blueOppositeParkEndPose else blueParkEndPose

            if (Math.abs(fromPose.x() - 108.0) > 0.5) {
                pathList.add(Paths.line(fromPose, p1).constant(headingRad))
            
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}
            val startYForStep2 = if (pathList.isNotEmpty()) p1 else fromPose
            if (Math.abs(startYForStep2.y() - targetParkY) > 0.5) {
                pathList.add(Paths.line(startYForStep2, p2).constant(headingRad))
            
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}
            val startForStep3 = if (Math.abs(startYForStep2.y() - targetParkY) > 0.5) p2 else startYForStep2
            if (Math.abs(startForStep3.x() - parkPose.x()) > 0.5 || Math.abs(startForStep3.y() - parkPose.y()) > 0.5) {
                pathList.add(Paths.line(startForStep3, parkPose).constant(headingRad))
            
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}
        
    // Explicit 10" pull off wall before rotation (45 degree start)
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

} else {
            val headingRad = fromPose.heading()
            val targetParkY = if (isOppositeAuto) 124.0 else 94.0
            val p1 = poseFactory.of(36.0, fromPose.y(), Math.toDegrees(headingRad))
            val p2 = poseFactory.of(36.0, targetParkY, Math.toDegrees(headingRad))
            val parkPose = if (isOppositeAuto) redOppositeParkEndPose else parkEndPose

            if (Math.abs(fromPose.x() - 36.0) > 0.5) {
                pathList.add(Paths.line(fromPose, p1).constant(headingRad))
            
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}
            val startYForStep2 = if (pathList.isNotEmpty()) p1 else fromPose
            if (Math.abs(startYForStep2.y() - targetParkY) > 0.5) {
                pathList.add(Paths.line(startYForStep2, p2).constant(headingRad))
            
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}
            val startForStep3 = if (Math.abs(startYForStep2.y() - targetParkY) > 0.5) p2 else startYForStep2
            if (Math.abs(startForStep3.x() - parkPose.x()) > 0.5 || Math.abs(startForStep3.y() - parkPose.y()) > 0.5) {
                pathList.add(Paths.line(startForStep3, parkPose).constant(headingRad))
            
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}
        
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}
        return pathList
    
    // Explicit 10" pull off wall before rotation (45 degree start)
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

}

    // Explicit 10" pull off wall before rotation (45 degree start)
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

}
