package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.pedropathing.algorithm.Algorithm
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.math.Vector2D
import com.pedropathing.paths.PathTracker
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin

enum class PassThroughMode {
    /** Precision terminal stop (Flower scoop/retract, final Park pose). */
    NONE,
    /** High-speed pass-through for 360°-spin-safe tangent waypoints (no heading gate). */
    FAST,
    /** Smooth pass-through that verifies heading alignment before entering a tight pocket. */
    ALIGNED,
    /** Tight (<0.90", <3.2°) non-stalling alignment into a straight constant-heading Flower scoop advance. */
    FLOWER_ALIGN,
    /** Fast corner-entry blend into Garden wall align. */
    GARDEN_ALIGN,
    /** Seats robot's right side flush against the perimeter wall at high Y before descending toward the Garden. */
    GARDEN_WALL_ALIGN,
    /** Drives straight vertically along the perimeter wall into the Garden while maintaining gentle rightward wall contact. */
    GARDEN_WALL_SLIDE,
    /** Crisp terminal stop for open-field Shoot poses (Limelight & RPM scaling handle sub-inch offset). */
    SHOOT_STOP;

    val isBlending: Boolean
        get() = this == FAST ||
            this == ALIGNED ||
            this == FLOWER_ALIGN ||
            this == GARDEN_ALIGN ||
            this == GARDEN_WALL_ALIGN
}

/**
 * Pedro Pathing closed-loop trajectory algorithm.
 * Kept in its own dedicated file so OpModes remain 100% clean and free of algorithm math.
 */
class PedroAlgorithm : Algorithm {
    private var isBusy = false
    private var currentPose = Pose.zero()

    var speedScaleSupplier: (() -> Double)? = null
    var speedScale: Double = 1.0
    var passThroughMode: PassThroughMode = PassThroughMode.NONE
    var passThrough: Boolean
        get() = passThroughMode.isBlending
        set(value) {
            passThroughMode = if (value) PassThroughMode.ALIGNED else PassThroughMode.NONE
        }

    override fun reset() {
        isBusy = true
    }

    override fun isBusy(): Boolean = isBusy

    override fun calculatePath(
        drivetrain: Drivetrain,
        pathTracker: PathTracker,
        motionState: MotionState,
        dt: Double
    ): DrivePowers {
        val robotPose = motionState.pose()
        currentPose = robotPose

        val currentSeg = pathTracker.current()
        val endPose = pathTracker.endPose()

        val distToEnd = hypot(endPose.x() - robotPose.x(), endPose.y() - robotPose.y())
        var finalHeadingError = endPose.heading() - robotPose.heading()
        while (finalHeadingError > Math.PI) finalHeadingError -= 2 * Math.PI
        while (finalHeadingError < -Math.PI) finalHeadingError += 2 * Math.PI

        val finalHeadingErrDeg = abs(Math.toDegrees(finalHeadingError))
        val mode = passThroughMode
        val posTol = when (mode) {
            PassThroughMode.FAST -> 2.40
            PassThroughMode.GARDEN_ALIGN -> 2.00
            PassThroughMode.ALIGNED -> 1.65
            PassThroughMode.FLOWER_ALIGN -> 0.90
            PassThroughMode.SHOOT_STOP -> 0.85
            PassThroughMode.GARDEN_WALL_ALIGN -> 0.35
            PassThroughMode.GARDEN_WALL_SLIDE -> 0.50
            PassThroughMode.NONE -> 0.50
        }
        val headTolDeg = when (mode) {
            PassThroughMode.FAST -> 180.0
            PassThroughMode.GARDEN_ALIGN -> 7.5
            PassThroughMode.ALIGNED -> 3.5
            PassThroughMode.FLOWER_ALIGN -> 3.2
            PassThroughMode.SHOOT_STOP -> 2.8
            PassThroughMode.GARDEN_WALL_ALIGN -> 3.5
            PassThroughMode.GARDEN_WALL_SLIDE -> 3.5
            PassThroughMode.NONE -> 3.0
        }
        if (distToEnd < posTol && finalHeadingErrDeg < headTolDeg) {
            isBusy = false
            return DrivePowers.zero()
        }

        // Calculate a lookahead target point along the actual curve for tight X/Y tracking,
        // and a wider heading lookahead (0.45) so concurrent holonomic rotations complete mid-segment
        // instead of stalling at the endpoint.
        val robotPosVec = Vector2D.cartesian(robotPose.x(), robotPose.y())
        val closestT = if (currentSeg != null && distToEnd >= 2.0) {
            currentSeg.curve.closestParameter(robotPosVec)
        } else {
            1.0
        }
        val targetPose: Pose = if (currentSeg != null && distToEnd >= 2.0) {
            val lookaheadT = (closestT + 0.10).coerceIn(0.0, 1.0)
            currentSeg.get(lookaheadT)
        } else {
            endPose
        }
        val headingTargetRad: Double = if (currentSeg != null && distToEnd >= 2.0) {
            val headingLookaheadT = (closestT + 0.45).coerceIn(0.0, 1.0)
            currentSeg.get(headingLookaheadT).heading()
        } else {
            endPose.heading()
        }

        // Target error vectors based on the lookahead point on the curve
        val dx = targetPose.x() - robotPose.x()
        val dy = targetPose.y() - robotPose.y()
        var headingError = headingTargetRad - robotPose.heading()
        while (headingError > Math.PI) headingError -= 2 * Math.PI
        while (headingError < -Math.PI) headingError += 2 * Math.PI

        val cosH = cos(robotPose.heading())
        val sinH = sin(robotPose.heading())

        // Calculate unit direction vector along the error
        val errDist = hypot(dx, dy)
        val dirX = if (errDist > 1e-4) dx / errDist else 0.0
        val dirY = if (errDist > 1e-4) dy / errDist else 0.0

        val currentSpeedScale = speedScaleSupplier?.invoke() ?: speedScale
        val maxPower = PedroConstants.MAX_AUTO_POWER * currentSpeedScale
        val midCrawl = 0.25 * currentSpeedScale
        val fineCrawl = 0.12 * currentSpeedScale

        val speedFactor = when {
            mode == PassThroughMode.FAST -> {
                val fastCrawl = 0.65 * currentSpeedScale
                if (distToEnd > 5.5) maxPower
                else fastCrawl + (maxPower - fastCrawl) * (distToEnd / 5.5).coerceIn(0.0, 1.0)
            }
            mode == PassThroughMode.GARDEN_ALIGN && finalHeadingErrDeg < 14.0 -> {
                val gdnCrawl = 0.44 * currentSpeedScale
                if (distToEnd > 6.5) maxPower
                else gdnCrawl + (maxPower - gdnCrawl) * (distToEnd / 6.5).coerceIn(0.0, 1.0)
            }
            mode == PassThroughMode.ALIGNED && finalHeadingErrDeg < 10.0 -> {
                val alignCrawl = 0.38 * currentSpeedScale
                if (distToEnd > 7.0) maxPower
                else alignCrawl + (maxPower - alignCrawl) * (distToEnd / 7.0).coerceIn(0.0, 1.0)
            }
            mode == PassThroughMode.FLOWER_ALIGN && finalHeadingErrDeg < 8.0 -> {
                val flowerCrawl = 0.26 * currentSpeedScale
                if (distToEnd > 6.5) maxPower
                else flowerCrawl + (maxPower - flowerCrawl) * (distToEnd / 6.5).coerceIn(0.0, 1.0)
            }
            distToEnd < 0.20 -> 0.0
            distToEnd < 2.0 -> fineCrawl + (midCrawl - fineCrawl) * ((distToEnd - 0.20) / 1.80)
            distToEnd > 7.5 -> maxPower
            else -> midCrawl + (maxPower - midCrawl) * ((distToEnd - 2.0) / 5.5)
        }

        val worldVx = dirX * speedFactor
        val worldVy = dirY * speedFactor

        val fwdCmd = worldVx * cosH + worldVy * sinH
        val rawStrCmd = -worldVx * sinH + worldVy * cosH
        // Gentle rightward wall-hug pressure (-str = robot right -> X=0 at 270° Red, X=144 at 90° Blue)
        val strCmd = when (mode) {
            PassThroughMode.GARDEN_WALL_SLIDE -> rawStrCmd - 0.10 * currentSpeedScale
            else -> rawStrCmd
        }

        val maxTurn = 0.85 * currentSpeedScale
        val minTurnCrawl = 0.20 * currentSpeedScale
        val rawTurn = headingError * PedroConstants.HEADING_P
        val turnCmd = if (abs(Math.toDegrees(headingError)) >= 3.2 && abs(rawTurn) < minTurnCrawl) {
            if (headingError >= 0.0) minTurnCrawl else -minTurnCrawl
        } else {
            rawTurn
        }

        return DrivePowers(
            fwdCmd.coerceIn(-maxPower, maxPower),
            strCmd.coerceIn(-maxPower, maxPower),
            turnCmd.coerceIn(-maxTurn, maxTurn)
        )
    }

    override fun calculateHold(
        drivetrain: Drivetrain,
        targetPose: Pose,
        motionState: MotionState,
        useHoldScaling: Boolean,
        dt: Double
    ): DrivePowers = DrivePowers.zero()

    override fun completion(): Double = 1.0
    override fun closestPose(): Pose = currentPose
    override fun closestTangent(): Vector2D = Vector2D.zero()
    override fun closestNormal(): Vector2D = Vector2D.zero()
    override fun curvature(): Double = 0.0
    override fun remainingDistance(): Double = 0.0
    override fun atParametricEnd(): Boolean = true
    override fun debug(): Map<String, Any> = emptyMap()
}
