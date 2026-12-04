package org.firstinspires.ftc.teamcode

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

/**
 * Pedro Pathing closed-loop trajectory algorithm.
 * Kept in its own dedicated file so OpModes remain 100% clean and free of algorithm math.
 */
class PedroAlgorithm : Algorithm {
    private var isBusy = false
    private var currentPose = Pose.zero()

    var speedScaleSupplier: (() -> Double)? = null
    var speedScale: Double = 1.0
    var passThrough: Boolean = false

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
        val posTol = if (passThrough) 1.65 else 0.50
        val headTolDeg = if (passThrough) 3.5 else 3.0
        if (distToEnd < posTol && finalHeadingErrDeg < headTolDeg) {
            isBusy = false
            return DrivePowers.zero()
        }

        // Calculate a lookahead target point along the actual curve for tight X/Y tracking,
        // and a wider heading lookahead (0.40) so concurrent holonomic rotations complete mid-segment
        // instead of stalling at the endpoint.
        val robotPosVec = Vector2D.cartesian(robotPose.x(), robotPose.y())
        val closestT = if (currentSeg != null && distToEnd >= 2.0) {
            currentSeg.curve.closestParameter(robotPosVec)
        } else {
            1.0
        }
        val targetPose: Pose = if (currentSeg != null && distToEnd >= 2.0) {
            val lookaheadT = (closestT + 0.08).coerceIn(0.0, 1.0)
            currentSeg.get(lookaheadT)
        } else {
            endPose
        }
        val headingTargetRad: Double = if (currentSeg != null && distToEnd >= 2.0) {
            val headingLookaheadT = (closestT + 0.40).coerceIn(0.0, 1.0)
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

        // Dynamic speed scale (e.g. 0.5 when scooper is engaged in autonomous)
        val currentSpeedScale = speedScaleSupplier?.invoke() ?: speedScale
        val maxPower = PedroConstants.MAX_AUTO_POWER * currentSpeedScale
        val midCrawl = 0.22 * currentSpeedScale
        val fineCrawl = 0.10 * currentSpeedScale

        // Blend intermediate pass-through waypoints smoothly when heading is nearly aligned;
        // otherwise hold X/Y steady inside 0.20" deadband for turns and fine-ramp inside 2.0".
        val speedFactor = if (passThrough && finalHeadingErrDeg < 8.0) {
            val passCrawl = 0.34 * currentSpeedScale
            if (distToEnd > 8.0) maxPower
            else passCrawl + (maxPower - passCrawl) * (distToEnd / 8.0).coerceIn(0.0, 1.0)
        } else {
            when {
                distToEnd < 0.20 -> 0.0
                distToEnd < 2.0 -> fineCrawl + (midCrawl - fineCrawl) * ((distToEnd - 0.20) / 1.80)
                distToEnd > 10.0 -> maxPower
                else -> midCrawl + (maxPower - midCrawl) * ((distToEnd - 2.0) / 8.0)
            }
        }

        val worldVx = dirX * speedFactor
        val worldVy = dirY * speedFactor

        val fwdCmd = worldVx * cosH + worldVy * sinH
        val strCmd = -worldVx * sinH + worldVy * cosH

        val maxTurn = 0.75 * currentSpeedScale
        val minTurnCrawl = 0.18 * currentSpeedScale
        val rawTurn = headingError * PedroConstants.HEADING_P
        val turnCmd = if (abs(Math.toDegrees(headingError)) >= 3.5 && abs(rawTurn) < minTurnCrawl) {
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
