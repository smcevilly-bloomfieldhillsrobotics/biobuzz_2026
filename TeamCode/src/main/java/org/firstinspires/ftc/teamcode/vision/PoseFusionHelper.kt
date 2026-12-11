/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.config.Config
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import kotlin.math.abs
import kotlin.math.hypot

/**
 * Fuses high-rate wheel odometry (Pinpoint / Pedro Pathing) with Limelight MegaTag1 vision measurements.
 *
 * Key Principles:
 * 1. IMU / Odometry retains 100% authority over robot heading (gyro does not drift over 2.5 minutes).
 * 2. MegaTag corrections only apply when vision confidence is high:
 *    - Sees at least 2 AprilTags (or low ambiguity single-tag at close range)
 *    - Robot is not rotating rapidly (avoid motion blur)
 *    - Measurement falls within a reasonable plausibility gate (< 15" from current odometry)
 * 3. Soft exponential blend ensures zero jerky jumps in Pedro Pathing follower.
 */
@Config
class PoseFusionHelper(
    private val follower: Follower,
    private val aimingSubsystem: LimelightAimingSubsystem
) {

    companion object {
        /** Enable/Disable live vision fusion via FTC Dashboard */
        @JvmField var FUSION_ENABLED = true

        /** Maximum allowed difference between odometry and vision before rejecting as an outlier/glitch */
        @JvmField var MAX_PLAUSIBLE_DRIFT_INCHES = 12.0

        /** Ignore sub-quarter-inch micro-jitter when already converged */
        @JvmField var MIN_DRIFT_DEADBAND_INCHES = 0.25

        /** Base blending weight (0.0 = only odometry, 1.0 = instant snap to vision). 0.05 to 0.12 is optimal. */
        @JvmField var BASE_FUSION_WEIGHT = 0.08

        /** Maximum distance in inches to trust MegaTag updates */
        @JvmField var MAX_TRUSTED_DISTANCE_INCHES = 80.0

        /** Require multi-tag low-ambiguity solve and low chassis rotation rate to avoid PnP blur/flips */
        @JvmField var MIN_REQUIRED_TAG_COUNT = 2
        @JvmField var MAX_ALLOWED_AMBIGUITY_METERS = 0.15
        @JvmField var MAX_ANGULAR_SPEED_DEG_PER_SEC = 20.0

        /** Enable guarded Pinpoint-IMU + 16-tag cell-center fallback when < 2 tags are visible */
        @JvmField var ENABLE_SINGLE_TAG_IMU_FALLBACK = true
    }

    var lastVisionCorrectedX = 0.0
        private set
    var lastVisionCorrectedY = 0.0
        private set
    var totalCorrectionsCount = 0
        private set

    private var lastProcessedFrameTimestampMs: Double = Double.NaN

    /**
     * Smoothly blends high-confidence MegaTag1 (or guarded IMU-assisted 16-tag cell-center) `(X, Y)`
     * into Pedro Pathing while stationary in Autonomous, deduplicating camera frames so a single
     * 30–60 FPS frame is never applied multiple times and preserving 100% Pinpoint IMU heading authority.
     */
    @JvmOverloads
    fun update(angularVelDegPerSec: Double = 0.0) {
        if (!FUSION_ENABLED) return
        if (abs(angularVelDegPerSec) > MAX_ANGULAR_SPEED_DEG_PER_SEC) return

        val odoPose = follower.pose()
        val currentHeadingRad = odoPose.heading()
        val currentHeadingDeg = Math.toDegrees(currentHeadingRad)

        val visionEstimate = aimingSubsystem.getCachedVisionEstimate()
        val mt1Usable = visionEstimate != null &&
            visionEstimate.isValid &&
            visionEstimate.tagCount >= MIN_REQUIRED_TAG_COUNT &&
            visionEstimate.ambiguity <= MAX_ALLOWED_AMBIGUITY_METERS &&
            visionEstimate.avgDistInches > 0.0 &&
            visionEstimate.avgDistInches <= MAX_TRUSTED_DISTANCE_INCHES

        val visX: Double
        val visY: Double
        val visDist: Double
        val visTags: Int
        val frameTs: Double
        val weightScale: Double

        if (mt1Usable) {
            visX = visionEstimate.pose.x()
            visY = visionEstimate.pose.y()
            visDist = visionEstimate.avgDistInches
            visTags = visionEstimate.tagCount
            frameTs = visionEstimate.frameTimestampMs
            weightScale = 1.0
        } else if (ENABLE_SINGLE_TAG_IMU_FALLBACK) {
            val imuEst = aimingSubsystem.solveImuAssistedFieldPositionXY(currentHeadingDeg) ?: return
            if (imuEst.horizontalDistanceInches <= 0.0 || imuEst.horizontalDistanceInches > MAX_TRUSTED_DISTANCE_INCHES) return
            visX = imuEst.xInches
            visY = imuEst.yInches
            visDist = imuEst.horizontalDistanceInches
            visTags = imuEst.tagCount
            frameTs = imuEst.frameTimestampMs
            weightScale = if (imuEst.tagCount >= MIN_REQUIRED_TAG_COUNT) 1.0 else 0.50
        } else {
            return
        }

        // 1. Frame deduplication: never fuse the exact same Limelight camera frame multiple times!
        if (!frameTs.isNaN() && !lastProcessedFrameTimestampMs.isNaN() && frameTs == lastProcessedFrameTimestampMs) {
            return
        }
        if (!frameTs.isNaN()) {
            lastProcessedFrameTimestampMs = frameTs
        }

        if (visX !in 4.0..140.0 || visY !in 4.0..140.0) return

        // 2. Strict Autonomous Plausibility Gate (<= 12"): never risk large jumps near obstacles in Auto
        val driftDist = hypot(visX - odoPose.x(), visY - odoPose.y())
        if (driftDist < MIN_DRIFT_DEADBAND_INCHES || driftDist > MAX_PLAUSIBLE_DRIFT_INCHES) return

        // 3. Dynamic weight calculation: trust vision more when closer and seeing more tags
        val maxDist = MAX_TRUSTED_DISTANCE_INCHES.coerceAtLeast(24.0)
        val distanceFactor = (1.0 - (visDist / maxDist)).coerceIn(0.2, 1.0)
        val tagFactor = when {
            visTags >= 3 -> 1.0
            visTags == 2 -> 0.75
            else -> 0.55
        }
        val weight = (BASE_FUSION_WEIGHT * weightScale * distanceFactor * tagFactor).coerceIn(0.01, 0.18)

        // 4. Exponential moving blend on (X, Y) plane (keep Pinpoint gyro heading 100% intact)
        val fusedX = odoPose.x() * (1.0 - weight) + visX * weight
        val fusedY = odoPose.y() * (1.0 - weight) + visY * weight

        // 5. Update Pedro Pathing's active pose
        val fusedPose = Pose(fusedX, fusedY, currentHeadingRad)
        follower.setPose(fusedPose)

        lastVisionCorrectedX = fusedX
        lastVisionCorrectedY = fusedY
        totalCorrectionsCount++
    }
}
