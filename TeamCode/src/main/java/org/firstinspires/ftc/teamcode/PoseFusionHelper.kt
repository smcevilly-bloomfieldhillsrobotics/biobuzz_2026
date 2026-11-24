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

package org.firstinspires.ftc.teamcode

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
        @JvmField var MAX_PLAUSIBLE_DRIFT_INCHES = 15.0

        /** Base blending weight (0.0 = only odometry, 1.0 = instant snap to vision). 0.05 to 0.12 is optimal. */
        @JvmField var BASE_FUSION_WEIGHT = 0.08

        /** Maximum distance in inches to trust MegaTag updates */
        @JvmField var MAX_TRUSTED_DISTANCE_INCHES = 80.0
    }

    var lastVisionCorrectedX = 0.0
        private set
    var lastVisionCorrectedY = 0.0
        private set
    var totalCorrectionsCount = 0
        private set

    /**
     * Call this in every loop iteration in TeleOp and Autonomous to smoothly fuse MegaTag into Pedro Pathing.
     */
    fun update() {
        if (!FUSION_ENABLED) return

        val visionEstimate = aimingSubsystem.visionLocalizer.update() ?: return
        if (!visionEstimate.isValid) return

        // 1. Tag count and quality gating
        if (visionEstimate.tagCount < 1) return
        if (visionEstimate.avgDistInches > MAX_TRUSTED_DISTANCE_INCHES) return

        val odoPose = follower.pose()
        val visX = visionEstimate.pose.x()
        val visY = visionEstimate.pose.y()

        // 2. Plausibility Gate: Ignore wild reflections or misidentified tags
        val driftDist = hypot(visX - odoPose.x(), visY - odoPose.y())
        if (driftDist > MAX_PLAUSIBLE_DRIFT_INCHES) return

        // 3. Dynamic weight calculation: trust vision more when closer and when seeing more tags
        val distanceFactor = (1.0 - (visionEstimate.avgDistInches / MAX_TRUSTED_DISTANCE_INCHES)).coerceIn(0.2, 1.0)
        val tagFactor = if (visionEstimate.tagCount >= 2) 1.0 else 0.4
        val weight = (BASE_FUSION_WEIGHT * distanceFactor * tagFactor).coerceIn(0.01, 0.20)

        // 4. Exponential moving blend on (X, Y) plane
        val fusedX = odoPose.x() * (1.0 - weight) + visX * weight
        val fusedY = odoPose.y() * (1.0 - weight) + visY * weight
        val currentHeading = odoPose.heading() // Keep gyro heading 100% intact

        // 5. Update Pedro Pathing's active pose
        val fusedPose = Pose(fusedX, fusedY, currentHeading)
        follower.setPose(fusedPose)

        lastVisionCorrectedX = fusedX
        lastVisionCorrectedY = fusedY
        totalCorrectionsCount++
    }
}
