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
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.sqrt

/**
 * Simple, robust Limelight 3A AprilTag detection subsystem.
 * Handles AprilTag presence and target detection without complex 3D pose/aiming loops.
 */
@Config
class LimelightAimingSubsystem(hardwareMap: HardwareMap, existingLimelight: Limelight3A? = null) {

    var limelight: Limelight3A? = existingLimelight

    companion object {
        @JvmField var PIPELINE_INDEX = 0 // Limelight pipeline number for AprilTags (36h11)
        val LIMELIGHT_NAMES = arrayOf("limelight", "limelight3a", "camera")

        // Physical camera mount offsets on chassis:
        // - Lateral Offset (X): 16 mm Left of center (+16.0 mm / +0.630 in)
        // - Longitudinal Offset (Y): Mounted at 4 inches back from the center of the robot (-4.0 in)
        // - Z Offset: Camera is 15 inches from ground
        // - Angle: Camera is mounted at a 120 degree angle
        @JvmField var CAMERA_OFFSET_X_MM = 16.0
        @JvmField var CAMERA_OFFSET_Y_INCHES = -4.0 // 4 inches back from robot center
        @JvmField var CAMERA_PITCH_DEGREES = 120.0
    }

    var isInitialized = false
        private set

    val visionLocalizer by lazy { MT1VisionLocalizer(limelight) }

    var latestDistanceInches: Double? = null
        private set

    /**
     * Calculates the horizontal planar distance from the robot's center (72, 72 is field center for hive)
     * using the 3D MegaTag1 botpose if available.
     * Hive center is at (72, 72) in Pedro coordinates.
     */
    fun getBotposeDistanceInches(): Double? {
        val estimate = visionLocalizer.update()
        if (estimate != null && estimate.isValid) {
            val dx = estimate.pose.x() - 72.0
            val dy = estimate.pose.y() - 72.0
            val dist = hypot(dx, dy)
            latestDistanceInches = dist
            return dist
        }

        // Fallback to raw Limelight result botpose if MT1VisionLocalizer didn't solve tilt
        val ll = limelight ?: return null
        val result = ll.latestResult ?: return null
        val botpose = result.botpose
        if (botpose != null && result.isValid) {
            val dist = hypot(botpose.position.x * 39.3701, botpose.position.y * 39.3701)
            latestDistanceInches = dist
            return dist
        }
        return null
    }

    /**
     * Gets the most accurate distance to target:
     * 1. MegaTag1 / botpose field calculation (if available)
     * 2. Direct single AprilTag 3D camera-space distance calculation
     * 3. Retained latest valid read distance
     */
    fun getEffectiveTargetDistance(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = true): Double? {
        val botposeDist = getBotposeDistanceInches()
        if (botposeDist != null && botposeDist > 0.0) {
            latestDistanceInches = botposeDist
            return botposeDist
        }

        val tag = getBestAprilTag(filterRange, ignoreUpsideDown)
        if (tag != null && tag.isValid && tag.distanceInches > 0.0) {
            latestDistanceInches = tag.distanceInches
            return tag.distanceInches
        }

        return latestDistanceInches
    }

    init {
        if (limelight != null) {
            isInitialized = true
            limelight?.pipelineSwitch(PIPELINE_INDEX)
        } else {
            for (name in LIMELIGHT_NAMES) {
                try {
                    limelight = hardwareMap[Limelight3A::class.java, name]?.apply {
                        setPollRateHz(100)
                        start()
                        pipelineSwitch(PIPELINE_INDEX)
                    }
                    if (limelight != null) {
                        isInitialized = true
                        break
                    }
                } catch (_: Exception) {
                    isInitialized = false
                }
            }
        }
    }

    data class AprilTagTarget(
        val id: Int,
        val txDegrees: Double,
        val distanceInches: Double,
        val isValid: Boolean,
        val isUpsideDown: Boolean = false,
        val rollDegrees: Double = 0.0,
        val pitchDegrees: Double = 0.0,
        val yawDegrees: Double = 0.0
    )

    /**
     * Queries Limelight for the best detected AprilTag using non-blocking, in-memory result parsing.
     * Evaluates detected fiducials instantly without network HTTP stalls.
     * Optionally filters fiducials by an allowed range of tag IDs and can ignore upside-down tags.
     */
    fun getBestAprilTag(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = false): AprilTagTarget? {
        val ll = limelight ?: return null
        val result = ll.latestResult ?: return null

        val fiducials = result.fiducialResults
        if (!fiducials.isNullOrEmpty()) {
            val validUprightTags = mutableListOf<AprilTagTarget>()

            for (fr in fiducials) {
                if (filterRange != null && fr.fiducialId !in filterRange) {
                    continue
                }
                val pose = fr.targetPoseCameraSpace
                val distInches = if (pose != null) {
                    // Convert camera-relative pose to robot center coordinates accounting for mounting offsets:
                    // Camera is mounted 4 inches back (-4.0") and 16mm (+0.630") Left of center, and 15 inches from ground
                    val camX_m = pose.position.x + (CAMERA_OFFSET_X_MM / 1000.0)
                    val camZ_m = pose.position.z + (CAMERA_OFFSET_Y_INCHES * 0.0254)
                    sqrt(camX_m * camX_m + pose.position.y * pose.position.y + camZ_m * camZ_m) * 39.3701
                } else {
                    0.0
                }

                // Correct horizontal angle (tx) to point through robot center rather than 16mm off-axis
                val correctedTx = if (pose != null && pose.position.z > 0.01) {
                    val camX_in = pose.position.x * 39.3701 + (CAMERA_OFFSET_X_MM / 25.4)
                    val camZ_in = pose.position.z * 39.3701 + CAMERA_OFFSET_Y_INCHES
                    Math.toDegrees(atan2(camX_in, camZ_in))
                } else {
                    fr.targetXDegrees
                }

                val rollDeg = pose?.orientation?.getRoll(AngleUnit.DEGREES) ?: 0.0
                val pitchDeg = pose?.orientation?.getPitch(AngleUnit.DEGREES) ?: 0.0
                val yawDeg = pose?.orientation?.getYaw(AngleUnit.DEGREES) ?: 0.0

                // In camera space, an upright AprilTag has roll ~ 0° (or within +/-60°).
                // If the Hive cell is flipped upside-down, roll or pitch inverts by ~180° (|angle| > 90°).
                val isUpsideDown = (pose != null) && (abs(rollDeg) > 90.0 || abs(pitchDeg) > 90.0)

                if (ignoreUpsideDown && isUpsideDown) {
                    continue
                }

                // Upwards/Higher Height filter:
                // In camera space (Y is down), a tag that is higher/elevated has a negative Y position (Y < 0.0).
                // When the cell is down/dropped, its relative height drops significantly.
                val isElevated = pose == null || pose.position.y <= 0.10 // Above ground level in camera space

                val currentTag = AprilTagTarget(
                    id = fr.fiducialId,
                    txDegrees = correctedTx,
                    distanceInches = distInches,
                    isValid = true,
                    isUpsideDown = isUpsideDown,
                    rollDegrees = rollDeg,
                    pitchDegrees = pitchDeg,
                    yawDegrees = yawDeg
                )

                // Only consider upright and elevated tags
                if (isElevated) {
                    validUprightTags.add(currentTag)
                }
            }

            // Aim at the geometric center (average tx) of all visible upright & elevated tags in the 4-tag cluster
            if (validUprightTags.isNotEmpty()) {
                val avgTx = validUprightTags.map { it.txDegrees }.average()
                val avgDist = validUprightTags.map { it.distanceInches }.average()
                val primaryId = validUprightTags.first().id

                return AprilTagTarget(
                    id = primaryId,
                    txDegrees = avgTx, // Perfectly centers the robot between the cluster
                    distanceInches = avgDist,
                    isValid = true,
                    isUpsideDown = false
                )
            }
        }

        // Fallback: If fiducials list is empty but result is valid (primary target tx/ty)
        if (result.isValid && filterRange == null) {
            return AprilTagTarget(
                id = -1,
                txDegrees = result.tx,
                distanceInches = 0.0,
                isValid = true
            )
        }

        return null
    }

    /**
     * Estimates the robot's heading in degrees based on detected AprilTag 3D/2D orientation.
     * Diagnostic telemetry ONLY — does NOT modify or override odometry pose.
     * Automatically ignores upside-down tags (roll or pitch > 90°).
     */
    fun estimateRobotHeadingDeg(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = true): Double? {
        val ll = limelight ?: return null
        val result = ll.latestResult ?: return null

        val fiducials = result.fiducialResults
        if (fiducials.isNullOrEmpty()) return null

        for (fr in fiducials) {
            val id = fr.fiducialId
            if (filterRange != null && id !in filterRange) continue
            val tagNormalDeg = when (id) {
                in 34..41 -> 270.0 // South-facing Audience Cluster (facing Y=0)
                in 30..33, in 42..45 -> 90.0 // North-facing Scoring Cluster (facing Y=144)
                else -> continue
            }

            val pose = fr.targetPoseCameraSpace
            if (pose != null) {
                val rollDeg = pose.orientation.getRoll(AngleUnit.DEGREES)
                val pitchDeg = pose.orientation.getPitch(AngleUnit.DEGREES)
                val isUpsideDown = abs(rollDeg) > 90.0 || abs(pitchDeg) > 90.0

                if (ignoreUpsideDown && isUpsideDown) {
                    continue
                }

                val yawDeg = pose.orientation.getYaw(AngleUnit.DEGREES)
                var estimatedHeading = tagNormalDeg + 180.0 - yawDeg
                while (estimatedHeading > 360.0) estimatedHeading -= 360.0
                while (estimatedHeading < 0.0) estimatedHeading += 360.0
                return estimatedHeading
            } else {
                if (ignoreUpsideDown) {
                    continue
                }
                val tx = fr.targetXDegrees
                val baseHeading = if (tagNormalDeg == 270.0) 90.0 else 270.0
                var estimatedHeading = baseHeading - tx
                while (estimatedHeading < 0.0) estimatedHeading += 360.0
                while (estimatedHeading >= 360.0) estimatedHeading -= 360.0
                return estimatedHeading
            }
        }
        return null
    }

    fun update(packet: TelemetryPacket?) {
        val target = getBestAprilTag()
        val estHeading = estimateRobotHeadingDeg()
        packet?.apply {
            put("Camera Initialized", if (isInitialized) 1 else 0)
            if (target != null && target.isValid) {
                put("AprilTag ID", target.id)
                put("AprilTag Distance (in)", target.distanceInches)
                put("AprilTag Offset (°)", target.txDegrees)
            }
            if (estHeading != null) {
                put("LL Estimated Heading (°)", estHeading)
            }
        }
    }

    fun stop() {
        try {
            limelight?.stop()
        } catch (_: Exception) {}
    }
}
