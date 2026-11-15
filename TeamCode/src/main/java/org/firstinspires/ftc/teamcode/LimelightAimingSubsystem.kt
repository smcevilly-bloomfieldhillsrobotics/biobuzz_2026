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
    }

    var isInitialized = false
        private set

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
            var bestTag: AprilTagTarget? = null

            for (fr in fiducials) {
                if (filterRange != null && fr.fiducialId !in filterRange) {
                    continue
                }
                val pose = fr.targetPoseCameraSpace
                val distInches = if (pose != null) {
                    sqrt(pose.position.x * pose.position.x + pose.position.y * pose.position.y + pose.position.z * pose.position.z) * 39.3701
                } else {
                    0.0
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

                val currentTag = AprilTagTarget(
                    id = fr.fiducialId,
                    txDegrees = fr.targetXDegrees,
                    distanceInches = distInches,
                    isValid = true,
                    isUpsideDown = isUpsideDown,
                    rollDegrees = rollDeg,
                    pitchDegrees = pitchDeg,
                    yawDegrees = yawDeg
                )

                // Select tag closest to optical center (lowest tx magnitude)
                if (bestTag == null || abs(currentTag.txDegrees) < abs(bestTag.txDegrees)) {
                    bestTag = currentTag
                }
            }

            if (bestTag != null) return bestTag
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
