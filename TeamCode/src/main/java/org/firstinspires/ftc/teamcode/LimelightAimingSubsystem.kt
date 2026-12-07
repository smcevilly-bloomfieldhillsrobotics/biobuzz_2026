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
import com.qualcomm.hardware.limelightvision.LLResult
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

        // Physical camera mount offsets on chassis (looking forward along robot nose):
        // - Lateral Offset (X): 3.25 inches LEFT of robot center (-3.25 in; +X is right)
        // - Longitudinal Offset (Y): 4.0 inches BACK from robot center (-4.0 in; +Z is forward)
        // - Height (Z): 15.5 inches from floor
        // - Pitch: Tilted 30.0 degrees UPWARD from horizontal (120° from downward vertical)
        @JvmField var CAMERA_OFFSET_X_INCHES = -3.25
        @JvmField var CAMERA_OFFSET_X_MM = -3.25 * 25.4
        @JvmField var CAMERA_OFFSET_Y_INCHES = -4.0
        @JvmField var CAMERA_HEIGHT_INCHES = 15.5
        @JvmField var CAMERA_PITCH_UP_DEGREES = 30.0
        @JvmField var CAMERA_PITCH_DEGREES = 120.0

        // Elevation & cluster-projection tuning (tunable live on FTC Dashboard)
        @JvmField var MIN_ELEVATED_TAG_HEIGHT_INCHES = 39.5
        @JvmField var USE_CELL_CENTER_PROJECTION = true
        @JvmField var USE_2D_TX_FOR_LATERAL = true

        fun currentCameraMount(): AprilTagAimOptimizer.CameraMount =
            AprilTagAimOptimizer.CameraMount(
                offsetRightInches = CAMERA_OFFSET_X_INCHES,
                offsetForwardInches = CAMERA_OFFSET_Y_INCHES,
                heightInches = CAMERA_HEIGHT_INCHES,
                pitchUpDegrees = CAMERA_PITCH_UP_DEGREES
            )
    }

    var isInitialized = false
        private set

    val visionLocalizer by lazy { MT1VisionLocalizer(limelight) }

    var latestDistanceInches: Double? = null
        private set

    // Per-loop Limelight result cache so `Limelight3A.getLatestResult()` only parses JSON ONCE per loop
    private var cachedResult: LLResult? = null
    private var cachedResultNanos: Long = 0L
    private var hasExplicitRefresh: Boolean = false

    // Short 150ms hold buffer for TeleOp auto-aim so 1-frame 3D PnP glitches over tile seams don't chop rotation
    private var lastValidTag: AprilTagTarget? = null
    private var lastValidTagTimeMs: Long = 0L

    /**
     * Samples `limelight.latestResult` exactly once at the top of the control loop.
     */
    fun refresh() {
        hasExplicitRefresh = true
        cachedResult = limelight?.latestResult
        cachedResultNanos = System.nanoTime()
    }

    private fun readLatestResult(): LLResult? {
        val ll = limelight ?: return null
        val nowNanos = System.nanoTime()
        if (hasExplicitRefresh) {
            return cachedResult
        }
        // Fallback if caller didn't call refresh(): cache within a 4ms window to avoid back-to-back JSON parses
        if (cachedResult != null && (nowNanos - cachedResultNanos) in 0L..4_000_000L) {
            return cachedResult
        }
        cachedResult = ll.latestResult
        cachedResultNanos = nowNanos
        return cachedResult
    }

    /**
     * Calculates the horizontal aiming error angle (in degrees) to field center Hive (72, 72)
     * using the 3D MegaTag1 botpose position and heading.
     * Returns tx-equivalent degrees: positive when target is to the right of robot heading.
     */
    fun getBotposeAimingAngleDeg(): Double? {
        val result = readLatestResult()
        val estimate = visionLocalizer.update(result)
        if (estimate != null && estimate.isValid) {
            val robotX = estimate.pose.x()
            val robotY = estimate.pose.y()
            val robotHeadingRad = estimate.pose.heading()

            // Vector from robot center to Hive center (72, 72)
            val dx = 72.0 - robotX
            val dy = 72.0 - robotY
            val targetAngleRad = atan2(dy, dx)

            // Angle difference: targetAngle - robotHeading
            var diffRad = targetAngleRad - robotHeadingRad
            while (diffRad > Math.PI) diffRad -= 2.0 * Math.PI
            while (diffRad < -Math.PI) diffRad += 2.0 * Math.PI

            // In Limelight convention, positive tx is to the right.
            // In standard field coords: CCW is positive. If robot heading is to the right of target,
            // target is to the left (negative tx). So angle to target relative to robot:
            return -Math.toDegrees(diffRad)
        }

        // Fallback: raw Limelight result botpose
        if (result == null) return null
        val botpose = result.botpose
        if (botpose != null && result.isValid) {
            // botpose is in meters relative to field center (0,0)
            val robotX = botpose.position.x * 39.3701
            val robotY = botpose.position.y * 39.3701
            val robotYawRad = botpose.orientation.getYaw(AngleUnit.RADIANS)

            val dx = -robotX
            val dy = -robotY
            val targetAngleRad = atan2(dy, dx)
            var diffRad = targetAngleRad - robotYawRad
            while (diffRad > Math.PI) diffRad -= 2.0 * Math.PI
            while (diffRad < -Math.PI) diffRad += 2.0 * Math.PI
            return -Math.toDegrees(diffRad)
        }
        return null
    }

    /**
     * Gets the best aiming error angle in degrees:
     * 1. MegaTag1 / botpose angle to hive center (if available)
     * 2. Direct AprilTag horizontal offset (txDegrees)
     */
    fun getEffectiveAimingAngleDeg(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = true): Double? {
        val botposeAngle = getBotposeAimingAngleDeg()
        if (botposeAngle != null) {
            return botposeAngle
        }
        val tag = getBestAprilTag(filterRange, ignoreUpsideDown)
        return if (tag != null && tag.isValid) tag.txDegrees else null
    }

    /**
     * Gets the direct camera distance to target AprilTag:
     * 1. Direct single AprilTag 3D camera-space distance calculation
     * 2. Retained latest valid read distance as fallback
     */
    fun getEffectiveTargetDistance(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = true): Double? {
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
        val yawDegrees: Double = 0.0,
        val tagCount: Int = 1,
        val horizontalDistanceInches: Double = distanceInches,
        val frameTimestampMs: Double? = null,
        val totalLatencySec: Double = 0.0
    )

    data class SingleTagPoseSample(
        val id: Int,
        val isUprightElevated: Boolean,
        val cameraVerticalInches: Double? = null,
        val tyDegrees: Double? = null,
        val pitchDegrees: Double? = null,
        val rollDegrees: Double? = null
    )

    /**
     * Immutable snapshot of the alliance AprilTag cluster on the Center Hive used to detect
     * physical Hive tilting or tag state changes between autonomous cycles (`APRIL_TAG_MOVED`).
     */
    data class AllianceTagSnapshot(
        val hasUprightElevatedTag: Boolean,
        val hasAnyRawAllianceTag: Boolean = hasUprightElevatedTag,
        val cameraVerticalInches: Double? = null,
        val tyDegrees: Double? = null,
        val pitchDegrees: Double? = null,
        val rollDegrees: Double? = null,
        val hiveTiltDegrees: Double? = null,
        val tagsById: Map<Int, SingleTagPoseSample> = emptyMap()
    ) {
        /**
         * Option A — Returns true when the alliance AprilTag / Center Hive has physically moved
         * or flipped state relative to [baseline]:
         * 1. Upright-elevated visibility flipped (elevated tag dropped down, OR lowered tag rose into view),
         * 2. Raw alliance tag visibility flipped when no upright-elevated tag was initially present,
         * 3. Any matched fiducial ID shifted vertically >= [VERTICAL_SHIFT_THRESHOLD_IN], shifted vertical
         *    camera angle `ty` >= [TY_SHIFT_THRESHOLD_DEG], or tilted 3D pitch/roll >= [ORIENTATION_SHIFT_THRESHOLD_DEG],
         * 4. MegaTag1 Hive tilt angle shifted >= [HIVE_TILT_SHIFT_THRESHOLD_DEG].
         */
        fun hasMovedFrom(baseline: AllianceTagSnapshot): Boolean {
            if (hasUprightElevatedTag != baseline.hasUprightElevatedTag) return true
            if (!hasUprightElevatedTag && hasAnyRawAllianceTag != baseline.hasAnyRawAllianceTag) return true

            if (tagsById.isNotEmpty() && baseline.tagsById.isNotEmpty()) {
                for ((id, curTag) in tagsById) {
                    val baseTag = baseline.tagsById[id] ?: continue
                    if (curTag.isUprightElevated != baseTag.isUprightElevated) return true
                    if (curTag.cameraVerticalInches != null && baseTag.cameraVerticalInches != null &&
                        abs(curTag.cameraVerticalInches - baseTag.cameraVerticalInches) >= VERTICAL_SHIFT_THRESHOLD_IN
                    ) {
                        return true
                    }
                    if (curTag.tyDegrees != null && baseTag.tyDegrees != null &&
                        abs(curTag.tyDegrees - baseTag.tyDegrees) >= TY_SHIFT_THRESHOLD_DEG
                    ) {
                        return true
                    }
                    if (curTag.pitchDegrees != null && baseTag.pitchDegrees != null &&
                        angularDiffDeg(curTag.pitchDegrees, baseTag.pitchDegrees) >= ORIENTATION_SHIFT_THRESHOLD_DEG
                    ) {
                        return true
                    }
                    if (curTag.rollDegrees != null && baseTag.rollDegrees != null &&
                        angularDiffDeg(curTag.rollDegrees, baseTag.rollDegrees) >= ORIENTATION_SHIFT_THRESHOLD_DEG
                    ) {
                        return true
                    }
                }
            } else {
                if (cameraVerticalInches != null && baseline.cameraVerticalInches != null &&
                    abs(cameraVerticalInches - baseline.cameraVerticalInches) >= VERTICAL_SHIFT_THRESHOLD_IN
                ) {
                    return true
                }
                if (tyDegrees != null && baseline.tyDegrees != null &&
                    abs(tyDegrees - baseline.tyDegrees) >= TY_SHIFT_THRESHOLD_DEG
                ) {
                    return true
                }
                if (pitchDegrees != null && baseline.pitchDegrees != null &&
                    angularDiffDeg(pitchDegrees, baseline.pitchDegrees) >= ORIENTATION_SHIFT_THRESHOLD_DEG
                ) {
                    return true
                }
                if (rollDegrees != null && baseline.rollDegrees != null &&
                    angularDiffDeg(rollDegrees, baseline.rollDegrees) >= ORIENTATION_SHIFT_THRESHOLD_DEG
                ) {
                    return true
                }
            }

            if (hiveTiltDegrees != null && baseline.hiveTiltDegrees != null &&
                abs(hiveTiltDegrees - baseline.hiveTiltDegrees) >= HIVE_TILT_SHIFT_THRESHOLD_DEG
            ) {
                return true
            }
            return false
        }

        companion object {
            const val VERTICAL_SHIFT_THRESHOLD_IN = 2.5
            const val TY_SHIFT_THRESHOLD_DEG = 3.5
            const val ORIENTATION_SHIFT_THRESHOLD_DEG = 6.0
            const val HIVE_TILT_SHIFT_THRESHOLD_DEG = 5.0

            private fun angularDiffDeg(a: Double, b: Double): Double {
                var d = (a - b) % 360.0
                if (d > 180.0) d -= 360.0
                if (d < -180.0) d += 360.0
                return abs(d)
            }
        }
    }

    /**
     * Captures a full per-fiducial 3D/2D snapshot of all detected alliance AprilTags in [filterRange]
     * (including lowered or tilted tags) so between-cycle `APRIL_TAG_MOVED` gates can reliably detect
     * physical Hive movement in either direction without false triggers from peripheral cluster dropouts.
     */
    fun captureAllianceTagSnapshot(filterRange: IntRange? = null): AllianceTagSnapshot {
        val result = readLatestResult()
            ?: return AllianceTagSnapshot(hasUprightElevatedTag = false, hasAnyRawAllianceTag = false)

        val fiducials = result.fiducialResults
        val matchedSamples = LinkedHashMap<Int, SingleTagPoseSample>()
        val mount = currentCameraMount()
        if (!fiducials.isNullOrEmpty()) {
            for (fr in fiducials) {
                if (filterRange != null && fr.fiducialId !in filterRange) continue
                val pose = fr.targetPoseCameraSpace
                val rollDeg = pose?.orientation?.getRoll(AngleUnit.DEGREES)
                val pitchDeg = pose?.orientation?.getPitch(AngleUnit.DEGREES)
                val yawDeg = pose?.orientation?.getYaw(AngleUnit.DEGREES) ?: 0.0
                val sample = AprilTagAimOptimizer.RawFiducialSample(
                    id = fr.fiducialId,
                    tx2dDegrees = fr.targetXDegrees,
                    ty2dDegrees = fr.targetYDegrees,
                    targetArea = fr.targetArea,
                    camXInches = pose?.let { it.position.x * AprilTagAimOptimizer.METERS_TO_INCHES },
                    camYInches = pose?.let { it.position.y * AprilTagAimOptimizer.METERS_TO_INCHES },
                    camZInches = pose?.let { it.position.z * AprilTagAimOptimizer.METERS_TO_INCHES },
                    rollDegrees = rollDeg ?: 0.0,
                    pitchDegrees = pitchDeg ?: 0.0,
                    yawDegrees = yawDeg
                )
                val projected = AprilTagAimOptimizer.projectTag(
                    sample = sample,
                    mount = mount,
                    minElevatedHeightInches = MIN_ELEVATED_TAG_HEIGHT_INCHES,
                    useCellCenterProjection = USE_CELL_CENTER_PROJECTION,
                    use2dTxForLateral = USE_2D_TX_FOR_LATERAL
                )
                val isUprightElevated = !projected.isUpsideDown && projected.isElevated
                val camVertIn = pose?.let { it.position.y * AprilTagAimOptimizer.METERS_TO_INCHES }

                matchedSamples[fr.fiducialId] = SingleTagPoseSample(
                    id = fr.fiducialId,
                    isUprightElevated = isUprightElevated,
                    cameraVerticalInches = camVertIn,
                    tyDegrees = fr.targetYDegrees,
                    pitchDegrees = pitchDeg,
                    rollDegrees = rollDeg
                )
            }
        }

        if (matchedSamples.isEmpty()) {
            val fallbackVisible = result.isValid && filterRange == null
            return AllianceTagSnapshot(
                hasUprightElevatedTag = fallbackVisible,
                hasAnyRawAllianceTag = fallbackVisible,
                tyDegrees = if (fallbackVisible) result.ty else null
            )
        }

        val uprightList = matchedSamples.values.filter { it.isUprightElevated }
        val refList = uprightList.ifEmpty { matchedSamples.values.toList() }
        val vertValues = refList.mapNotNull { it.cameraVerticalInches }
        val tyValues = refList.mapNotNull { it.tyDegrees }
        val pitchValues = refList.mapNotNull { it.pitchDegrees }
        val rollValues = refList.mapNotNull { it.rollDegrees }

        val mt1Est = visionLocalizer.update(result)
        val reliableHiveTilt = if (mt1Est != null && mt1Est.isValid && mt1Est.tagCount >= 2 && mt1Est.ambiguity < 0.15) {
            mt1Est.hiveAngleDeg
        } else {
            null
        }

        return AllianceTagSnapshot(
            hasUprightElevatedTag = uprightList.isNotEmpty(),
            hasAnyRawAllianceTag = true,
            cameraVerticalInches = if (vertValues.isNotEmpty()) vertValues.average() else null,
            tyDegrees = if (tyValues.isNotEmpty()) tyValues.average() else null,
            pitchDegrees = if (pitchValues.isNotEmpty()) pitchValues.average() else null,
            rollDegrees = if (rollValues.isNotEmpty()) rollValues.average() else null,
            hiveTiltDegrees = reliableHiveTilt,
            tagsById = matchedSamples
        )
    }

    /**
     * Queries Limelight for the best detected AprilTag using non-blocking, in-memory result parsing.
     * Evaluates detected fiducials instantly without network HTTP stalls.
     * Optionally filters fiducials by an allowed range of tag IDs and can ignore upside-down tags.
     */
    fun getBestAprilTag(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = false): AprilTagTarget? {
        val result = readLatestResult() ?: return null
        val frameTimestampMs = result.timestamp
        val totalLatencySec = ((result.captureLatency + result.targetingLatency + result.staleness) / 1000.0)
            .coerceIn(0.0, 0.12)

        val fiducials = result.fiducialResults
        if (!fiducials.isNullOrEmpty()) {
            val samples = fiducials.mapNotNull { fr ->
                if (filterRange != null && fr.fiducialId !in filterRange) return@mapNotNull null
                val pose = fr.targetPoseCameraSpace
                AprilTagAimOptimizer.RawFiducialSample(
                    id = fr.fiducialId,
                    tx2dDegrees = fr.targetXDegrees,
                    ty2dDegrees = fr.targetYDegrees,
                    targetArea = fr.targetArea,
                    camXInches = pose?.let { it.position.x * AprilTagAimOptimizer.METERS_TO_INCHES },
                    camYInches = pose?.let { it.position.y * AprilTagAimOptimizer.METERS_TO_INCHES },
                    camZInches = pose?.let { it.position.z * AprilTagAimOptimizer.METERS_TO_INCHES },
                    rollDegrees = pose?.orientation?.getRoll(AngleUnit.DEGREES) ?: 0.0,
                    pitchDegrees = pose?.orientation?.getPitch(AngleUnit.DEGREES) ?: 0.0,
                    yawDegrees = pose?.orientation?.getYaw(AngleUnit.DEGREES) ?: 0.0
                )
            }

            val fused = AprilTagAimOptimizer.fuseCluster(
                samples = samples,
                filterRange = filterRange,
                ignoreUpsideDown = ignoreUpsideDown,
                mount = currentCameraMount(),
                minElevatedHeightInches = MIN_ELEVATED_TAG_HEIGHT_INCHES,
                useCellCenterProjection = USE_CELL_CENTER_PROJECTION,
                use2dTxForLateral = USE_2D_TX_FOR_LATERAL
            )

            if (fused != null) {
                if (fused.distanceInches > 0.0) {
                    latestDistanceInches = fused.distanceInches
                }
                return AprilTagTarget(
                    id = fused.primaryId,
                    txDegrees = fused.txDegrees,
                    distanceInches = fused.distanceInches,
                    isValid = true,
                    isUpsideDown = false,
                    rollDegrees = fused.rollDegrees,
                    pitchDegrees = fused.pitchDegrees,
                    yawDegrees = fused.yawDegrees,
                    tagCount = fused.tagCount,
                    horizontalDistanceInches = fused.horizontalDistanceInches,
                    frameTimestampMs = frameTimestampMs,
                    totalLatencySec = totalLatencySec
                )
            }
        }

        // Fallback: If fiducials list is empty but result is valid (primary target tx/ty)
        if (result.isValid && filterRange == null) {
            return AprilTagTarget(
                id = -1,
                txDegrees = result.tx,
                distanceInches = 0.0,
                isValid = true,
                frameTimestampMs = frameTimestampMs,
                totalLatencySec = totalLatencySec
            )
        }

        return null
    }

    /**
     * Returns the current valid AprilTag, or retains the last valid upright alliance tag for up to
     * [holdMs] (default 150ms) so momentary 1-2 frame 3D PnP glitches while driving over tile seams
     * do not chop TeleOp auto-aim rotation on and off.
     */
    fun getStableAprilTag(
        filterRange: IntRange? = null,
        ignoreUpsideDown: Boolean = true,
        holdMs: Long = 150L
    ): AprilTagTarget? {
        val nowMs = System.currentTimeMillis()
        val live = getBestAprilTag(filterRange, ignoreUpsideDown)
        if (live != null && live.isValid) {
            lastValidTag = live
            lastValidTagTimeMs = nowMs
            if (live.distanceInches > 0.0) {
                latestDistanceInches = live.distanceInches
            }
            return live
        }
        val prev = lastValidTag
        if (prev != null && (nowMs - lastValidTagTimeMs) in 0L..holdMs &&
            (filterRange == null || prev.id in filterRange)
        ) {
            return prev
        }
        return null
    }

    /**
     * Estimates the robot's heading in degrees based on detected AprilTag 3D/2D orientation.
     * Diagnostic telemetry ONLY — does NOT modify or override odometry pose.
     * Automatically ignores upside-down tags (roll or pitch > 90°).
     */
    fun estimateRobotHeadingDeg(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = true): Double? {
        val result = readLatestResult() ?: return null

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
        refresh()
        if (packet == null) return
        val target = getBestAprilTag()
        val estHeading = estimateRobotHeadingDeg()
        packet.apply {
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
