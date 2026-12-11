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
        @JvmField var POLLEN_BALL_PIPELINE_INDEX = 1 // Limelight color pipeline for Yellow (Pollen) balls
        @JvmField var NECTAR_BALL_PIPELINE_INDEX = 2 // Limelight color pipeline for Red (Nectar) balls
        val LIMELIGHT_NAMES = arrayOf("limelight", "limelight3a", "camera")

        // Physical camera mount offsets on chassis (looking forward along robot nose):
        // - Lateral Offset (X): 2.375 inches RIGHT of robot center (+2.375 in; +X is right)
        //   (Robot width 17.5", camera width 2.75", camera right edge 5.0" left of robot right edge)
        // - Longitudinal Offset (Y): 2.94 inches BACK from robot center (-2.94 in; +Z is forward)
        //   (Robot length 16.75", camera top edge 5.0" from rear bumper, tilted 30° up -> lens center ~5.44" from back)
        // - Height (Z): 15.5 inches from floor
        // - Pitch: Tilted 30.0 degrees UPWARD from horizontal (120° from downward vertical)
        @JvmField var CAMERA_OFFSET_X_INCHES = 2.375
        @JvmField var CAMERA_OFFSET_X_MM = 2.375 * 25.4
        @JvmField var CAMERA_OFFSET_Y_INCHES = -2.94
        @JvmField var CAMERA_HEIGHT_INCHES = 15.5
        @JvmField var CAMERA_PITCH_UP_DEGREES = 30.0
        @JvmField var CAMERA_PITCH_DEGREES = 120.0

        // Elevation & cluster-projection tuning (tunable live on FTC Dashboard)
        @JvmField var USE_LIMELIGHT_BOTPOSE = false
        @JvmField var MIN_ELEVATED_TAG_HEIGHT_INCHES = 39.5
        @JvmField var USE_CELL_CENTER_PROJECTION = true
        @JvmField var USE_2D_TX_FOR_LATERAL = true
        @JvmField var USE_NO_CROSSHAIR_TX = true
        @JvmField var USE_PITCH_INVARIANT_DISTANCE = true
        @JvmField var TIPPED_UP_TAG_HEIGHT_INCHES = AprilTagAimOptimizer.DEFAULT_TIPPED_UP_HEIGHT_INCHES
        @JvmField var TIPPED_DOWN_TAG_HEIGHT_INCHES = AprilTagAimOptimizer.DEFAULT_TIPPED_DOWN_HEIGHT_INCHES
        @JvmField var TIPPED_UP_HIVE_TARGET_HEIGHT_INCHES = AprilTagAimOptimizer.HIVE_TIPPED_UP_ENTRY_SWEET_SPOT_HEIGHT_INCHES
        @JvmField var TIPPED_DOWN_HIVE_TARGET_HEIGHT_INCHES = AprilTagAimOptimizer.HIVE_TIPPED_DOWN_ENTRY_SWEET_SPOT_HEIGHT_INCHES
        @JvmField var TIPPED_UP_HIVE_ENTRY_MIN_HEIGHT_INCHES = AprilTagAimOptimizer.HIVE_TIPPED_UP_ENTRY_MIN_HEIGHT_INCHES
        @JvmField var TIPPED_UP_HIVE_ENTRY_MAX_HEIGHT_INCHES = AprilTagAimOptimizer.HIVE_TIPPED_UP_ENTRY_MAX_HEIGHT_INCHES
        @JvmField var DISTANCE_3D_REFERENCE_HEIGHT_INCHES = CAMERA_HEIGHT_INCHES

        fun effectiveTarget3dHeightForState(state: HiveCellState): Double =
            if (state == HiveCellState.TIPPED_UP) {
                TIPPED_UP_HIVE_TARGET_HEIGHT_INCHES.takeIf { it.isFinite() && it > 0.0 } ?: TIPPED_UP_TAG_HEIGHT_INCHES
            } else {
                TIPPED_DOWN_HIVE_TARGET_HEIGHT_INCHES.takeIf { it.isFinite() && it > 0.0 } ?: TIPPED_DOWN_TAG_HEIGHT_INCHES
            }

        @JvmStatic
        @JvmOverloads
        fun compute3dSlantDistanceFromHorizontal(
            horizontalDistanceInches: Double,
            state: HiveCellState = HiveCellState.TIPPED_UP
        ): Double = AprilTagAimOptimizer.compute3dSlantDistanceInches(
            horizontalDistanceInches = horizontalDistanceInches,
            targetHeightInches = effectiveTarget3dHeightForState(state),
            referenceHeightInches = DISTANCE_3D_REFERENCE_HEIGHT_INCHES
        )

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

    /**
     * Updates and returns the tilt-compensated MegaTag1 [MT1VisionLocalizer.VisionEstimate]
     * using the current loop's cached [LLResult] when [USE_LIMELIGHT_BOTPOSE] is explicitly enabled;
     * returns `null` by default so all localization & aiming run on the pure-Kotlin solver.
     */
    fun getCachedVisionEstimate(): MT1VisionLocalizer.VisionEstimate? =
        if (USE_LIMELIGHT_BOTPOSE) visionLocalizer.update(readLatestResult()) else null

    /**
     * Pure-Kotlin multi-tag (`2+` tags on a Hive face) 3-DOF `(X, Y, Heading)` cold-start pose solver
     * for standalone TeleOp localization without relying on Limelight's internal `.fmap` `botpose`.
     */
    fun solveKotlinColdStartVisionEstimate(): MT1VisionLocalizer.VisionEstimate? {
        val samples = getRawHiveFiducialSamples()
        if (samples.size < 2) return null
        val timing = getCachedFrameTiming()
        val solved = AprilTagAimOptimizer.solveKotlinColdStartPose(
            samples = samples,
            mount = currentCameraMount(),
            tippedUpHeightInches = TIPPED_UP_TAG_HEIGHT_INCHES,
            tippedDownHeightInches = TIPPED_DOWN_TAG_HEIGHT_INCHES,
            frameTimestampMs = timing?.first ?: Double.NaN,
            totalLatencySec = timing?.second ?: 0.0
        ) ?: return null

        val pose = com.pedropathing.math.Pose(
            solved.xInches,
            solved.yInches,
            Math.toRadians(solved.headingDeg)
        )
        val isAudienceFace = (solved.faceGroup == 1 || solved.faceGroup == 2)
        val mappedHiveState = when {
            isAudienceFace && solved.hiveState == HiveCellState.TIPPED_UP -> MT1VisionLocalizer.HiveState.AUDIENCE_UP
            isAudienceFace && solved.hiveState == HiveCellState.TIPPED_DOWN -> MT1VisionLocalizer.HiveState.AUDIENCE_DOWN
            !isAudienceFace && solved.hiveState == HiveCellState.TIPPED_UP -> MT1VisionLocalizer.HiveState.AUDIENCE_DOWN
            else -> MT1VisionLocalizer.HiveState.AUDIENCE_UP
        }
        val signedTilt = if (mappedHiveState == MT1VisionLocalizer.HiveState.AUDIENCE_UP) 27.0 else -27.0
        return MT1VisionLocalizer.VisionEstimate(
            pose = pose,
            rawPose = pose,
            hiveAngleDeg = signedTilt,
            hiveState = mappedHiveState,
            tagCount = solved.tagCount,
            avgDistInches = solved.horizontalDistanceInches,
            ambiguity = 0.03,
            isValid = true,
            frameTimestampMs = solved.frameTimestampMs,
            totalLatencySec = solved.totalLatencySec
        )
    }

    /**
     * Returns `(frameTimestampMs, totalLatencySec)` for the current loop's cached [LLResult],
     * or `null` if no fresh non-stale result is available.
     */
    fun getCachedFrameTiming(): Pair<Double, Double>? {
        val result = readLatestResult() ?: return null
        if (!result.isValid) return null
        if (result.controlHubTimeStamp > 0L && result.staleness > MT1VisionLocalizer.MAX_STALENESS_MS) {
            return null
        }
        val ts = if (result.timestamp > 0.0) {
            result.timestamp
        } else if (result.controlHubTimeStamp > 0L) {
            result.controlHubTimeStamp.toDouble()
        } else {
            Double.NaN
        }
        val stalenessMs = if (result.controlHubTimeStamp > 0L) result.staleness.coerceAtLeast(0L) else 0L
        val latencySec = ((result.captureLatency + result.targetingLatency + stalenessMs) / 1000.0)
            .coerceIn(0.0, 0.15)
        return Pair(ts, latencySec)
    }

    /**
     * Returns all raw Center Hive fiducial observations (`30..45`) from the current loop's cached
     * [LLResult] (including `TIPPED_DOWN` and both alliances' tags) for `INIT` start-slot detection.
     */
    fun getRawHiveFiducialSamples(): List<AprilTagAimOptimizer.RawFiducialSample> {
        val result = readLatestResult() ?: return emptyList()
        if (!result.isValid) return emptyList()
        if (result.controlHubTimeStamp > 0L && result.staleness > MT1VisionLocalizer.MAX_STALENESS_MS) {
            return emptyList()
        }
        val fiducials = result.fiducialResults
        if (fiducials.isNullOrEmpty()) return emptyList()

        return fiducials.mapNotNull { fr ->
            if (fr.fiducialId !in 30..45) return@mapNotNull null
            val pose = fr.targetPoseCameraSpace
            AprilTagAimOptimizer.RawFiducialSample(
                id = fr.fiducialId,
                tx2dDegrees = preferred2dTxDegrees(fr),
                ty2dDegrees = preferred2dTyDegrees(fr),
                targetArea = fr.targetArea,
                camXInches = pose?.let { it.position.x * AprilTagAimOptimizer.METERS_TO_INCHES },
                camYInches = pose?.let { it.position.y * AprilTagAimOptimizer.METERS_TO_INCHES },
                camZInches = pose?.let { it.position.z * AprilTagAimOptimizer.METERS_TO_INCHES },
                rollDegrees = pose?.orientation?.getRoll(AngleUnit.DEGREES) ?: 0.0,
                pitchDegrees = pose?.orientation?.getPitch(AngleUnit.DEGREES) ?: 0.0,
                yawDegrees = pose?.orientation?.getYaw(AngleUnit.DEGREES) ?: 0.0
            )
        }
    }

    /**
     * Solves global robot `(X, Y)` in Pedro Pathing coordinates across ALL 16 Center Hive tags
     * (`30..45`, including opponent and `TIPPED_DOWN` faces, down to 1 visible tag) using the
     * robot's Pinpoint IMU field heading at frame capture time [headingAtCaptureDeg].
     */
    fun solveImuAssistedFieldPositionXY(headingAtCaptureDeg: Double): AprilTagAimOptimizer.ImuAssistedPoseEstimate? {
        val result = readLatestResult() ?: return null
        if (!result.isValid) return null
        if (result.controlHubTimeStamp > 0L && result.staleness > MT1VisionLocalizer.MAX_STALENESS_MS) {
            return null
        }
        val fiducials = result.fiducialResults
        if (fiducials.isNullOrEmpty()) return null

        val timing = getCachedFrameTiming()
        val samples = fiducials.mapNotNull { fr ->
            if (fr.fiducialId !in 30..45) return@mapNotNull null
            val pose = fr.targetPoseCameraSpace
            AprilTagAimOptimizer.RawFiducialSample(
                id = fr.fiducialId,
                tx2dDegrees = preferred2dTxDegrees(fr),
                ty2dDegrees = preferred2dTyDegrees(fr),
                targetArea = fr.targetArea,
                camXInches = pose?.let { it.position.x * AprilTagAimOptimizer.METERS_TO_INCHES },
                camYInches = pose?.let { it.position.y * AprilTagAimOptimizer.METERS_TO_INCHES },
                camZInches = pose?.let { it.position.z * AprilTagAimOptimizer.METERS_TO_INCHES },
                rollDegrees = pose?.orientation?.getRoll(AngleUnit.DEGREES) ?: 0.0,
                pitchDegrees = pose?.orientation?.getPitch(AngleUnit.DEGREES) ?: 0.0,
                yawDegrees = pose?.orientation?.getYaw(AngleUnit.DEGREES) ?: 0.0
            )
        }
        if (samples.isEmpty()) return null

        val mt1Est = if (USE_LIMELIGHT_BOTPOSE) visionLocalizer.update(result) else null
        val reliableTilt = if (mt1Est != null && mt1Est.isValid && mt1Est.tagCount >= 2 && mt1Est.ambiguity < 0.15) {
            mt1Est.hiveAngleDeg
        } else null

        return AprilTagAimOptimizer.solveImuAssistedPositionXY(
            samples = samples,
            headingAtCaptureDeg = headingAtCaptureDeg,
            mount = currentCameraMount(),
            tippedUpHeightInches = TIPPED_UP_TAG_HEIGHT_INCHES,
            tippedDownHeightInches = TIPPED_DOWN_TAG_HEIGHT_INCHES,
            mt1HiveAngleDeg = reliableTilt,
            frameTimestampMs = timing?.first ?: Double.NaN,
            totalLatencySec = timing?.second ?: 0.0
        )
    }

    var latestDistanceInches: Double? = null
        private set

    var latestHorizontalDistanceInches: Double? = null
        private set

    var latestTagHeightInches: Double? = null
        private set

    var latestHiveState: HiveCellState = HiveCellState.TIPPED_UP
        private set

    private val radialDistanceFilter = AprilTagAimOptimizer.RadialDistanceFilter()

    // Per-loop Limelight result cache so `Limelight3A.getLatestResult()` only parses JSON ONCE per loop
    private var cachedResult: LLResult? = null
    private var cachedResultNanos: Long = 0L
    private var hasExplicitRefresh: Boolean = false

    // Per-frame memoized cluster projection so multiple hooks in the same loop share one fused result
    private var memoizedBestResultRef: LLResult? = null
    private var memoizedBestRange: IntRange? = null
    private var memoizedBestIgnoreUpsideDown: Boolean = false
    private var hasMemoizedBestTag: Boolean = false
    private var memoizedBestTag: AprilTagTarget? = null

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
        hasMemoizedBestTag = false
        memoizedBestResultRef = null
    }

    var requestedPipelineIndex: Int = PIPELINE_INDEX
        private set

    /**
     * Non-blocking Limelight pipeline switch (`0` = AprilTags, `1` = Yellow Pollen, `2` = Red Nectar).
     */
    fun switchToPipeline(pipelineIndex: Int) {
        requestedPipelineIndex = pipelineIndex
        hasMemoizedBestTag = false
        memoizedBestResultRef = null
        try {
            limelight?.pipelineSwitch(pipelineIndex)
        } catch (_: Exception) {
        }
    }

    /**
     * Restores the primary AprilTag Fiducial pipeline ([PIPELINE_INDEX] = 0).
     */
    fun restoreAprilTagPipeline() {
        switchToPipeline(PIPELINE_INDEX)
    }

    /**
     * Returns the pipeline index reported by the latest valid non-stale [LLResult], or `null` if unavailable.
     */
    fun getReportedPipelineIndex(): Int? {
        val result = readLatestResult() ?: return null
        if (result.controlHubTimeStamp > 0L && result.staleness > MT1VisionLocalizer.MAX_STALENESS_MS) {
            return null
        }
        return result.pipelineIndex
    }

    /**
     * Extracts all 2D color/blob detections `(txDeg, tyDeg, taPercent)` from the active Color pipeline
     * (`Pipeline 1` = Yellow Pollen or `Pipeline 2` = Red Nectar).
     * Rejects stale frames or frames still carrying a different [expectedPipelineIndex] (e.g., Pipeline 0).
     */
    fun getColorBlobSamples(expectedPipelineIndex: Int? = null): List<BallApexAutoTuner.ColorBlobSample> {
        val result = readLatestResult() ?: return emptyList()
        if (result.controlHubTimeStamp > 0L && result.staleness > MT1VisionLocalizer.MAX_STALENESS_MS) {
            return emptyList()
        }
        if (expectedPipelineIndex != null && result.pipelineIndex != expectedPipelineIndex) {
            return emptyList()
        }
        val colors = result.colorResults
        if (!colors.isNullOrEmpty()) {
            return colors.mapNotNull { cr ->
                // Per-target "ta" in the Limelight JSON is a FRACTION of the image (0..1), measured live
                // on this camera (e.g. 0.0005), while BallApexAutoTuner works in PERCENT (0..100).
                val area = cr.targetArea * 100.0
                if (!area.isFinite() || area <= 0.0) return@mapNotNull null
                val tx = if (USE_NO_CROSSHAIR_TX) {
                    val nc = cr.targetXDegreesNoCrosshair
                    if (nc != 0.0 || cr.targetXDegrees == 0.0) nc else cr.targetXDegrees
                } else {
                    cr.targetXDegrees
                }
                val ty = if (USE_NO_CROSSHAIR_TX) {
                    val nc = cr.targetYDegreesNoCrosshair
                    if (nc != 0.0 || cr.targetYDegrees == 0.0) nc else cr.targetYDegrees
                } else {
                    cr.targetYDegrees
                }
                BallApexAutoTuner.ColorBlobSample(
                    txDegrees = tx,
                    tyDegrees = ty,
                    areaPercent = area
                )
            }
        }
        if (result.isValid && result.ta > 0.0) {
            val tx = if (USE_NO_CROSSHAIR_TX && (result.txNC != 0.0 || result.tx == 0.0)) result.txNC else result.tx
            val ty = if (USE_NO_CROSSHAIR_TX && (result.tyNC != 0.0 || result.ty == 0.0)) result.tyNC else result.ty
            return listOf(
                BallApexAutoTuner.ColorBlobSample(
                    txDegrees = tx,
                    tyDegrees = ty,
                    areaPercent = result.ta
                )
            )
        }
        return emptyList()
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
        if (!USE_LIMELIGHT_BOTPOSE) return null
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
     * Gets the horizontal floor distance (in inches, robot center to AprilTag cluster plumb-line):
     * 1. Direct pitch-corrected horizontal floor distance
     * 2. Retained latest valid horizontal floor distance as fallback
     */
    fun getEffectiveHorizontalDistance(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = true): Double? {
        val tag = getBestAprilTag(filterRange, ignoreUpsideDown)
        if (tag != null && tag.isValid && tag.horizontalDistanceInches > 0.0) {
            latestHorizontalDistanceInches = tag.horizontalDistanceInches
            if (tag.avgTagHeightInches != null) {
                latestTagHeightInches = tag.avgTagHeightInches
            }
            return tag.horizontalDistanceInches
        }
        return latestHorizontalDistanceInches
    }

    /**
     * Gets the pitch-corrected AprilTag cluster height above the floor (in inches), used to detect
     * upward Hive tipping and boost flywheel velocity accordingly.
     */
    fun getEffectiveTagHeightInches(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = true): Double? {
        val tag = getBestAprilTag(filterRange, ignoreUpsideDown)
        if (tag != null && tag.isValid && tag.avgTagHeightInches != null) {
            latestTagHeightInches = tag.avgTagHeightInches
            return tag.avgTagHeightInches
        }
        return latestTagHeightInches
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
            if (tag.horizontalDistanceInches > 0.0) {
                latestHorizontalDistanceInches = tag.horizontalDistanceInches
            }
            if (tag.avgTagHeightInches != null) {
                latestTagHeightInches = tag.avgTagHeightInches
            }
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
        val avgTagHeightInches: Double? = null,
        val frameTimestampMs: Double? = null,
        val totalLatencySec: Double = 0.0,
        val hiveState: HiveCellState = HiveCellState.TIPPED_UP,
        val mt1HorizontalDistanceInches: Double? = null,
        val mt1HiveTiltDegrees: Double? = null,
        val avgCamSlantDistanceInches: Double = 0.0,
        val avgTy2dDegrees: Double = 0.0
    )

    private fun preferred2dTxDegrees(fr: com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult): Double {
        if (!USE_NO_CROSSHAIR_TX) return fr.targetXDegrees
        val noCross = fr.targetXDegreesNoCrosshair
        return if (noCross != 0.0 || fr.targetXDegrees == 0.0) noCross else fr.targetXDegrees
    }

    private fun preferred2dTyDegrees(fr: com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult): Double {
        if (!USE_NO_CROSSHAIR_TX) return fr.targetYDegrees
        val noCross = fr.targetYDegreesNoCrosshair
        return if (noCross != 0.0 || fr.targetYDegrees == 0.0) noCross else fr.targetYDegrees
    }

    data class SingleTagPoseSample(
        val id: Int,
        val isUprightElevated: Boolean,
        val cameraVerticalInches: Double? = null,
        val tyDegrees: Double? = null,
        val pitchDegrees: Double? = null,
        val rollDegrees: Double? = null,
        val floorHeightInches: Double? = null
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
        val tagsById: Map<Int, SingleTagPoseSample> = emptyMap(),
        val floorHeightInches: Double? = null
    ) {
        /**
         * Option A — Returns true when the alliance AprilTag / Center Hive has physically moved
         * or flipped state relative to [baseline]:
         * 1. Upright-elevated visibility flipped (elevated tag dropped down, OR lowered tag rose into view),
         * 2. Raw alliance tag visibility flipped when no upright-elevated tag was initially present,
         * 3. Any matched fiducial ID shifted floor height (or vertical camera pos) >= [VERTICAL_SHIFT_THRESHOLD_IN],
         *    shifted vertical camera angle `ty` >= [TY_SHIFT_THRESHOLD_DEG], or tilted 3D pitch/roll >=
         *    orientation threshold ([SINGLE_TAG_ORIENTATION_SHIFT_THRESHOLD_DEG] when only 1 tag is visible,
         *    [ORIENTATION_SHIFT_THRESHOLD_DEG] when 2+ tags confirm),
         * 4. MegaTag1 Hive tilt angle shifted >= [HIVE_TILT_SHIFT_THRESHOLD_DEG].
         */
        fun hasMovedFrom(baseline: AllianceTagSnapshot): Boolean {
            if (hasUprightElevatedTag != baseline.hasUprightElevatedTag) return true
            if (!hasUprightElevatedTag && hasAnyRawAllianceTag != baseline.hasAnyRawAllianceTag) return true

            val sharedIds = tagsById.keys.intersect(baseline.tagsById.keys)
            val orientThresh = if (sharedIds.size <= 1 && (tagsById.size <= 1 || baseline.tagsById.size <= 1)) {
                SINGLE_TAG_ORIENTATION_SHIFT_THRESHOLD_DEG
            } else {
                ORIENTATION_SHIFT_THRESHOLD_DEG
            }

            if (tagsById.isNotEmpty() && baseline.tagsById.isNotEmpty()) {
                for ((id, curTag) in tagsById) {
                    val baseTag = baseline.tagsById[id] ?: continue
                    if (curTag.isUprightElevated != baseTag.isUprightElevated) return true

                    val curVert = curTag.floorHeightInches ?: curTag.cameraVerticalInches
                    val baseVert = baseTag.floorHeightInches ?: baseTag.cameraVerticalInches
                    if (curVert != null && baseVert != null &&
                        abs(curVert - baseVert) >= VERTICAL_SHIFT_THRESHOLD_IN
                    ) {
                        return true
                    }
                    if (curTag.tyDegrees != null && baseTag.tyDegrees != null &&
                        abs(curTag.tyDegrees - baseTag.tyDegrees) >= TY_SHIFT_THRESHOLD_DEG
                    ) {
                        return true
                    }
                    if (curTag.pitchDegrees != null && baseTag.pitchDegrees != null &&
                        angularDiffDeg(curTag.pitchDegrees, baseTag.pitchDegrees) >= orientThresh
                    ) {
                        return true
                    }
                    if (curTag.rollDegrees != null && baseTag.rollDegrees != null &&
                        angularDiffDeg(curTag.rollDegrees, baseTag.rollDegrees) >= orientThresh
                    ) {
                        return true
                    }
                }
            } else {
                val curVert = floorHeightInches ?: cameraVerticalInches
                val baseVert = baseline.floorHeightInches ?: baseline.cameraVerticalInches
                if (curVert != null && baseVert != null &&
                    abs(curVert - baseVert) >= VERTICAL_SHIFT_THRESHOLD_IN
                ) {
                    return true
                }
                if (tyDegrees != null && baseline.tyDegrees != null &&
                    abs(tyDegrees - baseline.tyDegrees) >= TY_SHIFT_THRESHOLD_DEG
                ) {
                    return true
                }
                if (pitchDegrees != null && baseline.pitchDegrees != null &&
                    angularDiffDeg(pitchDegrees, baseline.pitchDegrees) >= orientThresh
                ) {
                    return true
                }
                if (rollDegrees != null && baseline.rollDegrees != null &&
                    angularDiffDeg(rollDegrees, baseline.rollDegrees) >= orientThresh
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
            const val SINGLE_TAG_ORIENTATION_SHIFT_THRESHOLD_DEG = 9.0
            const val HIVE_TILT_SHIFT_THRESHOLD_DEG = 5.0

            private fun angularDiffDeg(a: Double, b: Double): Double {
                var d = (a - b) % 360.0
                if (d > 180.0) d -= 360.0
                if (d < -180.0) d += 360.0
                return abs(d)
            }

            private fun avgNonNull(values: List<Double?>): Double? {
                val nonNull = values.filterNotNull()
                return if (nonNull.isNotEmpty()) nonNull.average() else null
            }

            /**
             * Stabilizes a baseline snapshot across multiple initial frames (~80ms) using majority
             * voting on visibility and per-ID averaging so a 1-frame camera dropout or recoil rock
             * on frame 0 cannot poison the baseline and false-trigger `APRIL_TAG_MOVED`.
             */
            @JvmStatic
            fun mergeBaseline(samples: List<AllianceTagSnapshot>): AllianceTagSnapshot {
                if (samples.isEmpty()) {
                    return AllianceTagSnapshot(hasUprightElevatedTag = false, hasAnyRawAllianceTag = false)
                }
                if (samples.size == 1) return samples.first()

                val uprightVotes = samples.count { it.hasUprightElevatedTag }
                val majUpright = uprightVotes * 2 >= samples.size
                val consistent = samples.filter { it.hasUprightElevatedTag == majUpright }.ifEmpty { samples }
                val rawVotes = consistent.count { it.hasAnyRawAllianceTag }
                val majRaw = majUpright || (rawVotes * 2 >= consistent.size)

                val allIds = consistent.flatMap { it.tagsById.keys }.toSet()
                val mergedTags = LinkedHashMap<Int, SingleTagPoseSample>()
                for (id in allIds) {
                    val tagList = consistent.mapNotNull { it.tagsById[id] }
                    if (tagList.isEmpty()) continue
                    val tagUpright = tagList.count { it.isUprightElevated } * 2 >= tagList.size
                    mergedTags[id] = SingleTagPoseSample(
                        id = id,
                        isUprightElevated = tagUpright,
                        cameraVerticalInches = avgNonNull(tagList.map { it.cameraVerticalInches }),
                        tyDegrees = avgNonNull(tagList.map { it.tyDegrees }),
                        pitchDegrees = avgNonNull(tagList.map { it.pitchDegrees }),
                        rollDegrees = avgNonNull(tagList.map { it.rollDegrees }),
                        floorHeightInches = avgNonNull(tagList.map { it.floorHeightInches })
                    )
                }

                return AllianceTagSnapshot(
                    hasUprightElevatedTag = majUpright,
                    hasAnyRawAllianceTag = majRaw,
                    cameraVerticalInches = avgNonNull(consistent.map { it.cameraVerticalInches }),
                    tyDegrees = avgNonNull(consistent.map { it.tyDegrees }),
                    pitchDegrees = avgNonNull(consistent.map { it.pitchDegrees }),
                    rollDegrees = avgNonNull(consistent.map { it.rollDegrees }),
                    hiveTiltDegrees = avgNonNull(consistent.map { it.hiveTiltDegrees }),
                    tagsById = mergedTags,
                    floorHeightInches = avgNonNull(consistent.map { it.floorHeightInches })
                )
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
                val tx2d = preferred2dTxDegrees(fr)
                val ty2d = preferred2dTyDegrees(fr)
                val sample = AprilTagAimOptimizer.RawFiducialSample(
                    id = fr.fiducialId,
                    tx2dDegrees = tx2d,
                    ty2dDegrees = ty2d,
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
                val floorHeightIn = projected.tagHeightInches.takeIf { !it.isNaN() }

                matchedSamples[fr.fiducialId] = SingleTagPoseSample(
                    id = fr.fiducialId,
                    isUprightElevated = isUprightElevated,
                    cameraVerticalInches = camVertIn,
                    tyDegrees = ty2d,
                    pitchDegrees = pitchDeg,
                    rollDegrees = rollDeg,
                    floorHeightInches = floorHeightIn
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
        val floorValues = refList.mapNotNull { it.floorHeightInches }
        val tyValues = refList.mapNotNull { it.tyDegrees }
        val pitchValues = refList.mapNotNull { it.pitchDegrees }
        val rollValues = refList.mapNotNull { it.rollDegrees }

        val mt1Est = if (USE_LIMELIGHT_BOTPOSE) visionLocalizer.update(result) else null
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
            tagsById = matchedSamples,
            floorHeightInches = if (floorValues.isNotEmpty()) floorValues.average() else null
        )
    }

    /**
     * Queries Limelight for the best detected AprilTag using non-blocking, in-memory result parsing.
     * Evaluates detected fiducials instantly without network HTTP stalls.
     * Optionally filters fiducials by an allowed range of tag IDs and can ignore upside-down tags.
     */
    fun getBestAprilTag(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = false): AprilTagTarget? {
        if (requestedPipelineIndex != PIPELINE_INDEX) return null
        val result = readLatestResult() ?: return null
        if (result.pipelineIndex != PIPELINE_INDEX && result.fiducialResults.isNullOrEmpty()) return null
        if (hasMemoizedBestTag &&
            memoizedBestResultRef === result &&
            memoizedBestRange == filterRange &&
            memoizedBestIgnoreUpsideDown == ignoreUpsideDown
        ) {
            return memoizedBestTag
        }

        val computed = computeBestAprilTag(result, filterRange, ignoreUpsideDown)
        memoizedBestResultRef = result
        memoizedBestRange = filterRange
        memoizedBestIgnoreUpsideDown = ignoreUpsideDown
        memoizedBestTag = computed
        hasMemoizedBestTag = true
        return computed
    }

    private fun computeBestAprilTag(
        result: LLResult,
        filterRange: IntRange?,
        ignoreUpsideDown: Boolean
    ): AprilTagTarget? {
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
                    tx2dDegrees = preferred2dTxDegrees(fr),
                    ty2dDegrees = preferred2dTyDegrees(fr),
                    targetArea = fr.targetArea,
                    camXInches = pose?.let { it.position.x * AprilTagAimOptimizer.METERS_TO_INCHES },
                    camYInches = pose?.let { it.position.y * AprilTagAimOptimizer.METERS_TO_INCHES },
                    camZInches = pose?.let { it.position.z * AprilTagAimOptimizer.METERS_TO_INCHES },
                    rollDegrees = pose?.orientation?.getRoll(AngleUnit.DEGREES) ?: 0.0,
                    pitchDegrees = pose?.orientation?.getPitch(AngleUnit.DEGREES) ?: 0.0,
                    yawDegrees = pose?.orientation?.getYaw(AngleUnit.DEGREES) ?: 0.0
                )
            }

            val mt1Est = if (USE_LIMELIGHT_BOTPOSE) visionLocalizer.update(result) else null
            val reliableMt1 = mt1Est != null && mt1Est.isValid && mt1Est.tagCount >= 2 && mt1Est.ambiguity < 0.15
            val dominantFace = samples.map { AprilTagAimOptimizer.faceGroupFor(it.id) }
                .filter { it >= 0 }
                .groupingBy { it }
                .eachCount()
                .maxByOrNull { it.value }
                ?.key ?: -1
            val mt1Kinematics = if (reliableMt1 && dominantFace >= 0) {
                AprilTagAimOptimizer.computeMt1CellKinematics(
                    faceGroup = dominantFace,
                    mt1PoseXInches = mt1Est!!.pose.x(),
                    mt1PoseYInches = mt1Est.pose.y(),
                    mt1HiveAngleDeg = mt1Est.hiveAngleDeg
                )
            } else null

            val fused = AprilTagAimOptimizer.fuseCluster(
                samples = samples,
                filterRange = filterRange,
                ignoreUpsideDown = ignoreUpsideDown,
                mount = currentCameraMount(),
                minElevatedHeightInches = MIN_ELEVATED_TAG_HEIGHT_INCHES,
                useCellCenterProjection = USE_CELL_CENTER_PROJECTION,
                use2dTxForLateral = USE_2D_TX_FOR_LATERAL,
                usePitchInvariantDistance = USE_PITCH_INVARIANT_DISTANCE,
                tippedUpHeightInches = TIPPED_UP_TAG_HEIGHT_INCHES,
                tippedDownHeightInches = TIPPED_DOWN_TAG_HEIGHT_INCHES,
                mt1HiveAngleDeg = mt1Kinematics?.let { mt1Est?.hiveAngleDeg },
                solvedTagHeightInches = mt1Kinematics?.solvedTagHeightInches,
                tippedUpTarget3dHeightInches = effectiveTarget3dHeightForState(HiveCellState.TIPPED_UP),
                tippedDownTarget3dHeightInches = effectiveTarget3dHeightForState(HiveCellState.TIPPED_DOWN),
                reference3dHeightInches = DISTANCE_3D_REFERENCE_HEIGHT_INCHES
            )

            if (fused != null) {
                val resolvedHeight = mt1Kinematics?.solvedTagHeightInches ?: fused.avgTagHeightInches.takeIf { !it.isNaN() }
                val avgTy2d = samples.filter { AprilTagAimOptimizer.faceGroupFor(it.id) == AprilTagAimOptimizer.faceGroupFor(fused.primaryId) }
                    .map { it.ty2dDegrees }
                    .takeIf { it.isNotEmpty() }
                    ?.average() ?: 0.0
                if (fused.distanceInches > 0.0) {
                    latestDistanceInches = fused.distanceInches
                }
                if (fused.horizontalDistanceInches > 0.0) {
                    latestHorizontalDistanceInches = fused.horizontalDistanceInches
                }
                if (resolvedHeight != null) {
                    latestTagHeightInches = resolvedHeight
                }
                latestHiveState = fused.hiveState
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
                    avgTagHeightInches = resolvedHeight,
                    frameTimestampMs = frameTimestampMs,
                    totalLatencySec = totalLatencySec,
                    hiveState = fused.hiveState,
                    mt1HorizontalDistanceInches = mt1Kinematics?.horizontalDistanceInches,
                    mt1HiveTiltDegrees = if (reliableMt1) mt1Est?.hiveAngleDeg else null,
                    avgCamSlantDistanceInches = fused.avgCamSlantDistanceInches,
                    avgTy2dDegrees = avgTy2d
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
     * Queries ALL upright fiducials in [filterRange] (including [HiveCellState.TIPPED_DOWN] faces
     * below [MIN_ELEVATED_TAG_HEIGHT_INCHES]) for diagnostic & calibration TeleOp inspection.
     */
    fun getAnyElevationAprilTag(filterRange: IntRange? = null, ignoreUpsideDown: Boolean = true): AprilTagTarget? {
        val result = readLatestResult() ?: return null
        val fiducials = result.fiducialResults ?: return null
        if (fiducials.isEmpty()) return null
        val samples = fiducials.mapNotNull { fr ->
            if (filterRange != null && fr.fiducialId !in filterRange) return@mapNotNull null
            val pose = fr.targetPoseCameraSpace
            AprilTagAimOptimizer.RawFiducialSample(
                id = fr.fiducialId,
                tx2dDegrees = preferred2dTxDegrees(fr),
                ty2dDegrees = preferred2dTyDegrees(fr),
                targetArea = fr.targetArea,
                camXInches = pose?.let { it.position.x * AprilTagAimOptimizer.METERS_TO_INCHES },
                camYInches = pose?.let { it.position.y * AprilTagAimOptimizer.METERS_TO_INCHES },
                camZInches = pose?.let { it.position.z * AprilTagAimOptimizer.METERS_TO_INCHES },
                rollDegrees = pose?.orientation?.getRoll(AngleUnit.DEGREES) ?: 0.0,
                pitchDegrees = pose?.orientation?.getPitch(AngleUnit.DEGREES) ?: 0.0,
                yawDegrees = pose?.orientation?.getYaw(AngleUnit.DEGREES) ?: 0.0
            )
        }
        val mt1Est = if (USE_LIMELIGHT_BOTPOSE) visionLocalizer.update(result) else null
        val reliableMt1 = mt1Est != null && mt1Est.isValid && mt1Est.tagCount >= 2 && mt1Est.ambiguity < 0.15
        val dominantFace = samples.map { AprilTagAimOptimizer.faceGroupFor(it.id) }
            .filter { it >= 0 }
            .groupingBy { it }
            .eachCount()
            .maxByOrNull { it.value }
            ?.key ?: -1
        val mt1Kinematics = if (reliableMt1 && dominantFace >= 0) {
            AprilTagAimOptimizer.computeMt1CellKinematics(
                faceGroup = dominantFace,
                mt1PoseXInches = mt1Est!!.pose.x(),
                mt1PoseYInches = mt1Est.pose.y(),
                mt1HiveAngleDeg = mt1Est.hiveAngleDeg
            )
        } else null

        val fused = AprilTagAimOptimizer.fuseCluster(
            samples = samples,
            filterRange = filterRange,
            ignoreUpsideDown = ignoreUpsideDown,
            mount = currentCameraMount(),
            minElevatedHeightInches = MIN_ELEVATED_TAG_HEIGHT_INCHES,
            useCellCenterProjection = USE_CELL_CENTER_PROJECTION,
            use2dTxForLateral = USE_2D_TX_FOR_LATERAL,
            usePitchInvariantDistance = USE_PITCH_INVARIANT_DISTANCE,
            tippedUpHeightInches = TIPPED_UP_TAG_HEIGHT_INCHES,
            tippedDownHeightInches = TIPPED_DOWN_TAG_HEIGHT_INCHES,
            mt1HiveAngleDeg = mt1Kinematics?.let { mt1Est?.hiveAngleDeg },
            solvedTagHeightInches = mt1Kinematics?.solvedTagHeightInches,
            requireElevated = false,
            tippedUpTarget3dHeightInches = effectiveTarget3dHeightForState(HiveCellState.TIPPED_UP),
            tippedDownTarget3dHeightInches = effectiveTarget3dHeightForState(HiveCellState.TIPPED_DOWN),
            reference3dHeightInches = DISTANCE_3D_REFERENCE_HEIGHT_INCHES
        ) ?: return null

        val avgTy2d = samples.filter { AprilTagAimOptimizer.faceGroupFor(it.id) == AprilTagAimOptimizer.faceGroupFor(fused.primaryId) }
            .map { it.ty2dDegrees }
            .takeIf { it.isNotEmpty() }
            ?.average() ?: 0.0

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
            avgTagHeightInches = mt1Kinematics?.solvedTagHeightInches ?: fused.avgTagHeightInches.takeIf { !it.isNaN() },
            frameTimestampMs = result.timestamp,
            hiveState = fused.hiveState,
            mt1HorizontalDistanceInches = mt1Kinematics?.horizontalDistanceInches,
            mt1HiveTiltDegrees = if (reliableMt1) mt1Est?.hiveAngleDeg else null,
            avgCamSlantDistanceInches = fused.avgCamSlantDistanceInches,
            avgTy2dDegrees = avgTy2d
        )
    }

    /**
     * Smooths horizontal floor distance using Pinpoint radial velocity between Limelight frames
     * and clamps 1-frame 3D PnP depth outliers.
     */
    fun getFilteredHorizontalDistanceInches(
        liveTag: AprilTagTarget?,
        odomHeadingDeg: Double? = null,
        odomVelXInPerSec: Double = 0.0,
        odomVelYInPerSec: Double = 0.0,
        nowMs: Long = System.currentTimeMillis()
    ): Double? {
        val valid = liveTag != null && liveTag.isValid && liveTag.horizontalDistanceInches > 0.0
        val bearingDeg = if (odomHeadingDeg != null && liveTag != null) {
            odomHeadingDeg - liveTag.txDegrees
        } else null
        val filtered = radialDistanceFilter.update(
            nowMs = nowMs,
            rawVisionHorizDistInches = liveTag?.horizontalDistanceInches,
            visionValid = valid,
            visionTimestampMs = liveTag?.frameTimestampMs,
            targetBearingFieldDeg = bearingDeg,
            odomVelXInPerSec = odomVelXInPerSec,
            odomVelYInPerSec = odomVelYInPerSec
        )
        if (filtered != null && filtered > 0.0) {
            latestHorizontalDistanceInches = filtered
        }
        return filtered ?: latestHorizontalDistanceInches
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
            if (live.horizontalDistanceInches > 0.0) {
                latestHorizontalDistanceInches = live.horizontalDistanceInches
            }
            if (live.avgTagHeightInches != null) {
                latestTagHeightInches = live.avgTagHeightInches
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
                put("AprilTag Horiz Dist (in)", target.horizontalDistanceInches)
                target.avgTagHeightInches?.let { put("AprilTag Floor Height (in)", it) }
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
