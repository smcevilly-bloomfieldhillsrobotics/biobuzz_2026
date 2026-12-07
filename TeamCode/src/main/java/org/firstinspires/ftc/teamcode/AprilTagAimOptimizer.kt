package org.firstinspires.ftc.teamcode

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Pure-Kotlin AprilTag geometry & Pinpoint-IMU-fused auto-aim optimizer for FTC BIOBUZZ.
 *
 * Key optimizations:
 * 1. Exact per-ID cell-center lateral projection from the BIOBUZZ Hive geometry (`±6.50"` outer,
 *    `±2.76"` inner) so 1-tag / 2-tag / 3-tag dropouts never cause 2°–7° step-jumps in `tx`.
 * 2. Exact `30°` upward camera pitch rotation + `-3.25"` (left) / `-4.0"` (back) robot-center
 *    parallax using smooth 2D `tx` (eliminates single-tag 3D PnP horizontal jitter and fixes
 *    elevation filtering across all shooting distances `20"–120"`).
 * 3. Pinpoint IMU heading fusion + latency compensation + gyro angular-velocity damping so
 *    auto-aim tracks smoothly between camera frames and through brief motion-blur dropouts with
 *    zero stale-frame D-term spikes.
 */
object AprilTagAimOptimizer {

    const val METERS_TO_INCHES = 39.37007874

    // Exact lateral distance (inches) from each tag center to its 4-tag Hive cell center
    // derived from fmaps/BIOBUZZ_HiveFlat_Red.fmap & BIOBUZZ_HiveFlat_Blue.fmap:
    //   y_offsets = [±0.165 m, ±0.070 m] = [±6.496", ±2.756"]
    // Ascending IDs within each 4-tag face (30..33, 34..37, 38..41, 42..45) run strictly LEFT -> RIGHT
    // when viewing an upright face, so:
    //   slot 0 (leftmost)  -> cell center is +6.496" to the RIGHT
    //   slot 1 (left-mid)  -> cell center is +2.756" to the RIGHT
    //   slot 2 (right-mid) -> cell center is -2.756" to the LEFT
    //   slot 3 (rightmost) -> cell center is -6.496" to the LEFT
    const val OUTER_TAG_OFFSET_INCHES = 0.165 * METERS_TO_INCHES // 6.496"
    const val INNER_TAG_OFFSET_INCHES = 0.070 * METERS_TO_INCHES // 2.756"

    data class CameraMount(
        val offsetRightInches: Double = -3.25,   // 3.25" LEFT of robot center (+X = right)
        val offsetForwardInches: Double = -4.0,  // 4.0" BACK from robot center (+Z = forward)
        val heightInches: Double = 15.5,         // 15.5" above field foam tiles
        val pitchUpDegrees: Double = 30.0        // Tilted 30° UPWARD from horizontal
    )

    data class RawFiducialSample(
        val id: Int,
        val tx2dDegrees: Double,
        val ty2dDegrees: Double = 0.0,
        val targetArea: Double = 1.0,
        val camXInches: Double? = null,
        val camYInches: Double? = null,
        val camZInches: Double? = null,
        val rollDegrees: Double = 0.0,
        val pitchDegrees: Double = 0.0,
        val yawDegrees: Double = 0.0
    )

    data class ProjectedTag(
        val id: Int,
        val faceGroup: Int,
        val cellCenterTxDegrees: Double,
        val distanceInches: Double,
        val horizontalDistanceInches: Double,
        val tagHeightInches: Double,
        val weight: Double,
        val isUpsideDown: Boolean,
        val isElevated: Boolean,
        val rollDegrees: Double,
        val pitchDegrees: Double,
        val yawDegrees: Double
    )

    data class FusedClusterTarget(
        val primaryId: Int,
        val txDegrees: Double,
        val distanceInches: Double,
        val horizontalDistanceInches: Double,
        val avgTagHeightInches: Double,
        val tagCount: Int,
        val rollDegrees: Double,
        val pitchDegrees: Double,
        val yawDegrees: Double
    )

    /**
     * Lateral shift (+right, inches) from tag [id] to the geometric center of its 4-tag Hive cell.
     * Invariant to Hive tilt because all 4 tags on a face lie parallel to the Hive's pivot axis.
     */
    @JvmStatic
    fun tagToCellCenterRightInches(id: Int): Double {
        if (id !in 30..45) return 0.0
        return when ((id - 30) % 4) {
            0 -> +OUTER_TAG_OFFSET_INCHES
            1 -> +INNER_TAG_OFFSET_INCHES
            2 -> -INNER_TAG_OFFSET_INCHES
            3 -> -OUTER_TAG_OFFSET_INCHES
            else -> 0.0
        }
    }

    /** Identifies which of the 4 Hive faces (`0..3`) a BIOBUZZ tag belongs to, or `-1` if unknown. */
    @JvmStatic
    fun faceGroupFor(id: Int): Int = if (id in 30..45) (id - 30) / 4 else -1

    /**
     * Projects a single Limelight fiducial observation into robot-center horizontal coordinates,
     * applying exact 30° upward pitch rotation, smooth 2D `tx` lateral positioning, and per-ID
     * cell-center projection.
     */
    @JvmStatic
    fun projectTag(
        sample: RawFiducialSample,
        mount: CameraMount = CameraMount(),
        minElevatedHeightInches: Double = 39.5,
        useCellCenterProjection: Boolean = true,
        use2dTxForLateral: Boolean = true
    ): ProjectedTag {
        val has3d = sample.camXInches != null && sample.camYInches != null &&
            sample.camZInches != null && sample.camZInches > 1.0

        val isUpsideDown = has3d && (abs(sample.rollDegrees) > 90.0 || abs(sample.pitchDegrees) > 90.0)
        val weight = sample.targetArea.coerceAtLeast(0.05)

        if (!has3d) {
            return ProjectedTag(
                id = sample.id,
                faceGroup = faceGroupFor(sample.id),
                cellCenterTxDegrees = sample.tx2dDegrees,
                distanceInches = 0.0,
                horizontalDistanceInches = 0.0,
                tagHeightInches = Double.NaN,
                weight = weight,
                isUpsideDown = false,
                isElevated = true,
                rollDegrees = sample.rollDegrees,
                pitchDegrees = sample.pitchDegrees,
                yawDegrees = sample.yawDegrees
            )
        }

        val camXIn = sample.camXInches
        val camYIn = sample.camYInches
        val camZIn = sample.camZInches

        val pitchRad = Math.toRadians(mount.pitchUpDegrees)
        val cosP = cos(pitchRad)
        val sinP = sin(pitchRad)

        // Limelight camera space: +Z along optical axis (pitched UP by pitchUpDegrees), +Y DOWN perpendicular to lens
        val horizFwdFromCamIn = camZIn * cosP + camYIn * sinP
        val deltaHeightFromCamIn = camZIn * sinP - camYIn * cosP
        val tagHeightIn = mount.heightInches + deltaHeightFromCamIn

        // 2D sub-pixel tx avoids single-tag 3D PnP horizontal jitter while keeping true scale via camZ
        val lateralFromCamIn = if (use2dTxForLateral) {
            camZIn * tan(Math.toRadians(sample.tx2dDegrees))
        } else {
            camXIn
        }

        // Shift individual tag laterally along the Hive face to the 4-tag cell center
        val cosYaw = if (abs(sample.yawDegrees) <= 65.0) {
            cos(Math.toRadians(sample.yawDegrees)).coerceIn(0.5, 1.0)
        } else {
            1.0
        }
        val cellCenterShiftRightIn = if (useCellCenterProjection) {
            tagToCellCenterRightInches(sample.id) * cosYaw
        } else {
            0.0
        }

        val robotFwdIn = (horizFwdFromCamIn + mount.offsetForwardInches).coerceAtLeast(1.0)
        val robotRightIn = lateralFromCamIn + mount.offsetRightInches + cellCenterShiftRightIn

        val cellCenterTxDeg = Math.toDegrees(atan2(robotRightIn, robotFwdIn))
        val horizDistIn = sqrt(robotRightIn * robotRightIn + robotFwdIn * robotFwdIn)
        // Preserve 3D robot-to-tag distance convention so existing flywheel velocity calibration stays exact
        val dist3dIn = sqrt(robotRightIn * robotRightIn + deltaHeightFromCamIn * deltaHeightFromCamIn + robotFwdIn * robotFwdIn)

        val isElevated = tagHeightIn >= minElevatedHeightInches

        return ProjectedTag(
            id = sample.id,
            faceGroup = faceGroupFor(sample.id),
            cellCenterTxDegrees = cellCenterTxDeg,
            distanceInches = dist3dIn,
            horizontalDistanceInches = horizDistIn,
            tagHeightInches = tagHeightIn,
            weight = weight,
            isUpsideDown = isUpsideDown,
            isElevated = isElevated,
            rollDegrees = sample.rollDegrees,
            pitchDegrees = sample.pitchDegrees,
            yawDegrees = sample.yawDegrees
        )
    }

    /**
     * Fuses all visible alliance fiducials into a single, dropout-invariant cell-center target:
     * - Filters by [filterRange], upright orientation, and pitch-corrected floor height.
     * - Guards against single-tag PnP pitch glitches when sibling tags on the same face agree it is upright.
     * - If tags from two faces are visible simultaneously, selects the higher-elevation face.
     * - Computes an area-weighted average of projected cell-center angles and distances.
     */
    @JvmStatic
    fun fuseCluster(
        samples: List<RawFiducialSample>,
        filterRange: IntRange? = null,
        ignoreUpsideDown: Boolean = true,
        mount: CameraMount = CameraMount(),
        minElevatedHeightInches: Double = 39.5,
        useCellCenterProjection: Boolean = true,
        use2dTxForLateral: Boolean = true
    ): FusedClusterTarget? {
        if (samples.isEmpty()) return null

        val projected = samples.mapNotNull { s ->
            if (filterRange != null && s.id !in filterRange) return@mapNotNull null
            projectTag(
                sample = s,
                mount = mount,
                minElevatedHeightInches = minElevatedHeightInches,
                useCellCenterProjection = useCellCenterProjection,
                use2dTxForLateral = use2dTxForLateral
            )
        }
        if (projected.isEmpty()) return null

        // Single-tag PnP pitch-flip rescue: if >=1 sibling tag on the same face is clearly upright
        // and elevated, only reject a sibling tag if its ROLL is inverted (>90°), not a 1-frame pitch glitch.
        val uprightFaces = projected
            .filter { !it.isUpsideDown && it.isElevated && it.faceGroup >= 0 }
            .map { it.faceGroup }
            .toSet()

        val accepted = projected.filter { tag ->
            val rescuedPitchGlitch = tag.isUpsideDown &&
                tag.faceGroup in uprightFaces &&
                abs(tag.rollDegrees) <= 75.0 &&
                tag.isElevated
            val uprightOk = !ignoreUpsideDown || !tag.isUpsideDown || rescuedPitchGlitch
            uprightOk && tag.isElevated
        }
        if (accepted.isEmpty()) return null

        // Group by Hive face; if both an elevated face and another face somehow pass, pick the highest face
        val bestFaceTags = accepted
            .groupBy { it.faceGroup }
            .values
            .maxByOrNull { group ->
                val validHeights = group.mapNotNull { it.tagHeightInches.takeIf { h -> !h.isNaN() } }
                val avgH = if (validHeights.isNotEmpty()) validHeights.average() else 0.0
                avgH + group.size * 0.5
            } ?: return null

        val totalWeight = bestFaceTags.sumOf { it.weight }.coerceAtLeast(1e-6)
        val avgTx = bestFaceTags.sumOf { it.cellCenterTxDegrees * it.weight } / totalWeight
        val avgDist = bestFaceTags.sumOf { it.distanceInches * it.weight } / totalWeight
        val avgHorizDist = bestFaceTags.sumOf { it.horizontalDistanceInches * it.weight } / totalWeight
        val validHeights = bestFaceTags.mapNotNull { it.tagHeightInches.takeIf { h -> !h.isNaN() } }
        val avgHeight = if (validHeights.isNotEmpty()) validHeights.average() else Double.NaN
        val primary = bestFaceTags.maxByOrNull { it.weight } ?: bestFaceTags.first()

        return FusedClusterTarget(
            primaryId = primary.id,
            txDegrees = avgTx,
            distanceInches = avgDist,
            horizontalDistanceInches = avgHorizDist,
            avgTagHeightInches = avgHeight,
            tagCount = bestFaceTags.size,
            rollDegrees = primary.rollDegrees,
            pitchDegrees = primary.pitchDegrees,
            yawDegrees = primary.yawDegrees
        )
    }

    @JvmStatic
    fun wrapDegrees(angleDeg: Double): Double {
        var wrapped = (angleDeg + 180.0) % 360.0
        if (wrapped < 0.0) wrapped += 360.0
        return wrapped - 180.0
    }

    /**
     * Computes the angular rate of change (deg/sec, CCW positive) of the bearing from the robot to
     * a stationary target at [targetHeadingDeg] and horizontal distance [targetDistanceInches]
     * while the robot translates at Pinpoint world velocity ([odomVelXInPerSec], [odomVelYInPerSec]).
     */
    @JvmStatic
    fun computeTargetBearingRateDegPerSec(
        targetHeadingDeg: Double,
        odomVelXInPerSec: Double,
        odomVelYInPerSec: Double,
        targetDistanceInches: Double?
    ): Double {
        val dist = (targetDistanceInches ?: 60.0).coerceAtLeast(18.0)
        val thetaRad = Math.toRadians(targetHeadingDeg)
        val vRightOfTarget = odomVelXInPerSec * sin(thetaRad) - odomVelYInPerSec * cos(thetaRad)
        return Math.toDegrees(vRightOfTarget / dist)
    }

    /**
     * Bridges Limelight's 25–60 FPS AprilTag updates with the goBILDA Pinpoint IMU heading and
     * translational velocity so TeleOp auto-aim tracks continuously at full control-loop rate with
     * latency compensation, shoot-on-the-move strafe lead, and smooth gyro velocity damping.
     */
    class GyroFusedAimTracker(
        private val holdWindowMs: Long = 220L,
        private val maxLatencyCompSec: Double = 0.080
    ) {
        private var targetHeadingDeg: Double? = null
        private var lastVisionTimestampMs: Double = Double.NaN
        private var lastUpdateClockMs: Long = 0L
        private var lastLoopClockMs: Long = 0L

        var latestTargetBearingVelDegPerSec: Double = 0.0
            private set

        fun reset() {
            targetHeadingDeg = null
            lastVisionTimestampMs = Double.NaN
            lastUpdateClockMs = 0L
            lastLoopClockMs = 0L
            latestTargetBearingVelDegPerSec = 0.0
        }

        /**
         * Updates the tracked target heading whenever a fresh Limelight frame arrives (and advances
         * target bearing continuously from lateral strafe velocity between camera frames), returning
         * the live signed aiming error in degrees (positive = target is to the RIGHT of desired aim,
         * matching Limelight `tx - aimOffset`), or `null` if no valid target is within [holdWindowMs].
         */
        fun update(
            nowMs: Long,
            odomHeadingDeg: Double,
            odomHeadingVelDegPerSec: Double,
            visionTxDeg: Double?,
            visionValid: Boolean,
            aimOffsetDeg: Double,
            visionTimestampMs: Double? = null,
            visionLatencySec: Double = 0.0,
            odomVelXInPerSec: Double = 0.0,
            odomVelYInPerSec: Double = 0.0,
            targetDistanceInches: Double? = null,
            enableStrafeLead: Boolean = true
        ): Double? {
            val dtSec = if (lastLoopClockMs > 0L && nowMs > lastLoopClockMs) {
                ((nowMs - lastLoopClockMs) / 1000.0).coerceIn(0.0, 0.080)
            } else {
                0.0
            }
            lastLoopClockMs = nowMs

            var anchoredThisStep = false
            if (visionValid && visionTxDeg != null) {
                val isNewFrame = visionTimestampMs == null ||
                    lastVisionTimestampMs.isNaN() ||
                    visionTimestampMs != lastVisionTimestampMs

                if (isNewFrame) {
                    val clampedLatency = visionLatencySec.coerceIn(0.0, maxLatencyCompSec)
                    // Estimate robot heading at the exact moment the camera frame was captured
                    val headingAtCapture = odomHeadingDeg - odomHeadingVelDegPerSec * clampedLatency
                    val visionErrorDeg = visionTxDeg - aimOffsetDeg
                    val rawTargetHeading = wrapDegrees(headingAtCapture - visionErrorDeg)
                    val bearingRate = if (enableStrafeLead) {
                        computeTargetBearingRateDegPerSec(
                            targetHeadingDeg = rawTargetHeading,
                            odomVelXInPerSec = odomVelXInPerSec,
                            odomVelYInPerSec = odomVelYInPerSec,
                            targetDistanceInches = targetDistanceInches
                        )
                    } else 0.0
                    // Advance bearing across camera capture + targeting latency for moving shots
                    targetHeadingDeg = wrapDegrees(rawTargetHeading + bearingRate * clampedLatency)
                    latestTargetBearingVelDegPerSec = bearingRate
                    if (visionTimestampMs != null) {
                        lastVisionTimestampMs = visionTimestampMs
                    }
                    lastUpdateClockMs = nowMs
                    anchoredThisStep = true
                }
            }

            val currentTarget = targetHeadingDeg ?: run {
                latestTargetBearingVelDegPerSec = 0.0
                return null
            }
            if ((nowMs - lastUpdateClockMs) !in 0L..holdWindowMs) {
                targetHeadingDeg = null
                latestTargetBearingVelDegPerSec = 0.0
                return null
            }

            val propagatedTarget = if (!anchoredThisStep && enableStrafeLead) {
                val bearingRate = computeTargetBearingRateDegPerSec(
                    targetHeadingDeg = currentTarget,
                    odomVelXInPerSec = odomVelXInPerSec,
                    odomVelYInPerSec = odomVelYInPerSec,
                    targetDistanceInches = targetDistanceInches
                )
                latestTargetBearingVelDegPerSec = bearingRate
                wrapDegrees(currentTarget + bearingRate * dtSec).also { targetHeadingDeg = it }
            } else {
                if (!enableStrafeLead) latestTargetBearingVelDegPerSec = 0.0
                currentTarget
            }

            return wrapDegrees(odomHeadingDeg - propagatedTarget)
        }
    }
}
