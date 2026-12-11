package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.teamcode.auto.AutoRoutePlanner
import org.firstinspires.ftc.teamcode.opmodes.auto.AllianceColor
import org.firstinspires.ftc.teamcode.opmodes.auto.StartSide
import kotlin.math.abs
import kotlin.math.hypot

/**
 * In-memory Robot Controller handoff preserving the robot's exact Pedro Pathing field pose
 * `(X, Y, Heading)` across the Autonomous-to-TeleOp transition so TeleOp auto-aim knows where
 * the alliance Hive cells are from second 0 (even when facing 180° away from the Hive).
 */
object FieldPoseHandoff {

    const val DEFAULT_MAX_AGE_MS = 5 * 60 * 1000L

    data class SavedPose(
        val xInches: Double,
        val yInches: Double,
        val headingDeg: Double,
        val alliance: AllianceColor,
        val timestampMs: Long
    )

    @Volatile
    private var latest: SavedPose? = null

    @JvmStatic
    @JvmOverloads
    fun record(
        xInches: Double,
        yInches: Double,
        headingDeg: Double,
        alliance: AllianceColor,
        nowMs: Long = System.currentTimeMillis()
    ) {
        if (!xInches.isFinite() || !yInches.isFinite() || !headingDeg.isFinite()) return
        if (xInches !in 0.0..144.0 || yInches !in 0.0..144.0) return
        latest = SavedPose(
            xInches = xInches,
            yInches = yInches,
            headingDeg = AprilTagAimOptimizer.wrapDegrees(headingDeg),
            alliance = alliance,
            timestampMs = nowMs
        )
    }

    @JvmStatic
    @JvmOverloads
    fun peekForAlliance(
        alliance: AllianceColor,
        nowMs: Long = System.currentTimeMillis(),
        maxAgeMs: Long = DEFAULT_MAX_AGE_MS
    ): SavedPose? {
        val snap = latest ?: return null
        if (snap.alliance != alliance) return null
        val age = nowMs - snap.timestampMs
        if (age < 0L || age > maxAgeMs) return null
        return snap
    }

    @JvmStatic
    fun clear() {
        latest = null
    }
}

/**
 * Pure-Kotlin TeleOp global field pose state machine combining:
 * 1. Instant Autonomous → TeleOp pose restoration via [FieldPoseHandoff],
 * 2. Cold-start 2-distinct-frame MegaTag1 (MT1) pose lock when TeleOp runs standalone,
 * 3. Capture-timestamp-aligned (`PoseHistoryBuffer`) moving `(X, Y)` fusion with frame deduplication
 *    (eliminating backward velocity drag and 4× duplicate-frame over-weighting),
 * 4. Guarded Pinpoint-IMU + 16-tag cell-center `(X, Y)` fallback (works down to 1 visible tag!),
 * 5. TeleOp-only 3-distinct-frame collision recovery if a defense bump pushes odometry > 12" off,
 * 6. Hysteresis-stabilized alliance Hive face selection (`Y < 68` Audience vs `Y > 76` Far).
 */
class TeleopFieldLocalizer(
    private val alliance: AllianceColor
) {
    companion object {
        const val COLD_START_MIN_TAGS = 2
        const val COLD_START_MAX_AMBIGUITY_M = 0.12
        const val COLD_START_MAX_OMEGA_DEG_S = 20.0
        const val COLD_START_MAX_DIST_IN = 96.0
        const val COLD_START_CONFIRM_DIST_IN = 4.0
        const val COLD_START_CONFIRM_HEADING_DEG = 4.5
        const val COLD_START_CONFIRM_WINDOW_MS = 450L

        const val MOVING_FUSION_MAX_OMEGA_DEG_S = 35.0
        const val COLLISION_RECOVERY_MAX_DRIFT_IN = 52.0
        const val COLLISION_RECOVERY_REQUIRED_FRAMES = 3
        const val COLLISION_RECOVERY_AGREEMENT_IN = 2.5
        const val COLLISION_RECOVERY_MAX_SPEED_IN_S = 10.0
        const val COLLISION_RECOVERY_MAX_OMEGA_DEG_S = 15.0
        const val COLLISION_RECOVERY_MAX_AMBIGUITY_M = 0.10

        const val SIDE_HYSTERESIS_IN = 4.0
    }

    enum class PoseAction {
        NONE,
        SNAP_FULL_POSE,
        BLEND_XY_ONLY
    }

    data class UpdateResult(
        val action: PoseAction = PoseAction.NONE,
        val newXInches: Double = 0.0,
        val newYInches: Double = 0.0,
        val newHeadingDeg: Double = 0.0
    )

    var isFieldLocalized: Boolean = false
        private set

    var activeSide: StartSide = StartSide.gardenSideFor(alliance)
        private set

    var fusionCorrectionsCount: Int = 0
        private set

    var collisionRecoveriesCount: Int = 0
        private set

    private val poseHistory = AprilTagAimOptimizer.PoseHistoryBuffer(maxAgeMs = 300L, capacity = 40)
    private var lastProcessedFrameTimestampMs: Double = Double.NaN

    private var pendingColdX = Double.NaN
    private var pendingColdY = Double.NaN
    private var pendingColdHeadingDeg = Double.NaN
    private var pendingColdTimeMs = 0L

    // TeleOp-only 3-distinct-frame collision recovery tracker (> 12" defense bumps while nearly stopped)
    private var recoveryAnchorX = Double.NaN
    private var recoveryAnchorY = Double.NaN
    private var recoveryConfirmCount = 0
    private var recoveryLastTimeMs = 0L

    fun markLocalizedFromHandoff(saved: FieldPoseHandoff.SavedPose) {
        isFieldLocalized = true
        poseHistory.reset()
        clearPendingColdStart()
        clearRecoveryBuffer()
        updateActiveSide(saved.yInches)
    }

    fun resetLocalization() {
        isFieldLocalized = false
        fusionCorrectionsCount = 0
        collisionRecoveriesCount = 0
        lastProcessedFrameTimestampMs = Double.NaN
        poseHistory.reset()
        clearPendingColdStart()
        clearRecoveryBuffer()
        activeSide = StartSide.gardenSideFor(alliance)
    }

    private fun clearPendingColdStart() {
        pendingColdX = Double.NaN
        pendingColdY = Double.NaN
        pendingColdHeadingDeg = Double.NaN
        pendingColdTimeMs = 0L
    }

    private fun clearRecoveryBuffer() {
        recoveryAnchorX = Double.NaN
        recoveryAnchorY = Double.NaN
        recoveryConfirmCount = 0
        recoveryLastTimeMs = 0L
    }

    fun updateActiveSide(odomYInches: Double) {
        if (!isFieldLocalized || !odomYInches.isFinite()) return
        when {
            odomYInches < 72.0 - SIDE_HYSTERESIS_IN -> activeSide = StartSide.AUDIENCE
            odomYInches > 72.0 + SIDE_HYSTERESIS_IN -> activeSide = StartSide.FAR_SIDE
        }
    }

    /**
     * Returns the Pedro `(X, Y)` coordinates of the reachable alliance Hive cell center when
     * field-localized, or `null` if global pose has not yet been established.
     */
    fun getActiveFieldTargetXY(): Pair<Double, Double>? {
        if (!isFieldLocalized) return null
        return AutoRoutePlanner.getAllianceCellCenterPedroXY(alliance, activeSide)
    }

    /**
     * Processes one control loop tick with current Pinpoint odometry, optional MegaTag1 vision
     * estimate, and optional guarded IMU-assisted 16-tag cell-center fallback supplier.
     */
    @JvmOverloads
    fun update(
        nowMs: Long,
        odomXIn: Double,
        odomYIn: Double,
        odomHeadingDeg: Double,
        angularVelDegPerSec: Double,
        visionEstimate: MT1VisionLocalizer.VisionEstimate?,
        odomVelXInPerSec: Double = 0.0,
        odomVelYInPerSec: Double = 0.0,
        imuAssistedSupplier: ((headingAtCaptureDeg: Double) -> AprilTagAimOptimizer.ImuAssistedPoseEstimate?)? = null,
        kotlinColdStartSupplier: (() -> MT1VisionLocalizer.VisionEstimate?)? = null,
        frameLatencySec: Double? = null
    ): UpdateResult {
        poseHistory.record(nowMs, odomXIn, odomYIn, odomHeadingDeg)
        if (isFieldLocalized) {
            updateActiveSide(odomYIn)
        }

        val translationalSpeedInPerSec = hypot(odomVelXInPerSec, odomVelYInPerSec)

        // Case 1: Cold-start localization (standalone TeleOp without Auto handoff — strictly 2+ tag solve only!)
        if (!isFieldLocalized) {
            val coldEstimate = visionEstimate ?: kotlinColdStartSupplier?.invoke()
            if (coldEstimate == null || !coldEstimate.isValid) return UpdateResult()
            val frameTs = coldEstimate.frameTimestampMs
            if (!frameTs.isNaN() && !lastProcessedFrameTimestampMs.isNaN() && frameTs == lastProcessedFrameTimestampMs) {
                return UpdateResult()
            }
            if (!frameTs.isNaN()) {
                lastProcessedFrameTimestampMs = frameTs
            }

            val visX = coldEstimate.pose.x()
            val visY = coldEstimate.pose.y()
            val visHeadingDeg = AprilTagAimOptimizer.wrapDegrees(Math.toDegrees(coldEstimate.pose.heading()))
            if (visX !in 4.0..140.0 || visY !in 4.0..140.0) return UpdateResult()

            val coldValid = coldEstimate.tagCount >= COLD_START_MIN_TAGS &&
                coldEstimate.ambiguity <= COLD_START_MAX_AMBIGUITY_M &&
                abs(angularVelDegPerSec) <= COLD_START_MAX_OMEGA_DEG_S &&
                coldEstimate.avgDistInches in 12.0..COLD_START_MAX_DIST_IN
            if (!coldValid) return UpdateResult()

            val hasPending = !pendingColdX.isNaN() && (nowMs - pendingColdTimeMs) in 1L..COLD_START_CONFIRM_WINDOW_MS
            if (hasPending) {
                val dPos = hypot(visX - pendingColdX, visY - pendingColdY)
                val dHead = abs(AprilTagAimOptimizer.wrapDegrees(visHeadingDeg - pendingColdHeadingDeg))
                if (dPos <= COLD_START_CONFIRM_DIST_IN && dHead <= COLD_START_CONFIRM_HEADING_DEG) {
                    val avgX = 0.5 * (pendingColdX + visX)
                    val avgY = 0.5 * (pendingColdY + visY)
                    val avgH = AprilTagAimOptimizer.wrapDegrees(
                        pendingColdHeadingDeg + 0.5 * AprilTagAimOptimizer.wrapDegrees(visHeadingDeg - pendingColdHeadingDeg)
                    )
                    isFieldLocalized = true
                    poseHistory.reset()
                    clearPendingColdStart()
                    clearRecoveryBuffer()
                    updateActiveSide(avgY)
                    return UpdateResult(
                        action = PoseAction.SNAP_FULL_POSE,
                        newXInches = avgX,
                        newYInches = avgY,
                        newHeadingDeg = avgH
                    )
                }
            }

            pendingColdX = visX
            pendingColdY = visY
            pendingColdHeadingDeg = visHeadingDeg
            pendingColdTimeMs = nowMs
            return UpdateResult()
        }

        // Case 2: Already localized — time-aligned soft (X, Y) drift fusion (keep 100% Pinpoint IMU heading)
        if (!PoseFusionHelper.FUSION_ENABLED) return UpdateResult()
        if (abs(angularVelDegPerSec) > MOVING_FUSION_MAX_OMEGA_DEG_S) return UpdateResult()

        val mt1Usable = visionEstimate != null &&
            visionEstimate.isValid &&
            visionEstimate.tagCount >= PoseFusionHelper.MIN_REQUIRED_TAG_COUNT &&
            visionEstimate.ambiguity <= PoseFusionHelper.MAX_ALLOWED_AMBIGUITY_METERS &&
            visionEstimate.avgDistInches > 0.0 &&
            visionEstimate.avgDistInches <= PoseFusionHelper.MAX_TRUSTED_DISTANCE_INCHES &&
            abs(angularVelDegPerSec) <= PoseFusionHelper.MAX_ANGULAR_SPEED_DEG_PER_SEC

        val visX: Double
        val visY: Double
        val visDist: Double
        val visTags: Int
        val frameTs: Double
        val latencySec: Double
        val weightScale: Double
        val canTriggerCollisionRecovery: Boolean

        if (mt1Usable) {
            visX = visionEstimate.pose.x()
            visY = visionEstimate.pose.y()
            visDist = visionEstimate.avgDistInches
            visTags = visionEstimate.tagCount
            frameTs = visionEstimate.frameTimestampMs
            latencySec = visionEstimate.totalLatencySec.coerceIn(0.0, 0.12)
            weightScale = 1.0
            canTriggerCollisionRecovery = visionEstimate.ambiguity <= COLLISION_RECOVERY_MAX_AMBIGUITY_M &&
                abs(angularVelDegPerSec) <= COLLISION_RECOVERY_MAX_OMEGA_DEG_S &&
                translationalSpeedInPerSec <= COLLISION_RECOVERY_MAX_SPEED_IN_S
        } else if (PoseFusionHelper.ENABLE_SINGLE_TAG_IMU_FALLBACK && imuAssistedSupplier != null) {
            // Estimate capture-time heading before invoking pure-Kotlin IMU-assisted 16-tag solver
            val estLatencySec = (frameLatencySec ?: visionEstimate?.totalLatencySec ?: 0.040).coerceIn(0.0, 0.12)
            val estCapMs = nowMs - (estLatencySec * 1000.0).toLong()
            val capHeading = poseHistory.sampleAt(estCapMs)?.headingDeg
                ?: AprilTagAimOptimizer.wrapDegrees(odomHeadingDeg - angularVelDegPerSec * estLatencySec)
            val imuEst = imuAssistedSupplier.invoke(capHeading) ?: return UpdateResult()
            if (imuEst.horizontalDistanceInches <= 0.0 ||
                imuEst.horizontalDistanceInches > PoseFusionHelper.MAX_TRUSTED_DISTANCE_INCHES
            ) {
                return UpdateResult()
            }
            visX = imuEst.xInches
            visY = imuEst.yInches
            visDist = imuEst.horizontalDistanceInches
            visTags = imuEst.tagCount
            frameTs = imuEst.frameTimestampMs
            latencySec = imuEst.totalLatencySec.coerceIn(0.0, 0.12)
            weightScale = if (imuEst.tagCount >= PoseFusionHelper.MIN_REQUIRED_TAG_COUNT) 1.0 else 0.45
            canTriggerCollisionRecovery = imuEst.tagCount >= COLD_START_MIN_TAGS &&
                abs(angularVelDegPerSec) <= COLLISION_RECOVERY_MAX_OMEGA_DEG_S &&
                translationalSpeedInPerSec <= COLLISION_RECOVERY_MAX_SPEED_IN_S
        } else {
            return UpdateResult()
        }

        // Strict camera-frame deduplication
        if (!frameTs.isNaN() && !lastProcessedFrameTimestampMs.isNaN() && frameTs == lastProcessedFrameTimestampMs) {
            return UpdateResult()
        }
        if (!frameTs.isNaN()) {
            lastProcessedFrameTimestampMs = frameTs
        }

        if (visX !in 4.0..140.0 || visY !in 4.0..140.0) return UpdateResult()

        // Capture-timestamp alignment: compare vision(t_capture) against Pinpoint(t_capture) so moving
        // fusion never drags odometry backwards behind the driving robot!
        val captureTimeMs = nowMs - (latencySec * 1000.0).toLong()
        val histAtCap = if (latencySec > 0.0) poseHistory.sampleAt(captureTimeMs) else null
        val odomXAtCap = histAtCap?.xInches ?: (odomXIn - odomVelXInPerSec * latencySec)
        val odomYAtCap = histAtCap?.yInches ?: (odomYIn - odomVelYInPerSec * latencySec)

        val errX = visX - odomXAtCap
        val errY = visY - odomYAtCap
        val driftDist = hypot(errX, errY)

        if (driftDist < PoseFusionHelper.MIN_DRIFT_DEADBAND_INCHES) {
            clearRecoveryBuffer()
            return UpdateResult()
        }

        // TeleOp-only 3-distinct-frame collision recovery when a defense bump pushed Pinpoint > 12" off
        if (driftDist > PoseFusionHelper.MAX_PLAUSIBLE_DRIFT_INCHES) {
            if (!canTriggerCollisionRecovery || driftDist > COLLISION_RECOVERY_MAX_DRIFT_IN) {
                clearRecoveryBuffer()
                return UpdateResult()
            }
            val recent = !recoveryAnchorX.isNaN() && (nowMs - recoveryLastTimeMs) in 1L..600L
            if (recent && hypot(visX - recoveryAnchorX, visY - recoveryAnchorY) <= COLLISION_RECOVERY_AGREEMENT_IN) {
                recoveryConfirmCount++
                recoveryAnchorX = 0.5 * (recoveryAnchorX + visX)
                recoveryAnchorY = 0.5 * (recoveryAnchorY + visY)
                recoveryLastTimeMs = nowMs
                if (recoveryConfirmCount >= COLLISION_RECOVERY_REQUIRED_FRAMES) {
                    val recX = (odomXIn + (recoveryAnchorX - odomXAtCap)).coerceIn(4.0, 140.0)
                    val recY = (odomYIn + (recoveryAnchorY - odomYAtCap)).coerceIn(4.0, 140.0)
                    clearRecoveryBuffer()
                    poseHistory.reset()
                    collisionRecoveriesCount++
                    fusionCorrectionsCount++
                    updateActiveSide(recY)
                    return UpdateResult(
                        action = PoseAction.BLEND_XY_ONLY,
                        newXInches = recX,
                        newYInches = recY,
                        newHeadingDeg = odomHeadingDeg
                    )
                }
            } else {
                recoveryAnchorX = visX
                recoveryAnchorY = visY
                recoveryConfirmCount = 1
                recoveryLastTimeMs = nowMs
            }
            return UpdateResult()
        }

        clearRecoveryBuffer()

        val maxDist = PoseFusionHelper.MAX_TRUSTED_DISTANCE_INCHES.coerceAtLeast(24.0)
        val distanceFactor = (1.0 - (visDist / maxDist)).coerceIn(0.2, 1.0)
        val tagFactor = when {
            visTags >= 3 -> 1.0
            visTags == 2 -> 0.75
            else -> 0.55
        }
        val weight = (PoseFusionHelper.BASE_FUSION_WEIGHT * weightScale * distanceFactor * tagFactor).coerceIn(0.01, 0.18)

        val fusedX = (odomXIn + weight * errX).coerceIn(2.0, 142.0)
        val fusedY = (odomYIn + weight * errY).coerceIn(2.0, 142.0)
        // Update recent pose history in-place by shifting subsequent deltas cleanly on next tick
        fusionCorrectionsCount++
        updateActiveSide(fusedY)
        return UpdateResult(
            action = PoseAction.BLEND_XY_ONLY,
            newXInches = fusedX,
            newYInches = fusedY,
            newHeadingDeg = odomHeadingDeg
        )
    }
}
