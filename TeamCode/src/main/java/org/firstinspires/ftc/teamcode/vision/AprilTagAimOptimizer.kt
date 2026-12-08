package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.legacy.*

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Physical bistable state of a BIOBUZZ Center Hive face.
 * There is no flat resting state in gameplay — each 4-tag face is strictly either [TIPPED_UP]
 * (~48.5"–49.5" tag height, elevated scoring position) or [TIPPED_DOWN] (~35.0"–36.5" tag height).
 */
enum class HiveCellState {
    TIPPED_UP,
    TIPPED_DOWN
}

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

    // Bistable physical Hive geometry (derived from 43.95" pivot & BIOBUZZ_HiveFlat_*.fmap 0° CAD reference)
    const val DEFAULT_TIPPED_UP_HEIGHT_INCHES = 49.0
    const val DEFAULT_TIPPED_DOWN_HEIGHT_INCHES = 35.5
    const val HIVE_STATE_SPLIT_HEIGHT_INCHES = 42.3228
    const val HIVE_PIVOT_HEIGHT_INCHES = 43.95
    const val HIVE_FMAP_FACE_X_INCHES = 0.32 * METERS_TO_INCHES   // 12.598"
    const val HIVE_FMAP_FACE_Y_INCHES = 0.3235 * METERS_TO_INCHES // 12.736"
    const val FMAP_CONFIGURED_TAG_SIZE_MM = 82.5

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
        val yawDegrees: Double,
        val hiveState: HiveCellState = HiveCellState.TIPPED_UP,
        val camSlantDistanceInches: Double = 0.0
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
        val yawDegrees: Double,
        val hiveState: HiveCellState = HiveCellState.TIPPED_UP,
        val avgCamSlantDistanceInches: Double = 0.0
    )

    data class Mt1CellKinematics(
        val hiveState: HiveCellState,
        val solvedTagHeightInches: Double,
        val horizontalDistanceInches: Double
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
     * Classifies whether a Hive face (`0..3`) is physically [HiveCellState.TIPPED_UP] or
     * [HiveCellState.TIPPED_DOWN], preferring multi-tag [mt1HiveAngleDeg] when reliable and
     * falling back to pitch-rotated height relative to [splitHeightInches] (42.32" pivot plane).
     */
    @JvmStatic
    fun classifyHiveCellState(
        faceGroup: Int,
        pitchRotatedHeightInches: Double,
        mt1HiveAngleDeg: Double? = null,
        splitHeightInches: Double = HIVE_STATE_SPLIT_HEIGHT_INCHES
    ): HiveCellState {
        if (mt1HiveAngleDeg != null && mt1HiveAngleDeg.isFinite() && abs(mt1HiveAngleDeg) >= 4.0 && faceGroup in 0..3) {
            val isAudienceFace = (faceGroup == 1 || faceGroup == 2) // 34..37 (Red Aud), 38..41 (Blue Aud)
            val isUp = if (isAudienceFace) mt1HiveAngleDeg > 0.0 else mt1HiveAngleDeg < 0.0
            return if (isUp) HiveCellState.TIPPED_UP else HiveCellState.TIPPED_DOWN
        }
        return if (!pitchRotatedHeightInches.isNaN() && pitchRotatedHeightInches < splitHeightInches) {
            HiveCellState.TIPPED_DOWN
        } else {
            HiveCellState.TIPPED_UP
        }
    }

    /**
     * Computes exact rotated 3D cell-center kinematics `(hiveState, solvedTagHeightInches, horizontalDistanceInches)`
     * from a reliable multi-tag [MT1VisionLocalizer.VisionEstimate] across the full 13.0" 4-tag face baseline.
     */
    @JvmStatic
    fun computeMt1CellKinematics(
        faceGroup: Int,
        mt1PoseXInches: Double,
        mt1PoseYInches: Double,
        mt1HiveAngleDeg: Double
    ): Mt1CellKinematics? {
        if (faceGroup !in 0..3) return null
        val isAudienceFace = (faceGroup == 1 || faceGroup == 2)
        val isBlueFace = (faceGroup == 2 || faceGroup == 3)
        val x0 = if (isAudienceFace) +HIVE_FMAP_FACE_X_INCHES else -HIVE_FMAP_FACE_X_INCHES
        val y0 = if (isBlueFace) +HIVE_FMAP_FACE_Y_INCHES else -HIVE_FMAP_FACE_Y_INCHES
        val zOffsetFromPivot = HIVE_STATE_SPLIT_HEIGHT_INCHES - HIVE_PIVOT_HEIGHT_INCHES // -1.627"

        val thetaRad = Math.toRadians(mt1HiveAngleDeg)
        val cosT = cos(thetaRad)
        val sinT = sin(thetaRad)

        val fmapFaceX = x0 * cosT + zOffsetFromPivot * sinT
        val fmapFaceY = y0
        // Map .fmap (+X_fmap = South/-Y_pedro, +Y_fmap = East/+X_pedro) to Pedro (0..144) to match MT1VisionLocalizer.pose
        val pedroFaceX = 72.0 + fmapFaceY
        val pedroFaceY = 72.0 - fmapFaceX
        val solvedHeight = HIVE_PIVOT_HEIGHT_INCHES + zOffsetFromPivot * cosT + x0 * sinT
        val horizDist = hypot(mt1PoseXInches - pedroFaceX, mt1PoseYInches - pedroFaceY)
        val state = classifyHiveCellState(faceGroup, solvedHeight, mt1HiveAngleDeg)
        return Mt1CellKinematics(state, solvedHeight, horizDist)
    }

    /**
     * Solves the true physical camera upward pitch angle (degrees) from a known tape-measure/Pinpoint
     * robot-center horizontal distance [knownRobotHorizDistInches], known physical tag height
     * [knownTagHeightInches] (e.g. 49.0" TIPPED_UP), and observed 2D vertical offset [ty2dDegrees].
     */
    @JvmStatic
    fun solvePhysicalCameraPitchDeg(
        knownRobotHorizDistInches: Double,
        knownTagHeightInches: Double,
        ty2dDegrees: Double,
        mount: CameraMount = CameraMount()
    ): Double {
        val camHorizFwd = (knownRobotHorizDistInches - mount.offsetForwardInches).coerceAtLeast(1.0)
        val deltaH = knownTagHeightInches - mount.heightInches
        val elevationDeg = Math.toDegrees(atan2(deltaH, camHorizFwd))
        return elevationDeg - ty2dDegrees
    }

    /**
     * Computes the 3D PnP depth scale ratio (`reportedCamSlantIn / expectedCamSlantIn`).
     * A ratio near `1.00` confirms Limelight Web UI's `Tag Size (mm)` matches `82.5 mm`;
     * otherwise `82.5 * ratio` reveals the misconfigured tag size currently entered in the Web UI.
     */
    @JvmStatic
    fun solveLimelightTagSizeScale(
        knownRobotHorizDistInches: Double,
        knownTagHeightInches: Double,
        reportedCamSlantInches: Double,
        mount: CameraMount = CameraMount()
    ): Double {
        val camHorizFwd = (knownRobotHorizDistInches - mount.offsetForwardInches).coerceAtLeast(1.0)
        val camRight = -mount.offsetRightInches
        val deltaH = knownTagHeightInches - mount.heightInches
        val expectedSlant = sqrt(camHorizFwd * camHorizFwd + camRight * camRight + deltaH * deltaH)
        return if (expectedSlant > 1.0) reportedCamSlantInches / expectedSlant else 1.0
    }

    /**
     * Projects a single Limelight fiducial observation into robot-center horizontal coordinates,
     * supporting pitch-invariant 3D slant decomposition for bistable (`TIPPED_UP` / `TIPPED_DOWN`)
     * Hive geometry, smooth 2D `tx` lateral positioning, and per-ID cell-center projection.
     */
    @JvmStatic
    @JvmOverloads
    fun projectTag(
        sample: RawFiducialSample,
        mount: CameraMount = CameraMount(),
        minElevatedHeightInches: Double = 39.5,
        useCellCenterProjection: Boolean = true,
        use2dTxForLateral: Boolean = true,
        usePitchInvariantDistance: Boolean = true,
        tippedUpHeightInches: Double = DEFAULT_TIPPED_UP_HEIGHT_INCHES,
        tippedDownHeightInches: Double = DEFAULT_TIPPED_DOWN_HEIGHT_INCHES,
        mt1HiveAngleDeg: Double? = null,
        solvedTagHeightInches: Double? = null
    ): ProjectedTag {
        val has3d = sample.camXInches != null && sample.camYInches != null &&
            sample.camZInches != null && sample.camZInches > 1.0

        val isUpsideDown = has3d && (abs(sample.rollDegrees) > 90.0 || abs(sample.pitchDegrees) > 90.0)
        val weight = sample.targetArea.coerceAtLeast(0.05)
        val faceGroup = faceGroupFor(sample.id)

        if (!has3d) {
            return ProjectedTag(
                id = sample.id,
                faceGroup = faceGroup,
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
        val camSlantIn = sqrt(camXIn * camXIn + camYIn * camYIn + camZIn * camZIn)

        val pitchRad = Math.toRadians(mount.pitchUpDegrees)
        val cosP = cos(pitchRad)
        val sinP = sin(pitchRad)

        // Raw pitch-rotated floor height (used for elevation gate & relative movement snapshots)
        val pitchRotatedFwdIn = camZIn * cosP + camYIn * sinP
        val deltaHeightFromCamIn = camZIn * sinP - camYIn * cosP
        val tagHeightIn = mount.heightInches + deltaHeightFromCamIn

        val hiveState = classifyHiveCellState(faceGroup, tagHeightIn, mt1HiveAngleDeg)

        // 2D sub-pixel tx avoids single-tag 3D PnP horizontal jitter while keeping true scale via camZ
        val lateralFromCamIn = if (use2dTxForLateral) {
            camZIn * tan(Math.toRadians(sample.tx2dDegrees))
        } else {
            camXIn
        }

        // Pitch-invariant horizontal forward distance: R_3D^2 = camX^2 + camY^2 + camZ^2 is 100%
        // invariant to camera pitch mount error, eliminating coupled distance/height distortion!
        val horizFwdFromCamIn = if (usePitchInvariantDistance) {
            val stateHeightIn = solvedTagHeightInches ?: if (hiveState == HiveCellState.TIPPED_UP) {
                tippedUpHeightInches
            } else {
                tippedDownHeightInches
            }
            val expectedDeltaUpIn = stateHeightIn - mount.heightInches
            val horizSq = camSlantIn * camSlantIn - expectedDeltaUpIn * expectedDeltaUpIn - camXIn * camXIn
            if (horizSq > 1.0) sqrt(horizSq) else pitchRotatedFwdIn.coerceAtLeast(1.0)
        } else {
            pitchRotatedFwdIn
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

        val txRobotFwdIn = (pitchRotatedFwdIn + mount.offsetForwardInches).coerceAtLeast(1.0)
        val robotFwdIn = (horizFwdFromCamIn + mount.offsetForwardInches).coerceAtLeast(1.0)
        val robotRightIn = lateralFromCamIn + mount.offsetRightInches + cellCenterShiftRightIn

        val cellCenterTxDeg = Math.toDegrees(atan2(robotRightIn, txRobotFwdIn))
        val horizDistIn = sqrt(robotRightIn * robotRightIn + robotFwdIn * robotFwdIn)
        val dist3dIn = sqrt(robotRightIn * robotRightIn + deltaHeightFromCamIn * deltaHeightFromCamIn + txRobotFwdIn * txRobotFwdIn)

        val isElevated = if (mt1HiveAngleDeg != null && abs(mt1HiveAngleDeg) >= 4.0 && faceGroup in 0..3) {
            hiveState == HiveCellState.TIPPED_UP
        } else {
            tagHeightIn >= minElevatedHeightInches
        }

        return ProjectedTag(
            id = sample.id,
            faceGroup = faceGroup,
            cellCenterTxDegrees = cellCenterTxDeg,
            distanceInches = dist3dIn,
            horizontalDistanceInches = horizDistIn,
            tagHeightInches = tagHeightIn,
            weight = weight,
            isUpsideDown = isUpsideDown,
            isElevated = isElevated,
            rollDegrees = sample.rollDegrees,
            pitchDegrees = sample.pitchDegrees,
            yawDegrees = sample.yawDegrees,
            hiveState = hiveState,
            camSlantDistanceInches = camSlantIn
        )
    }

    /**
     * Fuses all visible alliance fiducials into a single, dropout-invariant cell-center target.
     */
    @JvmStatic
    @JvmOverloads
    fun fuseCluster(
        samples: List<RawFiducialSample>,
        filterRange: IntRange? = null,
        ignoreUpsideDown: Boolean = true,
        mount: CameraMount = CameraMount(),
        minElevatedHeightInches: Double = 39.5,
        useCellCenterProjection: Boolean = true,
        use2dTxForLateral: Boolean = true,
        usePitchInvariantDistance: Boolean = true,
        tippedUpHeightInches: Double = DEFAULT_TIPPED_UP_HEIGHT_INCHES,
        tippedDownHeightInches: Double = DEFAULT_TIPPED_DOWN_HEIGHT_INCHES,
        mt1HiveAngleDeg: Double? = null,
        solvedTagHeightInches: Double? = null,
        requireElevated: Boolean = true
    ): FusedClusterTarget? {
        if (samples.isEmpty()) return null

        val projected = samples.mapNotNull { s ->
            if (filterRange != null && s.id !in filterRange) return@mapNotNull null
            projectTag(
                sample = s,
                mount = mount,
                minElevatedHeightInches = minElevatedHeightInches,
                useCellCenterProjection = useCellCenterProjection,
                use2dTxForLateral = use2dTxForLateral,
                usePitchInvariantDistance = usePitchInvariantDistance,
                tippedUpHeightInches = tippedUpHeightInches,
                tippedDownHeightInches = tippedDownHeightInches,
                mt1HiveAngleDeg = mt1HiveAngleDeg,
                solvedTagHeightInches = solvedTagHeightInches
            )
        }
        if (projected.isEmpty()) return null

        // Single-tag PnP pitch-flip rescue: if >=1 sibling tag on the same face is clearly upright
        // and elevated, only reject a sibling tag if its ROLL is inverted (>90°), not a 1-frame pitch glitch.
        val uprightFaces = projected
            .filter { !it.isUpsideDown && (!requireElevated || it.isElevated) && it.faceGroup >= 0 }
            .map { it.faceGroup }
            .toSet()

        val accepted = projected.filter { tag ->
            val rescuedPitchGlitch = tag.isUpsideDown &&
                tag.faceGroup in uprightFaces &&
                abs(tag.rollDegrees) <= 75.0 &&
                (!requireElevated || tag.isElevated)
            val uprightOk = !ignoreUpsideDown || !tag.isUpsideDown || rescuedPitchGlitch
            uprightOk && (!requireElevated || tag.isElevated)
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
        val avgCamSlant = bestFaceTags.sumOf { it.camSlantDistanceInches * it.weight } / totalWeight
        val validHeights = bestFaceTags.mapNotNull { it.tagHeightInches.takeIf { h -> !h.isNaN() } }
        val avgHeight = if (validHeights.isNotEmpty()) validHeights.average() else Double.NaN
        val primary = bestFaceTags.maxByOrNull { it.weight } ?: bestFaceTags.first()
        val upVotes = bestFaceTags.count { it.hiveState == HiveCellState.TIPPED_UP }
        val majorityState = if (upVotes * 2 >= bestFaceTags.size) HiveCellState.TIPPED_UP else HiveCellState.TIPPED_DOWN

        return FusedClusterTarget(
            primaryId = primary.id,
            txDegrees = avgTx,
            distanceInches = avgDist,
            horizontalDistanceInches = avgHorizDist,
            avgTagHeightInches = avgHeight,
            tagCount = bestFaceTags.size,
            rollDegrees = primary.rollDegrees,
            pitchDegrees = primary.pitchDegrees,
            yawDegrees = primary.yawDegrees,
            hiveState = majorityState,
            avgCamSlantDistanceInches = avgCamSlant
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

    /**
     * 1D Pinpoint-velocity-fused horizontal distance filter:
     * - Propagates horizontal distance smoothly between camera frames using radial velocity along target bearing.
     * - Rejects single-frame 3D PnP depth spikes (`> maxSingleFrameJumpInches`) unless confirmed on consecutive frames.
     */
    class RadialDistanceFilter(
        private val holdWindowMs: Long = 300L,
        private val visionBlendAlpha: Double = 0.45,
        private val maxSingleFrameJumpInches: Double = 8.0
    ) {
        private var filteredDistInches: Double? = null
        private var pendingOutlierDistInches: Double? = null
        private var lastVisionTimestampMs: Double = Double.NaN
        private var lastVisionClockMs: Long = 0L
        private var lastLoopClockMs: Long = 0L

        fun reset() {
            filteredDistInches = null
            pendingOutlierDistInches = null
            lastVisionTimestampMs = Double.NaN
            lastVisionClockMs = 0L
            lastLoopClockMs = 0L
        }

        fun update(
            nowMs: Long,
            rawVisionHorizDistInches: Double?,
            visionValid: Boolean,
            visionTimestampMs: Double? = null,
            targetBearingFieldDeg: Double? = null,
            odomVelXInPerSec: Double = 0.0,
            odomVelYInPerSec: Double = 0.0
        ): Double? {
            val dtSec = if (lastLoopClockMs > 0L && nowMs > lastLoopClockMs) {
                ((nowMs - lastLoopClockMs) / 1000.0).coerceIn(0.0, 0.080)
            } else {
                0.0
            }
            lastLoopClockMs = nowMs

            // Propagate current estimate with Pinpoint radial velocity toward target (approaching reduces distance)
            var current = filteredDistInches
            if (current != null && targetBearingFieldDeg != null && dtSec > 0.0) {
                val thetaRad = Math.toRadians(targetBearingFieldDeg)
                val vApproachInPerSec = odomVelXInPerSec * cos(thetaRad) + odomVelYInPerSec * sin(thetaRad)
                current = (current - vApproachInPerSec * dtSec).coerceIn(10.0, 150.0)
                filteredDistInches = current
            }

            if (visionValid && rawVisionHorizDistInches != null && rawVisionHorizDistInches > 0.0) {
                val isNewFrame = visionTimestampMs == null ||
                    lastVisionTimestampMs.isNaN() ||
                    visionTimestampMs != lastVisionTimestampMs

                if (isNewFrame) {
                    if (visionTimestampMs != null) {
                        lastVisionTimestampMs = visionTimestampMs
                    }
                    lastVisionClockMs = nowMs

                    if (current == null) {
                        filteredDistInches = rawVisionHorizDistInches
                        pendingOutlierDistInches = null
                    } else {
                        val jump = abs(rawVisionHorizDistInches - current)
                        val confirmedOutlier = pendingOutlierDistInches != null &&
                            abs(rawVisionHorizDistInches - pendingOutlierDistInches!!) <= 4.0
                        if (jump > maxSingleFrameJumpInches && !confirmedOutlier) {
                            pendingOutlierDistInches = rawVisionHorizDistInches
                        } else {
                            pendingOutlierDistInches = null
                            val alpha = if (confirmedOutlier) 0.85 else visionBlendAlpha
                            filteredDistInches = current + alpha * (rawVisionHorizDistInches - current)
                        }
                    }
                }
            }

            if (filteredDistInches != null && (nowMs - lastVisionClockMs) !in 0L..holdWindowMs) {
                filteredDistInches = null
                pendingOutlierDistInches = null
            }
            return filteredDistInches
        }
    }
}
