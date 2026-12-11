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
 * 2. Exact `30°` upward camera pitch rotation + `+2.375"` (right) / `-2.94"` (back) robot-center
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

    // Confirmed physical Hive ball-entry opening heights above floor (inches):
    // When TIPPED_UP, the tilted scoring opening spans 54.0" (low lip) to 66.0" (high lip) -> 60.0" sweet spot.
    const val HIVE_TIPPED_UP_ENTRY_MIN_HEIGHT_INCHES = 54.0
    const val HIVE_TIPPED_UP_ENTRY_SWEET_SPOT_HEIGHT_INCHES = 60.0
    const val HIVE_TIPPED_UP_ENTRY_MAX_HEIGHT_INCHES = 66.0
    const val HIVE_TIPPED_DOWN_ENTRY_MIN_HEIGHT_INCHES = 40.5
    const val HIVE_TIPPED_DOWN_ENTRY_SWEET_SPOT_HEIGHT_INCHES = 46.5
    const val HIVE_TIPPED_DOWN_ENTRY_MAX_HEIGHT_INCHES = 52.5

    data class CameraMount(
        val offsetRightInches: Double = 2.375,   // 2.375" RIGHT of robot center (+X = right)
        val offsetForwardInches: Double = -2.94, // 2.94" BACK from robot center (+Z = forward)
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

    data class ImuAssistedPoseEstimate(
        val xInches: Double,
        val yInches: Double,
        val faceGroup: Int,
        val tagCount: Int,
        val horizontalDistanceInches: Double,
        val hiveState: HiveCellState,
        val frameTimestampMs: Double = Double.NaN,
        val totalLatencySec: Double = 0.0
    )

    data class KotlinColdStartEstimate(
        val xInches: Double,
        val yInches: Double,
        val headingDeg: Double,
        val faceGroup: Int,
        val tagCount: Int,
        val horizontalDistanceInches: Double,
        val hiveState: HiveCellState,
        val frameTimestampMs: Double = Double.NaN,
        val totalLatencySec: Double = 0.0
    )

    /**
     * Computes exact 3D straight-line (slant) distance from a robot vertical reference height
     * [referenceHeightInches] (e.g., camera lens `15.5"`, launcher exit height, or floor `0.0"`)
     * to a Hive target at physical height [targetHeightInches] and horizontal floor distance
     * [horizontalDistanceInches]:
     *   `D_3D = sqrt(D_horiz^2 + (H_target - h_ref)^2)`
     */
    @JvmStatic
    @JvmOverloads
    fun compute3dSlantDistanceInches(
        horizontalDistanceInches: Double,
        targetHeightInches: Double,
        referenceHeightInches: Double = 0.0
    ): Double {
        if (horizontalDistanceInches <= 0.0 || !horizontalDistanceInches.isFinite()) return 0.0
        val deltaH = targetHeightInches - referenceHeightInches
        return hypot(horizontalDistanceInches, deltaH)
    }

    /**
     * Field heading (degrees, Pedro Pathing frame: `90°` North, `270°` South) of a robot looking
     * straight head-on (`yaw = 0°`) into the specified Hive [faceGroup] (`0..3`).
     */
    @JvmStatic
    fun faceInwardHeadingDegrees(faceGroup: Int): Double =
        if (faceGroup == 1 || faceGroup == 2) 90.0 else 270.0

    /**
     * Exact Pedro Pathing `(X, Y)` floor coordinates of any of the 4 Center Hive 4-tag cell centers
     * (`faceGroup` `0`=Red Far `30..33`, `1`=Red Aud `34..37`, `2`=Blue Aud `38..41`, `3`=Blue Far `42..45`)
     * in either physical bistable stop ([HiveCellState.TIPPED_UP] or [HiveCellState.TIPPED_DOWN]).
     */
    @JvmStatic
    @JvmOverloads
    fun getHiveFaceCenterPedroXY(
        faceGroup: Int,
        hiveState: HiveCellState,
        tipMagnitudeDeg: Double = 27.0
    ): Pair<Double, Double>? {
        if (faceGroup !in 0..3) return null
        val isAudienceFace = (faceGroup == 1 || faceGroup == 2)
        val isBlueFace = (faceGroup == 2 || faceGroup == 3)
        val x0 = if (isAudienceFace) +HIVE_FMAP_FACE_X_INCHES else -HIVE_FMAP_FACE_X_INCHES
        val y0 = if (isBlueFace) +HIVE_FMAP_FACE_Y_INCHES else -HIVE_FMAP_FACE_Y_INCHES
        val zOffsetFromPivot = HIVE_STATE_SPLIT_HEIGHT_INCHES - HIVE_PIVOT_HEIGHT_INCHES

        // Audience UP / Far DOWN tilts at +theta; Audience DOWN / Far UP tilts at -theta
        val signedThetaDeg = when {
            isAudienceFace && hiveState == HiveCellState.TIPPED_UP -> +abs(tipMagnitudeDeg)
            isAudienceFace && hiveState == HiveCellState.TIPPED_DOWN -> -abs(tipMagnitudeDeg)
            !isAudienceFace && hiveState == HiveCellState.TIPPED_UP -> -abs(tipMagnitudeDeg)
            else -> +abs(tipMagnitudeDeg)
        }
        val thetaRad = Math.toRadians(signedThetaDeg)
        val fmapFaceX = x0 * cos(thetaRad) + zOffsetFromPivot * sin(thetaRad)
        val pedroX = 72.0 + y0
        val pedroY = 72.0 - fmapFaceX
        return Pair(pedroX, pedroY)
    }

    /**
     * Solves global robot `(X, Y)` in Pedro Pathing coordinates from **1 to 4 visible Hive tags**
     * across ALL 16 Center Hive fiducials (`30..45`, including opponent and `TIPPED_DOWN` faces)
     * by combining Pinpoint's drift-free IMU heading at capture time with smooth 2D `tx` cell-center
     * projection and pitch-invariant 3D slant distance (zero single-tag PnP flip ambiguity!).
     *
     * Safety guards:
     * - Rejects tags inside the mid-swing transition height band (`38.5"..45.5"`) unless confirmed by multi-tag MT1 tilt.
     * - Rejects grazing single-tag sightings (`|yaw| > 52°`, `|tx| > 26°`, or `dist > 85"`).
     */
    @JvmStatic
    @JvmOverloads
    fun solveImuAssistedPositionXY(
        samples: List<RawFiducialSample>,
        headingAtCaptureDeg: Double,
        mount: CameraMount = CameraMount(),
        tippedUpHeightInches: Double = DEFAULT_TIPPED_UP_HEIGHT_INCHES,
        tippedDownHeightInches: Double = DEFAULT_TIPPED_DOWN_HEIGHT_INCHES,
        mt1HiveAngleDeg: Double? = null,
        frameTimestampMs: Double = Double.NaN,
        totalLatencySec: Double = 0.0
    ): ImuAssistedPoseEstimate? {
        if (samples.isEmpty() || !headingAtCaptureDeg.isFinite()) return null
        val fused = fuseCluster(
            samples = samples,
            filterRange = 30..45,
            ignoreUpsideDown = true,
            mount = mount,
            useCellCenterProjection = true,
            use2dTxForLateral = true,
            usePitchInvariantDistance = true,
            tippedUpHeightInches = tippedUpHeightInches,
            tippedDownHeightInches = tippedDownHeightInches,
            mt1HiveAngleDeg = mt1HiveAngleDeg,
            requireElevated = false
        ) ?: return null

        val faceGroup = faceGroupFor(fused.primaryId)
        if (faceGroup !in 0..3) return null
        if (fused.horizontalDistanceInches !in 16.0..100.0) return null

        // Guard 1: Reject mid-swing seesaw motion between bistable stops unless multi-tag MT1 tilt is known
        val rawH = fused.avgTagHeightInches
        val hasMt1Tilt = mt1HiveAngleDeg != null && mt1HiveAngleDeg.isFinite() && abs(mt1HiveAngleDeg) >= 8.0
        if (!hasMt1Tilt && (rawH.isNaN() || rawH in 38.5..45.5)) {
            return null
        }

        // Guard 2: Stricter geometry envelope when relying on a single tag
        if (fused.tagCount == 1) {
            if (fused.horizontalDistanceInches > 85.0) return null
            if (abs(fused.txDegrees) > 26.0) return null
            if (abs(fused.yawDegrees) > 52.0) return null
        }

        val tipMag = if (hasMt1Tilt) abs(mt1HiveAngleDeg).coerceIn(15.0, 35.0) else 27.0
        val (cellX, cellY) = getHiveFaceCenterPedroXY(faceGroup, fused.hiveState, tipMag) ?: return null

        // Exact yaw angle of robot relative to facing this Hive face head-on (0.1° Pinpoint IMU precision)
        val faceInwardDeg = faceInwardHeadingDegrees(faceGroup)
        val psiDeg = wrapDegrees(headingAtCaptureDeg - faceInwardDeg)
        if (abs(psiDeg) > 78.0) return null
        val psiRad = Math.toRadians(psiDeg)
        val cosPsi = cos(psiRad)
        val sinPsi = sin(psiRad)

        val pitchRad = Math.toRadians(mount.pitchUpDegrees)
        val cosP = cos(pitchRad)
        val sinP = sin(pitchRad)
        val stateHeightIn = if (fused.hiveState == HiveCellState.TIPPED_UP) {
            tippedUpHeightInches
        } else {
            tippedDownHeightInches
        }
        val expectedDeltaUpIn = stateHeightIn - mount.heightInches

        // Project each upright 3D tag on the winning face to the 4-tag cell center using exact IMU yaw psi,
        // eliminating both pitch-angle distortion AND angled single-tag depth bias (-s_i * sin(psi))!
        var weightedRightSum = 0.0
        var weightedFwdSum = 0.0
        var weightSum = 0.0
        for (s in samples) {
            if (faceGroupFor(s.id) != faceGroup) continue
            val camX = s.camXInches ?: continue
            val camY = s.camYInches ?: continue
            val camZ = s.camZInches ?: continue
            if (camZ <= 1.0) continue
            val upsideDown = abs(s.rollDegrees) > 90.0 || abs(s.pitchDegrees) > 90.0
            if (upsideDown && !(fused.tagCount >= 2 && abs(s.rollDegrees) <= 75.0)) continue

            val w = s.targetArea.coerceAtLeast(0.05)
            val camSlant = sqrt(camX * camX + camY * camY + camZ * camZ)
            val pitchRotFwd = camZ * cosP + camY * sinP
            val horizSq = camSlant * camSlant - expectedDeltaUpIn * expectedDeltaUpIn - camX * camX
            val horizFwdFromCam = if (horizSq > 1.0) sqrt(horizSq) else pitchRotFwd.coerceAtLeast(1.0)
            val lateralFromCam = camZ * tan(Math.toRadians(s.tx2dDegrees))

            // Tag lateral coordinate on face (+right when viewing head-on: -6.496", -2.756", +2.756", +6.496")
            val sRightOnFaceIn = -tagToCellCenterRightInches(s.id)
            val cellRightFromCam = lateralFromCam - sRightOnFaceIn * cosPsi
            val cellFwdFromCam = horizFwdFromCam + sRightOnFaceIn * sinPsi

            weightedRightSum += cellRightFromCam * w
            weightedFwdSum += cellFwdFromCam * w
            weightSum += w
        }

        val robotX: Double
        val robotY: Double
        val solvedHorizDist: Double
        if (weightSum > 0.0) {
            val robotRightCenterIn = (weightedRightSum / weightSum) + mount.offsetRightInches
            val robotFwdCenterIn = ((weightedFwdSum / weightSum) + mount.offsetForwardInches).coerceAtLeast(1.0)
            val headingRad = Math.toRadians(headingAtCaptureDeg)
            val cosH = cos(headingRad)
            val sinH = sin(headingRad)
            val deltaFieldX = robotFwdCenterIn * cosH + robotRightCenterIn * sinH
            val deltaFieldY = robotFwdCenterIn * sinH - robotRightCenterIn * cosH
            robotX = cellX - deltaFieldX
            robotY = cellY - deltaFieldY
            solvedHorizDist = hypot(deltaFieldX, deltaFieldY)
        } else {
            val bearingFieldRad = Math.toRadians(wrapDegrees(headingAtCaptureDeg - fused.txDegrees))
            robotX = cellX - fused.horizontalDistanceInches * cos(bearingFieldRad)
            robotY = cellY - fused.horizontalDistanceInches * sin(bearingFieldRad)
            solvedHorizDist = fused.horizontalDistanceInches
        }
        if (robotX !in 4.0..140.0 || robotY !in 4.0..140.0) return null

        return ImuAssistedPoseEstimate(
            xInches = robotX,
            yInches = robotY,
            faceGroup = faceGroup,
            tagCount = fused.tagCount,
            horizontalDistanceInches = solvedHorizDist,
            hiveState = fused.hiveState,
            frameTimestampMs = frameTimestampMs,
            totalLatencySec = totalLatencySec
        )
    }

    /**
     * Pure-Kotlin multi-tag (`>= 2` tags on a Hive face) 3-DOF `(X, Y, Heading)` cold-start pose
     * solver for standalone TeleOp without relying on Limelight's internal `.fmap` `botpose`.
     *
     * Solves robot heading from the known horizontal 4-tag face baseline (`s_i in {-6.496, -2.756, +2.756, +6.496}`)
     * using pitch-invariant forward depth + 2D sub-pixel lateral rays `(x_i, z_i) = (x_c + s_i cos(psi), z_c - s_i sin(psi))`,
     * optionally cross-smoothed with agreeing fiducial `yawDegrees`, then delegates `(X, Y)` to
     * [solveImuAssistedPositionXY].
     */
    @JvmStatic
    @JvmOverloads
    fun solveKotlinColdStartPose(
        samples: List<RawFiducialSample>,
        mount: CameraMount = CameraMount(),
        tippedUpHeightInches: Double = DEFAULT_TIPPED_UP_HEIGHT_INCHES,
        tippedDownHeightInches: Double = DEFAULT_TIPPED_DOWN_HEIGHT_INCHES,
        frameTimestampMs: Double = Double.NaN,
        totalLatencySec: Double = 0.0
    ): KotlinColdStartEstimate? {
        if (samples.size < 2) return null
        val fused = fuseCluster(
            samples = samples,
            filterRange = 30..45,
            ignoreUpsideDown = true,
            mount = mount,
            useCellCenterProjection = true,
            use2dTxForLateral = true,
            usePitchInvariantDistance = true,
            tippedUpHeightInches = tippedUpHeightInches,
            tippedDownHeightInches = tippedDownHeightInches,
            requireElevated = false
        ) ?: return null

        if (fused.tagCount < 2) return null
        val faceGroup = faceGroupFor(fused.primaryId)
        if (faceGroup !in 0..3) return null
        if (fused.avgTagHeightInches.isNaN() || fused.avgTagHeightInches in 38.5..45.5) return null

        val pitchRad = Math.toRadians(mount.pitchUpDegrees)
        val cosP = cos(pitchRad)
        val sinP = sin(pitchRad)
        val stateHeightIn = if (fused.hiveState == HiveCellState.TIPPED_UP) {
            tippedUpHeightInches
        } else {
            tippedDownHeightInches
        }
        val expectedDeltaUpIn = stateHeightIn - mount.heightInches

        data class FacePoint(val sIn: Double, val xIn: Double, val zIn: Double, val weight: Double, val yawDeg: Double, val cleanOrient: Boolean)
        val pts = ArrayList<FacePoint>(4)
        for (raw in samples) {
            if (faceGroupFor(raw.id) != faceGroup) continue
            val camX = raw.camXInches ?: continue
            val camY = raw.camYInches ?: continue
            val camZ = raw.camZInches ?: continue
            if (camZ <= 1.0) continue
            val upsideDown = abs(raw.rollDegrees) > 90.0 || abs(raw.pitchDegrees) > 90.0
            if (upsideDown && abs(raw.rollDegrees) > 75.0) continue

            val camSlant = sqrt(camX * camX + camY * camY + camZ * camZ)
            val pitchRotFwd = camZ * cosP + camY * sinP
            val horizSq = camSlant * camSlant - expectedDeltaUpIn * expectedDeltaUpIn - camX * camX
            val zFwd = if (horizSq > 1.0) sqrt(horizSq) else pitchRotFwd.coerceAtLeast(1.0)
            val xRight = camZ * tan(Math.toRadians(raw.tx2dDegrees))
            val sOnFace = -tagToCellCenterRightInches(raw.id)
            val cleanOrient = !upsideDown && abs(raw.yawDegrees) in 0.05..60.0
            pts.add(FacePoint(sOnFace, xRight, zFwd, raw.targetArea.coerceAtLeast(0.05), raw.yawDegrees, cleanOrient))
        }
        if (pts.size < 2) return null

        val minS = pts.minOf { it.sIn }
        val maxS = pts.maxOf { it.sIn }
        if (maxS - minS < 3.5) return null

        val wTotal = pts.sumOf { it.weight }.coerceAtLeast(1e-6)
        val meanS = pts.sumOf { it.sIn * it.weight } / wTotal
        val meanX = pts.sumOf { it.xIn * it.weight } / wTotal
        val meanZ = pts.sumOf { it.zIn * it.weight } / wTotal

        var varS = 0.0
        var covSX = 0.0
        var covSZ = 0.0
        for (pt in pts) {
            val ds = pt.sIn - meanS
            varS += pt.weight * ds * ds
            covSX += pt.weight * ds * (pt.xIn - meanX)
            covSZ += pt.weight * ds * (pt.zIn - meanZ)
        }
        if (varS <= 1.0) return null

        // Implied horizontal tag-spacing scale check (~1.0 for consistent multi-tag 3D depths)
        val impliedBaselineScale = hypot(covSX, covSZ) / varS
        if (impliedBaselineScale !in 0.55..1.55) return null

        val psiBaselineDeg = Math.toDegrees(atan2(-covSZ, covSX))
        val cleanOrientPts = pts.filter { it.cleanOrient }
        val psiDeg = if (cleanOrientPts.isNotEmpty()) {
            val wYaw = cleanOrientPts.sumOf { it.weight }.coerceAtLeast(1e-6)
            val pnpPsiDeg = -(cleanOrientPts.sumOf { it.yawDeg * it.weight } / wYaw)
            val diff = wrapDegrees(pnpPsiDeg - psiBaselineDeg)
            if (abs(diff) <= 12.0) wrapDegrees(psiBaselineDeg + 0.5 * diff) else psiBaselineDeg
        } else {
            psiBaselineDeg
        }
        if (abs(psiDeg) > 55.0) return null

        val solvedHeadingDeg = wrapDegrees(faceInwardHeadingDegrees(faceGroup) + psiDeg)
        val faceSamples = samples.filter { faceGroupFor(it.id) == faceGroup }
        val xyEst = solveImuAssistedPositionXY(
            samples = faceSamples,
            headingAtCaptureDeg = solvedHeadingDeg,
            mount = mount,
            tippedUpHeightInches = tippedUpHeightInches,
            tippedDownHeightInches = tippedDownHeightInches,
            frameTimestampMs = frameTimestampMs,
            totalLatencySec = totalLatencySec
        ) ?: return null

        if (xyEst.horizontalDistanceInches !in 14.0..96.0) return null

        return KotlinColdStartEstimate(
            xInches = xyEst.xInches,
            yInches = xyEst.yInches,
            headingDeg = solvedHeadingDeg,
            faceGroup = faceGroup,
            tagCount = pts.size,
            horizontalDistanceInches = xyEst.horizontalDistanceInches,
            hiveState = xyEst.hiveState,
            frameTimestampMs = frameTimestampMs,
            totalLatencySec = totalLatencySec
        )
    }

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
        solvedTagHeightInches: Double? = null,
        target3dHeightInches: Double? = null,
        reference3dHeightInches: Double = mount.heightInches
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

        val stateHeightIn = solvedTagHeightInches ?: if (hiveState == HiveCellState.TIPPED_UP) {
            tippedUpHeightInches
        } else {
            tippedDownHeightInches
        }

        // Pitch-invariant horizontal forward distance: R_3D^2 = camX^2 + camY^2 + camZ^2 is 100%
        // invariant to camera pitch mount error, eliminating coupled distance/height distortion!
        val horizFwdFromCamIn = if (usePitchInvariantDistance) {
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
        val dist3dIn = if (usePitchInvariantDistance) {
            val effectiveTarget3dHeight = target3dHeightInches?.takeIf { it.isFinite() && it > 0.0 } ?: stateHeightIn
            compute3dSlantDistanceInches(horizDistIn, effectiveTarget3dHeight, reference3dHeightInches)
        } else {
            sqrt(robotRightIn * robotRightIn + deltaHeightFromCamIn * deltaHeightFromCamIn + txRobotFwdIn * txRobotFwdIn)
        }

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
        requireElevated: Boolean = true,
        tippedUpTarget3dHeightInches: Double? = null,
        tippedDownTarget3dHeightInches: Double? = null,
        reference3dHeightInches: Double = mount.heightInches
    ): FusedClusterTarget? {
        if (samples.isEmpty()) return null

        val projected = samples.mapNotNull { s ->
            if (filterRange != null && s.id !in filterRange) return@mapNotNull null
            val prelimProj = projectTag(
                sample = s,
                mount = mount,
                minElevatedHeightInches = minElevatedHeightInches,
                useCellCenterProjection = useCellCenterProjection,
                use2dTxForLateral = use2dTxForLateral,
                usePitchInvariantDistance = usePitchInvariantDistance,
                tippedUpHeightInches = tippedUpHeightInches,
                tippedDownHeightInches = tippedDownHeightInches,
                mt1HiveAngleDeg = mt1HiveAngleDeg,
                solvedTagHeightInches = solvedTagHeightInches,
                reference3dHeightInches = reference3dHeightInches
            )
            val custom3dTargetH = if (prelimProj.hiveState == HiveCellState.TIPPED_UP) {
                tippedUpTarget3dHeightInches
            } else {
                tippedDownTarget3dHeightInches
            }
            if (usePitchInvariantDistance && custom3dTargetH != null && custom3dTargetH.isFinite() && custom3dTargetH > 0.0) {
                prelimProj.copy(
                    distanceInches = compute3dSlantDistanceInches(
                        prelimProj.horizontalDistanceInches,
                        custom3dTargetH,
                        reference3dHeightInches
                    )
                )
            } else {
                prelimProj
            }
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
     * Active tracking tier used by [GyroFusedAimTracker] on the latest control loop tick.
     */
    enum class AimSource {
        NONE,
        VISION_LIVE,
        FIELD_POSE_BLIND,
        LOCAL_ODOM_ANCHOR,
        HEADING_FALLBACK
    }

    /**
     * Immutable historical Pinpoint pose snapshot used for exact latency interpolation.
     */
    data class PoseHistorySample(
        val timestampMs: Long,
        val xInches: Double,
        val yInches: Double,
        val headingDeg: Double
    )

    /**
     * Zero-allocation circular ring buffer storing recent Pinpoint `(t, x, y, heading)` samples
     * (~250ms history at 100Hz+) so camera capture latency can be compensated by exact pose
     * interpolation instead of linear velocity extrapolation (eliminating `0.5 * α * t²` overshoot
     * during rapid angular acceleration and deceleration).
     */
    class PoseHistoryBuffer(
        private val maxAgeMs: Long = 300L,
        capacity: Int = 40
    ) {
        private val cap = capacity.coerceAtLeast(4)
        private val times = LongArray(cap)
        private val xs = DoubleArray(cap)
        private val ys = DoubleArray(cap)
        private val headings = DoubleArray(cap)
        private var head = 0 // index of next write
        private var count = 0

        fun reset() {
            head = 0
            count = 0
        }

        fun record(timestampMs: Long, xInches: Double, yInches: Double, headingDeg: Double) {
            if (count > 0) {
                val lastIdx = (head - 1 + cap) % cap
                if (timestampMs < times[lastIdx]) {
                    // Clock jumped backwards (e.g. test reset): restart buffer cleanly
                    reset()
                } else if (timestampMs == times[lastIdx]) {
                    xs[lastIdx] = xInches
                    ys[lastIdx] = yInches
                    headings[lastIdx] = headingDeg
                    return
                }
            }
            times[head] = timestampMs
            xs[head] = xInches
            ys[head] = yInches
            headings[head] = headingDeg
            head = (head + 1) % cap
            if (count < cap) count++
        }

        /**
         * Interpolates the robot pose at [targetTimeMs] if bracketed by recorded history within
         * [maxAgeMs] of the latest sample; returns `null` if insufficient history is available.
         */
        fun sampleAt(targetTimeMs: Long): PoseHistorySample? {
            if (count < 2) return null
            val newestIdx = (head - 1 + cap) % cap
            val oldestIdx = (head - count + cap) % cap
            val newestTime = times[newestIdx]
            val oldestTime = times[oldestIdx]
            if (newestTime - targetTimeMs > maxAgeMs) return null
            if (targetTimeMs < oldestTime || targetTimeMs > newestTime) return null

            // Walk backward from newest (latency is typically only 2–6 samples back)
            var prevIdx = newestIdx
            for (step in 1 until count) {
                val curIdx = (newestIdx - step + cap) % cap
                val t0 = times[curIdx]
                val t1 = times[prevIdx]
                if (targetTimeMs in t0..t1) {
                    val span = (t1 - t0).toDouble()
                    val alpha = if (span > 0.0) ((targetTimeMs - t0) / span).coerceIn(0.0, 1.0) else 0.0
                    val interpX = xs[curIdx] + alpha * (xs[prevIdx] - xs[curIdx])
                    val interpY = ys[curIdx] + alpha * (ys[prevIdx] - ys[curIdx])
                    val deltaH = wrapDegrees(headings[prevIdx] - headings[curIdx])
                    val interpH = wrapDegrees(headings[curIdx] + alpha * deltaH)
                    return PoseHistorySample(targetTimeMs, interpX, interpY, interpH)
                }
                prevIdx = curIdx
            }
            return null
        }
    }

    /**
     * Computes exact analytical bearing rate (deg/sec, CCW positive) from robot `(odomX, odomY)`
     * moving at `(odomVelX, odomVelY)` toward a stationary 2D point `(targetX, targetY)`.
     */
    @JvmStatic
    fun computePointBearingRateDegPerSec(
        odomXIn: Double,
        odomYIn: Double,
        targetXIn: Double,
        targetYIn: Double,
        odomVelXInPerSec: Double,
        odomVelYInPerSec: Double
    ): Double {
        val dx = targetXIn - odomXIn
        val dy = targetYIn - odomYIn
        val rSq = (dx * dx + dy * dy).coerceAtLeast(18.0 * 18.0)
        // d/dt [atan2(targetY - y, targetX - x)] = (dy * vx - dx * vy) / (dx^2 + dy^2)
        val omegaRadPerSec = (dy * odomVelXInPerSec - dx * odomVelYInPerSec) / rSq
        return Math.toDegrees(omegaRadPerSec)
    }

    /**
     * Bridges Limelight's 25–60 FPS AprilTag updates with the goBILDA Pinpoint IMU heading and
     * 2D odometry pose/velocity so TeleOp & Auto aiming tracks seamlessly at full control-loop rate:
     * 1. Exact pose-history interpolation across camera capture latency (zero `0.5 * α * t²` overshoot).
     * 2. Tag-count & spin-rate weighted complementary vision filter (eliminates single-tag frame twitch).
     * 3. 3-tier blind-aim continuity when no AprilTag is visible:
     *    - [AimSource.FIELD_POSE_BLIND]: exact 2D bearing to the alliance Hive cell from global field pose,
     *    - [AimSource.LOCAL_ODOM_ANCHOR]: persistent 2D target point anchored in Pinpoint's local frame,
     *    - [AimSource.HEADING_FALLBACK]: coarse heading pre-turn when neither pose nor prior anchor exists.
     */
    class GyroFusedAimTracker(
        private val holdWindowMs: Long = 220L,
        private val maxLatencyCompSec: Double = 0.080,
        private val localAnchorHoldMs: Long = 6_000L
    ) {
        private var targetHeadingDeg: Double? = null
        private var lastVisionTimestampMs: Double = Double.NaN
        private var lastUpdateClockMs: Long = 0L
        private var lastLoopClockMs: Long = 0L
        private var lastAppliedAimOffsetDeg: Double = Double.NaN

        // Persistent 2D target anchor in Pinpoint odometry coordinates (survives multi-second dropouts)
        private var localAnchorTargetXIn: Double? = null
        private var localAnchorTargetYIn: Double? = null
        private var lastLocalAnchorClockMs: Long = 0L

        private val poseHistory = PoseHistoryBuffer()

        var latestTargetBearingVelDegPerSec: Double = 0.0
            private set

        var latestAimSource: AimSource = AimSource.NONE
            private set

        var latestEstimatedDistanceInches: Double? = null
            private set

        var latestTargetHeadingDeg: Double? = null
            private set

        /** True ONLY while actively backed by a fresh vision confirmation within [holdWindowMs]. */
        val isVisionConfirmed: Boolean
            get() = latestAimSource == AimSource.VISION_LIVE

        fun reset() {
            targetHeadingDeg = null
            lastVisionTimestampMs = Double.NaN
            lastUpdateClockMs = 0L
            lastLoopClockMs = 0L
            lastAppliedAimOffsetDeg = Double.NaN
            localAnchorTargetXIn = null
            localAnchorTargetYIn = null
            lastLocalAnchorClockMs = 0L
            poseHistory.reset()
            latestTargetBearingVelDegPerSec = 0.0
            latestAimSource = AimSource.NONE
            latestEstimatedDistanceInches = null
            latestTargetHeadingDeg = null
        }

        /**
         * Updates the tracked target heading whenever a fresh Limelight frame arrives (and bridges
         * seamlessly between frames and through blind/no-tag segments using Pinpoint pose/heading),
         * returning the live signed aiming error in degrees (positive = target is to the RIGHT of
         * desired aim, matching Limelight `tx - aimOffset`), or `null` if no target source is active.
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
            enableStrafeLead: Boolean = true,
            odomXIn: Double? = null,
            odomYIn: Double? = null,
            visionTagCount: Int = 1,
            fieldTargetXIn: Double? = null,
            fieldTargetYIn: Double? = null,
            fallbackHeadingDeg: Double? = null,
            enableVisionComplementaryFilter: Boolean = true,
            aimOffsetForDistance: ((Double) -> Double)? = null
        ): Double? {
            val dtSec = if (lastLoopClockMs > 0L && nowMs > lastLoopClockMs) {
                ((nowMs - lastLoopClockMs) / 1000.0).coerceIn(0.0, 0.080)
            } else {
                0.0
            }
            lastLoopClockMs = nowMs

            val hasOdomXY = odomXIn != null && odomYIn != null && odomXIn.isFinite() && odomYIn.isFinite()
            poseHistory.record(
                timestampMs = nowMs,
                xInches = if (hasOdomXY) odomXIn else 0.0,
                yInches = if (hasOdomXY) odomYIn else 0.0,
                headingDeg = odomHeadingDeg
            )

            val wasVisionLive = targetHeadingDeg != null && (nowMs - lastUpdateClockMs) in 0L..holdWindowMs
            if (targetHeadingDeg != null &&
                !lastAppliedAimOffsetDeg.isNaN() &&
                aimOffsetDeg.isFinite() &&
                aimOffsetDeg != lastAppliedAimOffsetDeg
            ) {
                // Shift tracked target heading immediately on barrel-offset transitions (0 ms camera/filter lag)
                targetHeadingDeg = wrapDegrees(targetHeadingDeg!! + (aimOffsetDeg - lastAppliedAimOffsetDeg))
            }
            if (aimOffsetDeg.isFinite()) {
                lastAppliedAimOffsetDeg = aimOffsetDeg
            }
            var anchoredThisStep = false

            if (visionValid && visionTxDeg != null) {
                val isNewFrame = visionTimestampMs == null ||
                    lastVisionTimestampMs.isNaN() ||
                    visionTimestampMs != lastVisionTimestampMs

                if (isNewFrame) {
                    val clampedLatency = visionLatencySec.coerceIn(0.0, maxLatencyCompSec)
                    val captureTimeMs = nowMs - (clampedLatency * 1000.0).toLong()
                    val histPose = if (clampedLatency > 0.0) poseHistory.sampleAt(captureTimeMs) else null

                    // Exact historical pose lookup when buffered; fall back to linear velocity back-projection
                    val headingAtCapture = histPose?.headingDeg
                        ?: (odomHeadingDeg - odomHeadingVelDegPerSec * clampedLatency)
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
                    val measuredTargetNow = wrapDegrees(rawTargetHeading + bearingRate * clampedLatency)

                    val prevTarget = targetHeadingDeg
                    targetHeadingDeg = if (enableVisionComplementaryFilter && wasVisionLive && prevTarget != null) {
                        // Advance previous tracked heading across dtSec before blending so filter has zero lag
                        val predictedPrev = if (enableStrafeLead && dtSec > 0.0) {
                            wrapDegrees(prevTarget + bearingRate * dtSec)
                        } else {
                            prevTarget
                        }
                        val innovation = wrapDegrees(measuredTargetNow - predictedPrev)
                        val alpha = if (abs(innovation) > 4.5) {
                            1.0
                        } else {
                            var baseAlpha = if (visionTagCount >= 2) 0.65 else 0.42
                            if (abs(odomHeadingVelDegPerSec) > 90.0) {
                                baseAlpha *= 0.60
                            }
                            baseAlpha
                        }
                        wrapDegrees(predictedPrev + alpha * innovation)
                    } else {
                        measuredTargetNow
                    }

                    // Anchor 2D cell-center target in Pinpoint's frame for multi-second blind continuity
                    if (hasOdomXY && targetDistanceInches != null && targetDistanceInches.isFinite() && targetDistanceInches > 10.0) {
                        val xAtCap = histPose?.xInches ?: (odomXIn - odomVelXInPerSec * clampedLatency)
                        val yAtCap = histPose?.yInches ?: (odomYIn - odomVelYInPerSec * clampedLatency)
                        val cellBearingAtCapRad = Math.toRadians(wrapDegrees(headingAtCapture - visionTxDeg))
                        val measTargetX = xAtCap + targetDistanceInches * cos(cellBearingAtCapRad)
                        val measTargetY = yAtCap + targetDistanceInches * sin(cellBearingAtCapRad)

                        val prevAx = localAnchorTargetXIn
                        val prevAy = localAnchorTargetYIn
                        val anchorFresh = prevAx != null && prevAy != null && (nowMs - lastLocalAnchorClockMs) in 0L..localAnchorHoldMs
                        if (anchorFresh && hypot(measTargetX - prevAx, measTargetY - prevAy) <= 12.0) {
                            val anchorAlpha = if (visionTagCount >= 2) 0.40 else 0.25
                            localAnchorTargetXIn = prevAx + anchorAlpha * (measTargetX - prevAx)
                            localAnchorTargetYIn = prevAy + anchorAlpha * (measTargetY - prevAy)
                        } else {
                            localAnchorTargetXIn = measTargetX
                            localAnchorTargetYIn = measTargetY
                        }
                        lastLocalAnchorClockMs = nowMs
                    }

                    latestTargetBearingVelDegPerSec = bearingRate
                    if (visionTimestampMs != null) {
                        lastVisionTimestampMs = visionTimestampMs
                    }
                    lastUpdateClockMs = nowMs
                    anchoredThisStep = true
                }
            }

            // Tier 0: Live vision (or short gyro-bridged hold <= holdWindowMs)
            val currentTarget = targetHeadingDeg
            if (currentTarget != null && (nowMs - lastUpdateClockMs) in 0L..holdWindowMs) {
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
                latestAimSource = AimSource.VISION_LIVE
                latestTargetHeadingDeg = propagatedTarget
                latestEstimatedDistanceInches = targetDistanceInches
                return wrapDegrees(odomHeadingDeg - propagatedTarget)
            } else if (currentTarget != null) {
                targetHeadingDeg = null
            }

            // Helper to compute exact 2D blind bearing + analytical angular velocity toward a 2D target point
            fun track2dPoint(txIn: Double, tyIn: Double, source: AimSource): Double {
                val dx = txIn - odomXIn!!
                val dy = tyIn - odomYIn!!
                val dist = hypot(dx, dy).coerceAtLeast(18.0)
                val cellBearingDeg = Math.toDegrees(atan2(dy, dx))
                val resolvedOffset = aimOffsetForDistance?.invoke(dist) ?: aimOffsetDeg
                val desiredHeadingDeg = wrapDegrees(cellBearingDeg + resolvedOffset)
                val bearingRate = if (enableStrafeLead) {
                    computePointBearingRateDegPerSec(
                        odomXIn = odomXIn,
                        odomYIn = odomYIn,
                        targetXIn = txIn,
                        targetYIn = tyIn,
                        odomVelXInPerSec = odomVelXInPerSec,
                        odomVelYInPerSec = odomVelYInPerSec
                    )
                } else 0.0
                latestAimSource = source
                latestTargetHeadingDeg = desiredHeadingDeg
                latestTargetBearingVelDegPerSec = bearingRate
                latestEstimatedDistanceInches = dist
                return wrapDegrees(odomHeadingDeg - desiredHeadingDeg)
            }

            // Tier 1: Global field-pose blind aiming (works 360° from anywhere on the field!)
            if (hasOdomXY &&
                fieldTargetXIn != null && fieldTargetYIn != null &&
                fieldTargetXIn.isFinite() && fieldTargetYIn.isFinite()
            ) {
                return track2dPoint(fieldTargetXIn, fieldTargetYIn, AimSource.FIELD_POSE_BLIND)
            }

            // Tier 2: Persistent local-frame 2D target anchor (survives multi-second dropouts without global pose)
            val ax = localAnchorTargetXIn
            val ay = localAnchorTargetYIn
            if (hasOdomXY && ax != null && ay != null && (nowMs - lastLocalAnchorClockMs) in 0L..localAnchorHoldMs) {
                return track2dPoint(ax, ay, AimSource.LOCAL_ODOM_ANCHOR)
            } else if (ax != null) {
                localAnchorTargetXIn = null
                localAnchorTargetYIn = null
            }

            // Tier 3: Pure heading fallback (coarse pre-turn toward known heading when X/Y unavailable)
            if (fallbackHeadingDeg != null && fallbackHeadingDeg.isFinite()) {
                val wrappedFallback = wrapDegrees(fallbackHeadingDeg)
                latestAimSource = AimSource.HEADING_FALLBACK
                latestTargetHeadingDeg = wrappedFallback
                latestTargetBearingVelDegPerSec = 0.0
                latestEstimatedDistanceInches = null
                return wrapDegrees(odomHeadingDeg - wrappedFallback)
            }

            latestAimSource = AimSource.NONE
            latestTargetBearingVelDegPerSec = 0.0
            latestTargetHeadingDeg = null
            latestEstimatedDistanceInches = null
            return null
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
