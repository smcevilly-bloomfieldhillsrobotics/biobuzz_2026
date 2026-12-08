package org.firstinspires.ftc.teamcode.vision

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.config.Config
import com.pedropathing.math.Pose
import com.qualcomm.hardware.limelightvision.LLResult
import com.qualcomm.hardware.limelightvision.Limelight3A
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import kotlin.math.*

/**
 * MT1VisionLocalizer ported directly from Team19725_BIOBUZZ (OneMap_MT1Localizer algorithm).
 *
 * Uses Limelight 3A MegaTag1 `getBotpose()` with the Center Hive Horizontal Reference Map (.fmap).
 * Solves the ground-constraint equation (Z ≈ 0) to simultaneously calculate:
 * 1. The exact physical tilt angle of the center Hive (θ = -φ)
 * 2. The true, corrected global (X, Y, Heading) pose of the robot on the field in Pedro Pathing coordinates.
 */
@Config
class MT1VisionLocalizer(private val limelight: Limelight3A?) {

    companion object {
        const val M_TO_INCH = 39.37007874

        /**
         * Height of the center Hive pivot axis relative to the field foam tiles (in inches).
         * Calibrated parameter from Team 19725 BIOBUZZ.
         */
        @JvmField var HIVE_PIVOT_HEIGHT_INCHES = 43.95

        /** Maximum allowable tilt window for the Hive before rejecting as invalid (degrees) */
        @JvmField var HIVE_CELL_UP_ANGLE_DEG = 35.0
        @JvmField var HIVE_CELL_DOWN_ANGLE_DEG = 23.0

        /** Tolerance between position-derived tilt and orientation-derived tilt (degrees) */
        @JvmField var PITCH_CHECK_TOL_DEG = 12.0

        /** Reject stale cached frames older than 150ms on live Control Hub hardware */
        @JvmField var MAX_STALENESS_MS = 150L

        /** FTC field is 144" x 144". Center is (72, 72). Limelight fmap has (0,0) at field center. */
        const val FIELD_CENTER_OFFSET_INCHES = 72.0
    }

    enum class HiveState {
        MIDDLE,
        AUDIENCE_UP,
        AUDIENCE_DOWN,
        UNKNOWN
    }

    data class VisionEstimate(
        val pose: Pose,                   // Corrected Pedro Pathing Pose (X in 0..144, Y in 0..144, heading in radians)
        val rawPose: Pose,                // Raw Limelight Pose before tilt correction
        val hiveAngleDeg: Double,         // Tilt angle of the Hive in degrees
        val hiveState: HiveState,         // Inferred physical state of the Hive
        val tagCount: Int,                // Number of AprilTags seen
        val avgDistInches: Double,        // Average tag distance
        val ambiguity: Double,            // Planar position standard deviation / ambiguity (meters)
        val isValid: Boolean,
        val frameTimestampMs: Double = Double.NaN,
        val totalLatencySec: Double = 0.0
    )

    private var latestEstimate: VisionEstimate? = null

    /**
     * Polls the Limelight for its latest 3D MegaTag1 result and executes the Hive tilt solver.
     * Call this in your loop to refresh the vision estimate.
     */
    fun update(preFetchedResult: LLResult? = null): VisionEstimate? {
        val result = preFetchedResult ?: limelight?.latestResult ?: return null

        if (!result.isValid) {
            latestEstimate = null
            return null
        }

        if (result.controlHubTimeStamp > 0L && result.staleness > MAX_STALENESS_MS) {
            latestEstimate = null
            return null
        }

        val frameTimestampMs = if (result.timestamp > 0.0) {
            result.timestamp
        } else if (result.controlHubTimeStamp > 0L) {
            result.controlHubTimeStamp.toDouble()
        } else {
            Double.NaN
        }
        val stalenessMs = if (result.controlHubTimeStamp > 0L) result.staleness.coerceAtLeast(0L) else 0L
        val totalLatencySec = ((result.captureLatency + result.targetingLatency + stalenessMs) / 1000.0)
            .coerceIn(0.0, 0.15)

        val botpose = result.botpose ?: run {
            latestEstimate = null
            return null
        }

        val tagCount = result.botposeTagCount
        val avgDistMeters = result.botposeAvgDist
        val avgDistInches = avgDistMeters * M_TO_INCH

        // Raw 3D position in Limelight coordinates (inches, origin at field center)
        val rawXIn = botpose.position.x * M_TO_INCH
        val rawYIn = botpose.position.y * M_TO_INCH
        val rawZIn = botpose.position.z * M_TO_INCH

        val rawYawRad = botpose.orientation.getYaw(AngleUnit.RADIANS)
        val rawPitchRad = botpose.orientation.getPitch(AngleUnit.RADIANS)

        // Ambiguity / StdDevs
        val stdDevs = result.stddevMt1
        val ambiguity = if (stdDevs != null && stdDevs.size >= 2) {
            sqrt(stdDevs[0] * stdDevs[0] + stdDevs[1] * stdDevs[1])
        } else {
            Double.MAX_VALUE
        }

        // Convert raw Limelight .fmap center-origin (+X_fmap = South/Audience = -Y_pedro, +Y_fmap = East/Blue = +X_pedro)
        // into this project's Pedro Pathing field frame (X: 0=Red/Left..144=Blue/Right, Y: 0=Audience..144=Far)
        val rawPedroX = FIELD_CENTER_OFFSET_INCHES + rawYIn
        val rawPedroY = FIELD_CENTER_OFFSET_INCHES - rawXIn
        val rawPedroPose = Pose(rawPedroX, rawPedroY, normalizeRad(rawYawRad - PI / 2.0))

        // Solve ground constraint for Hive tilt φ
        val h = HIVE_PIVOT_HEIGHT_INCHES
        val a = rawXIn
        val b = rawZIn - h
        val c = -h
        val radius = hypot(a, b)

        if (radius < 1e-9 || abs(c) > radius) {
            // Cannot solve tilt geometry; fall back to raw pose with unknown state
            val estimate = VisionEstimate(
                pose = rawPedroPose,
                rawPose = rawPedroPose,
                hiveAngleDeg = 0.0,
                hiveState = HiveState.UNKNOWN,
                tagCount = tagCount,
                avgDistInches = avgDistInches,
                ambiguity = ambiguity,
                isValid = false,
                frameTimestampMs = frameTimestampMs,
                totalLatencySec = totalLatencySec
            )
            latestEstimate = estimate
            return estimate
        }

        val maxTiltRad = Math.toRadians(HIVE_CELL_UP_ANGLE_DEG)
        val phi = solvePhi(a, b, c, maxTiltRad)
        if (phi.isNaN()) {
            val estimate = VisionEstimate(
                pose = rawPedroPose,
                rawPose = rawPedroPose,
                hiveAngleDeg = 0.0,
                hiveState = HiveState.UNKNOWN,
                tagCount = tagCount,
                avgDistInches = avgDistInches,
                ambiguity = ambiguity,
                isValid = false,
                frameTimestampMs = frameTimestampMs,
                totalLatencySec = totalLatencySec
            )
            latestEstimate = estimate
            return estimate
        }

        // Degenerate frame check: verify pitch against predicted pitch
        val sinPredicted = sin(phi) * cos(rawYawRad)
        val predictedPitch = asin(sinPredicted.coerceIn(-1.0, 1.0))
        val pitchCheckErrDeg = Math.toDegrees(abs(normalizeRad(rawPitchRad - predictedPitch)))
        if (pitchCheckErrDeg > PITCH_CHECK_TOL_DEG) {
            // Degenerate z frame (camera at singularity or invalid reflection)
            latestEstimate = null
            return null
        }

        // Apply ground-plane rotational recovery (OneMap_MT1Localizer §3.3)
        val cosPhi = cos(phi)
        val sinPhi = sin(phi)
        val correctedXIn = a * cosPhi - rawZIn * sinPhi + h * sinPhi
        val correctedYIn = rawYIn

        // Yaw orientation recovery
        val r00 = cos(rawYawRad) * cos(rawPitchRad)
        val r10 = sin(rawYawRad) * cos(rawPitchRad)
        val r20 = -sin(rawPitchRad)
        val correctedYawRad = atan2(r10, cosPhi * r00 - sinPhi * r20)

        // Convert tilt-corrected .fmap coordinates (+X_fmap = -Y_pedro, +Y_fmap = +X_pedro) to Pedro Pathing (0..144)
        val correctedPedroX = FIELD_CENTER_OFFSET_INCHES + correctedYIn
        val correctedPedroY = FIELD_CENTER_OFFSET_INCHES - correctedXIn
        val correctedPedroHeading = normalizeRad(correctedYawRad - PI / 2.0)
        val correctedPose = Pose(correctedPedroX, correctedPedroY, correctedPedroHeading)

        val hiveAngleRad = -phi
        val hiveAngleDeg = Math.toDegrees(hiveAngleRad)
        val hiveState = classifyHive(hiveAngleDeg)

        val estimate = VisionEstimate(
            pose = correctedPose,
            rawPose = rawPedroPose,
            hiveAngleDeg = hiveAngleDeg,
            hiveState = hiveState,
            tagCount = tagCount,
            avgDistInches = avgDistInches,
            ambiguity = ambiguity,
            isValid = true,
            frameTimestampMs = frameTimestampMs,
            totalLatencySec = totalLatencySec
        )

        latestEstimate = estimate
        return estimate
    }

    /**
     * Returns true if vision estimate is trustworthy for robot pose resets:
     * - Valid solution
     * - Sees at least 2 AprilTags
     * - Ambiguity < threshold (default 0.15m)
     */
    fun isReliable(ambiguityThresholdMeters: Double = 0.15): Boolean {
        val est = latestEstimate ?: return false
        return est.isValid && est.tagCount >= 2 && est.ambiguity < ambiguityThresholdMeters
    }

    fun getLatestEstimate(): VisionEstimate? = latestEstimate

    private fun solvePhi(a: Double, b: Double, c: Double, maxTilt: Double): Double {
        val radius = hypot(a, b)
        val base = atan2(b, a)
        val alpha = asin((c / radius).coerceIn(-1.0, 1.0))

        val phi1 = normalizeRad(alpha - base)
        val phi2 = normalizeRad(PI - alpha - base)

        val in1 = abs(phi1) <= maxTilt
        val in2 = abs(phi2) <= maxTilt

        return when {
            in1 && in2 -> if (abs(phi1) <= abs(phi2)) phi1 else phi2
            in1 -> phi1
            in2 -> phi2
            else -> Double.NaN
        }
    }

    private fun classifyHive(thetaDeg: Double): HiveState {
        if (abs(thetaDeg) <= HIVE_CELL_DOWN_ANGLE_DEG) {
            return HiveState.MIDDLE
        }
        return if (thetaDeg > 0) HiveState.AUDIENCE_UP else HiveState.AUDIENCE_DOWN
    }

    private fun normalizeRad(angle: Double): Double {
        var res = (angle + PI) % (2 * PI)
        if (res < 0) res += 2 * PI
        return res - PI
    }
}
