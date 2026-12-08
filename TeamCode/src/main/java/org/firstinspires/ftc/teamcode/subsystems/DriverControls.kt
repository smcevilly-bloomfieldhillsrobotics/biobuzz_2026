package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.config.Config
import com.pedropathing.drivetrain.DrivePowers
import org.firstinspires.ftc.teamcode.nextftc.NextGamepad
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.pow
import kotlin.math.sign
import kotlin.math.tan

/**
 * DriverControls centralizes all input mapping for Driver 1 (Drivetrain)
 * and Driver 2 (Subsystems), utilizing NextFTC's NextGamepad.
 *
 * Dedicated controls:
 * - Driver 1: Drivetrain movement and odometry reset
 * - Driver 2: Launcher spin-up, triggers, intake, and launcher speed adjustments
 */
@Config
class DriverControls(private val driver1: NextGamepad, private val driver2: NextGamepad) {

    companion object {
        // Reference aim offset at AIM_REFERENCE_DISTANCE_INCHES (56.0"): -5.0° (~-4.90" lateral barrel parallax)
        @JvmField var STATIC_AIM_OFFSET_DEGREES = -5.0
        @JvmField var AIM_REFERENCE_DISTANCE_INCHES = 56.0
        @JvmField var AIM_ANGULAR_BIAS_DEGREES = 0.0
        @JvmField var USE_DISTANCE_PARALLAX_AIM_OFFSET = true

        // Auto Aim PIDF Parameters (Tunable via FTC Dashboard or AutoAimPIDTuner OpMode)
        @JvmField var KP = 0.011
        @JvmField var KD = 0.003
        @JvmField var KF = 0.09
        @JvmField var MAX_TURN_POWER = 1.0
        @JvmField var USE_GYRO_FUSED_AIM = true
        @JvmField var USE_STRAFE_LEAD_COMPENSATION = true
        const val AUTO_AIM_TRIGGER_THRESHOLD = 0.1f

        @JvmStatic
        fun isLeftTriggerAutoAimPulled(driver1LeftTrigger: Float, driver2LeftTrigger: Float): Boolean =
            driver1LeftTrigger > AUTO_AIM_TRIGGER_THRESHOLD || driver2LeftTrigger > AUTO_AIM_TRIGGER_THRESHOLD

        /**
         * Computes the distance-compensated lateral barrel parallax aim offset (degrees).
         * Matches [STATIC_AIM_OFFSET_DEGREES] (-5.0°) at [AIM_REFERENCE_DISTANCE_INCHES] (56.0")
         * while scaling smoothly via `atan2(lateralOffsetIn, distanceInches)` across 24"–100".
         */
        @JvmStatic
        @JvmOverloads
        fun computeAimOffsetDegrees(distanceInches: Double? = null): Double {
            if (!USE_DISTANCE_PARALLAX_AIM_OFFSET ||
                distanceInches == null ||
                !distanceInches.isFinite() ||
                distanceInches <= 0.0
            ) {
                return STATIC_AIM_OFFSET_DEGREES + AIM_ANGULAR_BIAS_DEGREES
            }
            val lateralOffsetInches = AIM_REFERENCE_DISTANCE_INCHES * tan(Math.toRadians(STATIC_AIM_OFFSET_DEGREES))
            val clampedDist = distanceInches.coerceAtLeast(18.0)
            return Math.toDegrees(atan2(lateralOffsetInches, clampedDist)) + AIM_ANGULAR_BIAS_DEGREES
        }
    }

    /** Helper for stick deadbands and exponential sensitivity scaling curves. */
    private fun getDeadbandStick(raw: Float, deadband: Float = 0.05f, exponent: Double = 1.0): Double {
        if (abs(raw) < deadband) return 0.0
        val s = sign(raw.toDouble())
        val scaled = ((abs(raw) - deadband) / (1.0 - deadband))
        return s * abs(scaled).pow(exponent)
    }

    // --- Driver 1 Controls (Continuous Drivetrain Polling) ---

    /** Normalized drive powers with stick deadband, correct signs, and inversions applied */
    val drivePowers: DrivePowers
        get() {
            val forward = -driver1.gamepad.left_stick_y.toDouble()
            val strafe = -driver1.gamepad.left_stick_x.toDouble()
            val rotate = -driver1.gamepad.right_stick_x.toDouble() // Inverted to correct rotation

            val fwd = if (abs(forward) > 0.05) forward else 0.0
            val str = if (abs(strafe) > 0.05) strafe else 0.0
            val rot = if (abs(rotate) > 0.05) rotate else 0.0

            return DrivePowers(fwd, str, rot)
        }

    private var lastErrorTx = 0.0
    private var lastTimeSec = 0.0
    private var lastVisionTimestampMs = Double.NaN
    private var lastVisionDerivative = 0.0
    private val gyroAimTracker = AprilTagAimOptimizer.GyroFusedAimTracker()

    /**
     * Auto-aim activates while Left Trigger (LT) is held on EITHER Gamepad 1 or Gamepad 2.
     * Releasing Left Trigger immediately restores manual rotation control.
     */
    val isAutoAimRequested: Boolean
        get() = isLeftTriggerAutoAimPulled(
            driver1LeftTrigger = driver1.gamepad.left_trigger,
            driver2LeftTrigger = driver2.gamepad.left_trigger
        )

    /**
     * Target angle offset relative to center:
     * Distance-aware barrel parallax anchored at [STATIC_AIM_OFFSET_DEGREES] @ 56.0".
     */
    fun getAimOffsetDegrees(distanceInches: Double? = null): Double {
        return computeAimOffsetDegrees(distanceInches)
    }

    /**
     * Backward-compatible property when distance is not provided.
     */
    val aimOffsetDegrees: Double
        get() = getAimOffsetDegrees(null)

    /** True if the robot is aimed within tolerance of the target angle. */
    var isAimedAtTarget = false
        private set

    /** Latest live signed aiming error in degrees (gyro-fused when Pinpoint is available). */
    var lastAimErrorDegrees: Double? = null
        private set

    /** True when the last aim update used Pinpoint IMU fusion between vision frames. */
    var isUsingGyroFusion = false
        private set

    /**
     * Returns drive powers with automated AprilTag centering on rotation axis.
     * Maintains full translation (forward/strafe) via Left Stick while turning.
     *
     * When [odomHeadingDeg] and [odomHeadingVelDegPerSec] are supplied from the goBILDA Pinpoint
     * IMU (and [USE_GYRO_FUSED_AIM] is enabled), fresh Limelight frames anchor a latency-compensated
     * target heading while the Pinpoint IMU bridges between camera frames and supplies smooth
     * angular velocity for [KD] (zero stale-frame D-term spikes).
     */
    fun getDrivePowersWithAutoAim(
        targetTxDegrees: Double?,
        isTagValid: Boolean,
        targetDistanceInches: Double? = null,
        speedScale: Double = 1.0,
        odomHeadingDeg: Double? = null,
        odomHeadingVelDegPerSec: Double? = null,
        visionTimestampMs: Double? = null,
        visionLatencySec: Double = 0.0,
        forceAutoAim: Boolean = false,
        odomVelXInPerSec: Double = 0.0,
        odomVelYInPerSec: Double = 0.0
    ): DrivePowers {
        val forward = -driver1.gamepad.left_stick_y.toDouble() * speedScale
        val strafe = -driver1.gamepad.left_stick_x.toDouble() * speedScale
        val manualRotate = -driver1.gamepad.right_stick_x.toDouble() * speedScale // Inverted to correct rotation

        val fwd = if (abs(forward) > 0.05 * speedScale) forward else 0.0
        val str = if (abs(strafe) > 0.05 * speedScale) strafe else 0.0
        val manualRot = if (abs(manualRotate) > 0.05 * speedScale) manualRotate else 0.0

        val nowMs = System.currentTimeMillis()
        val aimOffset = getAimOffsetDegrees(targetDistanceInches)

        val useGyro = USE_GYRO_FUSED_AIM && odomHeadingDeg != null && odomHeadingVelDegPerSec != null
        isUsingGyroFusion = useGyro

        val liveError: Double? = if (useGyro) {
            gyroAimTracker.update(
                nowMs = nowMs,
                odomHeadingDeg = odomHeadingDeg,
                odomHeadingVelDegPerSec = odomHeadingVelDegPerSec,
                visionTxDeg = targetTxDegrees,
                visionValid = isTagValid,
                aimOffsetDeg = aimOffset,
                visionTimestampMs = visionTimestampMs,
                visionLatencySec = visionLatencySec,
                odomVelXInPerSec = odomVelXInPerSec,
                odomVelYInPerSec = odomVelYInPerSec,
                targetDistanceInches = targetDistanceInches,
                enableStrafeLead = USE_STRAFE_LEAD_COMPENSATION
            )
        } else {
            gyroAimTracker.reset()
            if (isTagValid && targetTxDegrees != null) targetTxDegrees - aimOffset else null
        }

        lastAimErrorDegrees = liveError

        val autoAimActive = forceAutoAim || isAutoAimRequested
        val rot = if (autoAimActive && liveError != null && abs(manualRot) < 0.05) {
            val absError = abs(liveError)

            // 1. Hysteresis Deadband logic
            if (isAimedAtTarget) {
                // We are currently locked on. Only break lock if error gets too large.
                if (absError > 1.5) {
                    isAimedAtTarget = false
                }
            } else {
                // We are currently tracking. Require a tighter tolerance to achieve lock.
                if (absError <= 0.75) {
                    isAimedAtTarget = true
                }
            }

            val derivative = if (useGyro) {
                // Relative angular error rate: d(odomHeading - targetHeading)/dt = odomHeadingVel - targetBearingVel
                odomHeadingVelDegPerSec - gyroAimTracker.latestTargetBearingVelDegPerSec
            } else {
                val currentTimeSec = nowMs / 1000.0
                val isNewVisionFrame = visionTimestampMs == null ||
                    lastVisionTimestampMs.isNaN() ||
                    visionTimestampMs != lastVisionTimestampMs
                if (isNewVisionFrame) {
                    val dt = if (lastTimeSec > 0.0) (currentTimeSec - lastTimeSec).coerceIn(0.010, 0.15) else 0.02
                    lastVisionDerivative = if (lastTimeSec > 0.0) (liveError - lastErrorTx) / dt else 0.0
                    lastErrorTx = liveError
                    lastTimeSec = currentTimeSec
                    if (visionTimestampMs != null) {
                        lastVisionTimestampMs = visionTimestampMs
                    }
                } else {
                    // Repeated identical Limelight frame: smoothly decay D instead of 0/spike chatter
                    lastVisionDerivative *= 0.7
                }
                lastVisionDerivative
            }

            if (!isAimedAtTarget) {
                val pTerm = -liveError * KP
                val dTerm = -derivative * KD

                // Feedforward term to overcome static friction in direction of movement
                val fTerm = if (absError > 0.05) -sign(liveError) * KF else 0.0

                // Total PDF power
                val rawPower = pTerm + dTerm + fTerm
                rawPower.coerceIn(-MAX_TURN_POWER, MAX_TURN_POWER)
            } else {
                0.0
            }
        } else {
            // Even when not auto-aiming, report whether robot is inside target lock window
            isAimedAtTarget = liveError != null && abs(liveError) <= 1.0
            lastTimeSec = 0.0
            lastVisionTimestampMs = Double.NaN
            lastVisionDerivative = 0.0
            manualRot
        }

        return DrivePowers(fwd, str, rot)
    }

    // --- Driver 2 Controls (Continuous Mechanism Polling) ---

    // Launcher flywheels turned ON via Button 'A' (Driver 2 'A', or Driver 1 'A' in solo/fallback)
    val spinUpLaunchers: Boolean
        get() = driver2.gamepad.a || driver1.gamepad.a

    val nectarLauncherTrigger: Float
        get() = driver2.gamepad.right_trigger

    val pollenLauncherTrigger: Float
        get() = driver2.gamepad.left_trigger

    val intakeForward: Boolean
        get() = driver2.gamepad.right_bumper

    val intakeReverse: Boolean
        get() = driver2.gamepad.left_bumper

    // --- Discrete Event Bindings ---

    /**
     * Binds one-shot events using NextGamepad's onPress.
     * Driver 1 controls odometry reset.
     * Driver 2 D-Pad Up/Down controls the scooper servo.
     * Driver 2 D-Pad Left/Right controls launcher tuning.
     */
    fun bind(
        onResetOdometry: (() -> Unit)? = null,
        onScooperUp: (() -> Unit)? = null,
        onScooperDown: (() -> Unit)? = null,
        onNectarVelocityUp: (() -> Unit)? = null,
        onNectarVelocityDown: (() -> Unit)? = null,
        onPollenVelocityUp: (() -> Unit)? = null,
        onPollenVelocityDown: (() -> Unit)? = null,
    ) {
        // Driver 1: Odometry reset
        onResetOdometry?.let { driver1.back.onPress(it) }

        // Driver 2 D-Pad Up/Down: Scooper servo control (or Nectar tuning fallback)
        onScooperUp?.let { driver2.dpadUp.onPress(it) } ?: onNectarVelocityUp?.let { driver2.dpadUp.onPress(it) }
        onScooperDown?.let { driver2.dpadDown.onPress(it) } ?: onNectarVelocityDown?.let { driver2.dpadDown.onPress(it) }

        // Driver 2 D-Pad Left/Right: Speed adjustments
        onPollenVelocityUp?.let { driver2.dpadRight.onPress(it) }
        onPollenVelocityDown?.let { driver2.dpadLeft.onPress(it) }
    }
}
