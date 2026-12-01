package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.config.Config
import com.pedropathing.drivetrain.DrivePowers
import org.firstinspires.ftc.teamcode.nextftc.NextGamepad
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.pow
import kotlin.math.sign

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
        // Static aim offset: -5.0 degrees
        @JvmField var STATIC_AIM_OFFSET_DEGREES = -5.0

        // Auto Aim PIDF Parameters (Tunable via FTC Dashboard or AutoAimPIDTuner OpMode)
        @JvmField var KP = 0.011
        @JvmField var KD = 0.003
        @JvmField var KF = 0.09
        @JvmField var MAX_TURN_POWER = 1.0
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

    /**
     * Auto-aim activates when Left Trigger is pulled (or Driver 2 holds 'X'):
     * - UNLESS Driver 2 holds 'Y' to temporarily disable auto-aim.
     */
    val isAutoAimRequested: Boolean
        get() {
            // Holding 'Y' on Gamepad 2 (or Gamepad 1 fallback) disables auto-aim
            if (driver2.gamepad.y || driver1.gamepad.y) return false

            val leftTriggerPulled = driver2.gamepad.left_trigger > 0.1f || driver1.gamepad.left_trigger > 0.1f
            return leftTriggerPulled || driver2.gamepad.x || driver1.gamepad.x
        }

    /**
     * Target angle offset relative to center:
     * Static -5.0° offset.
     */
    fun getAimOffsetDegrees(distanceInches: Double? = null): Double {
        return STATIC_AIM_OFFSET_DEGREES
    }

    /**
     * Backward-compatible property when distance is not provided.
     */
    val aimOffsetDegrees: Double
        get() = getAimOffsetDegrees(null)

    /** True if the robot is aimed within tolerance of the target angle. */
    var isAimedAtTarget = false
        private set

    /**
     * Returns drive powers with automated AprilTag centering on rotation axis.
     * Maintains full translation (forward/strafe) via Left Stick while turning.
     * Auto-aim activates ONLY when an AprilTag is detected AND Button X is held on Gamepad 2 (or triggers pressed).
     * Includes a deadband tolerance of 1.0° to prevent oscillation.
     * Operates at gentler, slower turn speeds for smooth settling.
     */
    fun getDrivePowersWithAutoAim(
        targetTxDegrees: Double?,
        isTagValid: Boolean,
        targetDistanceInches: Double? = null,
        speedScale: Double = 1.0
    ): DrivePowers {
        val forward = -driver1.gamepad.left_stick_y.toDouble() * speedScale
        val strafe = -driver1.gamepad.left_stick_x.toDouble() * speedScale
        val manualRotate = -driver1.gamepad.right_stick_x.toDouble() * speedScale // Inverted to correct rotation

        val fwd = if (abs(forward) > 0.05 * speedScale) forward else 0.0
        val str = if (abs(strafe) > 0.05 * speedScale) strafe else 0.0
        val manualRot = if (abs(manualRotate) > 0.05 * speedScale) manualRotate else 0.0

        val rot = if (isAutoAimRequested && isTagValid && targetTxDegrees != null && abs(manualRot) < 0.05) {
            val error = targetTxDegrees - getAimOffsetDegrees(targetDistanceInches)
            val absError = abs(error)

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

            val currentTimeSec = System.currentTimeMillis() / 1000.0
            val dt = if (lastTimeSec > 0.0) (currentTimeSec - lastTimeSec).coerceIn(0.005, 0.1) else 0.02
            val derivative = if (lastTimeSec > 0.0) (error - lastErrorTx) / dt else 0.0
            lastErrorTx = error
            lastTimeSec = currentTimeSec

            if (!isAimedAtTarget) {
                val pTerm = -error * KP
                val dTerm = -derivative * KD

                // Feedforward term to overcome static friction in direction of movement
                val fTerm = if (abs(error) > 0.05) -sign(error) * KF else 0.0

                // Total PDF power
                val rawPower = pTerm + dTerm + fTerm
                rawPower.coerceIn(-MAX_TURN_POWER, MAX_TURN_POWER)
            } else {
                0.0
            }
        } else {
            // Even when not auto-aiming, if tag is visible calculate if robot happens to be inside target circle
            if (isTagValid && targetTxDegrees != null) {
                val error = targetTxDegrees - getAimOffsetDegrees(targetDistanceInches)
                isAimedAtTarget = abs(error) <= 1.0
            } else {
                isAimedAtTarget = false
            }
            lastTimeSec = 0.0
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
