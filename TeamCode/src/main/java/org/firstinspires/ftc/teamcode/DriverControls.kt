package org.firstinspires.ftc.teamcode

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
class DriverControls(private val driver1: NextGamepad, private val driver2: NextGamepad) {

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
     * Auto-aim turned ON when driver 1 holds 'A'.
     */
    val isAutoAimRequested: Boolean
        get() = driver1.gamepad.a

    /**
     * Returns drive powers with automated AprilTag centering on rotation axis.
     * Maintains full translation (forward/strafe) via Left Stick while turning.
     * Auto-aim activates ONLY when an AprilTag is detected AND Button A is held.
     * When no AprilTag is detected or A is released, control is 100% manual.
     * If driver moves Right Stick (manual turn), manual control overrides auto-aim.
     */
    fun getDrivePowersWithAutoAim(targetTxDegrees: Double?, isTagValid: Boolean): DrivePowers {
        val forward = -driver1.gamepad.left_stick_y.toDouble()
        val strafe = -driver1.gamepad.left_stick_x.toDouble()
        val manualRotate = -driver1.gamepad.right_stick_x.toDouble() // Inverted to correct rotation

        val fwd = if (abs(forward) > 0.05) forward else 0.0
        val str = if (abs(strafe) > 0.05) strafe else 0.0
        val manualRot = if (abs(manualRotate) > 0.05) manualRotate else 0.0

        val rot = if (isAutoAimRequested && isTagValid && targetTxDegrees != null && abs(manualRot) < 0.05) {
            val kP = 0.030 // Proportional gain
            val kD = 0.000 // Derivative gain
            val minPower = 0.08 // Static friction compensation
            val error = targetTxDegrees

            val currentTimeSec = System.currentTimeMillis() / 1000.0
            val dt = if (lastTimeSec > 0.0) (currentTimeSec - lastTimeSec).coerceIn(0.005, 0.1) else 0.02
            val derivative = if (lastTimeSec > 0.0) (error - lastErrorTx) / dt else 0.0
            lastErrorTx = error
            lastTimeSec = currentTimeSec

            if (abs(error) > 0.5) {
                val p = (-error * kP - derivative * kD).coerceIn(-0.45, 0.45)
                val s = sign(p)
                s * (abs(p) + minPower).coerceAtMost(0.45)
            } else {
                0.0
            }
        } else {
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
     * Driver 1 controls odometry reset and automated routine triggers.
     * Driver 2 D-Pad adjusts launcher speed.
     */
    fun bind(
        onResetOdometry: (() -> Unit)? = null,
        onTriggerCornerSequence: (() -> Unit)? = null,
        onCancelAutoSequence: (() -> Unit)? = null,
        onNectarVelocityUp: (() -> Unit)? = null,
        onNectarVelocityDown: (() -> Unit)? = null,
        onPollenVelocityUp: (() -> Unit)? = null,
        onPollenVelocityDown: (() -> Unit)? = null,
    ) {
        // Driver 1: Odometry reset, Auto Corner Sequence trigger (X) and Cancel (B)
        onResetOdometry?.let { driver1.back.onPress(it) }
        onTriggerCornerSequence?.let { driver1.x.onPress(it) }
        onCancelAutoSequence?.let { driver1.b.onPress(it) }

        // Driver 2 D-Pad: Speed adjustment (Velocity)
        onNectarVelocityUp?.let { driver2.dpadUp.onPress(it) }
        onNectarVelocityDown?.let { driver2.dpadDown.onPress(it) }

        onPollenVelocityUp?.let { driver2.dpadRight.onPress(it) }
        onPollenVelocityDown?.let { driver2.dpadLeft.onPress(it) }
    }
}
