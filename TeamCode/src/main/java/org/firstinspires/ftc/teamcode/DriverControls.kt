package org.firstinspires.ftc.teamcode

import com.pedropathing.drivetrain.DrivePowers
import org.firstinspires.ftc.teamcode.nextftc.NextGamepad
import kotlin.math.abs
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
            val fwd = -getDeadbandStick(driver1.gamepad.left_stick_y)
            val str = -getDeadbandStick(driver1.gamepad.left_stick_x)
            val rot = -getDeadbandStick(driver1.gamepad.right_stick_x)
            return DrivePowers(fwd, str, rot)
        }

    /**
     * Driver 1 Option A: Hold Left Trigger or Left Bumper to auto-aim rotation toward AprilTag.
     */
    val isAutoAimRequested: Boolean
        get() = driver1.gamepad.left_trigger > 0.2f || driver1.gamepad.left_bumper

    /**
     * Returns drive powers with automated AprilTag centering on rotation axis (Option A).
     * Maintains full translation (forward/strafe) via Left Stick while turning to center tx on 0°.
     * If driver moves Right Stick (manual turn), manual control overrides auto-aim.
     */
    fun getDrivePowersWithAutoAim(targetTxDegrees: Double?, isTagValid: Boolean): DrivePowers {
        val fwd = -getDeadbandStick(driver1.gamepad.left_stick_y)
        val str = -getDeadbandStick(driver1.gamepad.left_stick_x)
        val manualRot = -getDeadbandStick(driver1.gamepad.right_stick_x)

        val rot = if (isAutoAimRequested && isTagValid && targetTxDegrees != null && abs(manualRot) < 0.05) {
            val kP = 0.022 // Proportional gain
            val minPower = 0.08 // Static friction compensation
            val error = targetTxDegrees
            if (abs(error) > 0.5) {
                val p = (-error * kP).coerceIn(-0.45, 0.45)
                val s = sign(p)
                s * (abs(p) + minPower).coerceAtMost(0.45)
            } else {
                0.0
            }
        } else {
            manualRot
        }

        return DrivePowers(fwd, str, rot)
    }

    // --- Driver 2 Controls (Continuous Mechanism Polling) ---

    val spinUpLaunchers: Boolean
        get() = driver2.gamepad.a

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
