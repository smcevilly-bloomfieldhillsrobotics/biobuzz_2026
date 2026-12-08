package org.firstinspires.ftc.teamcode.opmodes.tuning

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.pedropathing.revhub.drivetrains.Mecanum
import org.firstinspires.ftc.teamcode.nextftc.NextOpMode
import kotlin.math.pow
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.pedropathing.drivetrain.DrivePowers
import kotlin.math.abs
import kotlin.math.sign

/**
 * A dedicated TeleOp mode focused exclusively on the Intake, Nectar Launcher, and Pollen Launcher subsystems
 * with full driving capability.
 */
@TeleOp(name = "BioBuzz Launcher Tuning", group = "Test")
class BioBuzzLauncherTeleop : NextOpMode() {

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: Mecanum
    private lateinit var intakeLauncher: IntakeLauncherSubsystem

    override fun onInit() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
        robot.initIntakeAndLauncher(hardwareMap)

        pedroMecanum = robot.createPedroMecanum(hardwareMap)
        intakeLauncher = IntakeLauncherSubsystem(robot)

        // Independent speed adjustments using live selectable step size (1, 5, 10, 25, 50, 100, 200 ticks/sec)
        driver2.dpadUp.onPress { intakeLauncher.adjustNectarLauncherVelocity(intakeLauncher.tuningVelocityStepTicks) }
        driver2.dpadDown.onPress { intakeLauncher.adjustNectarLauncherVelocity(-intakeLauncher.tuningVelocityStepTicks) }
        driver2.dpadRight.onPress { intakeLauncher.adjustPollenLauncherVelocity(intakeLauncher.tuningVelocityStepTicks) }
        driver2.dpadLeft.onPress { intakeLauncher.adjustPollenLauncherVelocity(-intakeLauncher.tuningVelocityStepTicks) }

        driver1.dpadUp.onPress { intakeLauncher.adjustNectarLauncherVelocity(intakeLauncher.tuningVelocityStepTicks) }
        driver1.dpadDown.onPress { intakeLauncher.adjustNectarLauncherVelocity(-intakeLauncher.tuningVelocityStepTicks) }
        driver1.dpadRight.onPress { intakeLauncher.adjustPollenLauncherVelocity(intakeLauncher.tuningVelocityStepTicks) }
        driver1.dpadLeft.onPress { intakeLauncher.adjustPollenLauncherVelocity(-intakeLauncher.tuningVelocityStepTicks) }

        // Step size controls: GP2 Y/B or GP1 RB/LB
        driver2.y.onPress { intakeLauncher.increaseVelocityTuningStep() }
        driver2.b.onPress { intakeLauncher.decreaseVelocityTuningStep() }
        driver1.rightBumper.onPress { intakeLauncher.increaseVelocityTuningStep() }
        driver1.leftBumper.onPress { intakeLauncher.decreaseVelocityTuningStep() }

        telemetry.addData("Status", "Launcher Subsystem & Drivetrain Ready")
        telemetry.addData("Step Size", "GP2 Y/B or GP1 RB/LB (1, 5, 10, 25, 50, 100, 200)")
        telemetry.update()
    }

    // Helper for input deadband
    private fun getDeadbandStick(raw: Float, deadband: Float = 0.05f, exponent: Double = 1.0): Double {
        if (abs(raw) < deadband) return 0.0
        val sign = sign(raw.toDouble())
        val scaled = ((abs(raw) - deadband) / (1.0 - deadband))
        return sign * abs(scaled).pow(exponent)
    }

    override fun onLoop() {
        val fwdCmd = -getDeadbandStick(driver1.gamepad.left_stick_y)
        val strCmd = -getDeadbandStick(driver1.gamepad.left_stick_x)
        val rotCmd = -getDeadbandStick(driver1.gamepad.right_stick_x)

        if (abs(fwdCmd) > 0.05 || abs(strCmd) > 0.05 || abs(rotCmd) > 0.05) {
            pedroMecanum.drive(DrivePowers(fwdCmd, strCmd, rotCmd), true)
        } else {
            pedroMecanum.stop()
        }

        val spinUpLaunchers = driver2.gamepad.a || driver1.gamepad.a
        val nectarLauncherTrigger = kotlin.math.max(driver2.gamepad.right_trigger, driver1.gamepad.right_trigger)
        val pollenLauncherTrigger = driver2.gamepad.left_trigger
        val intakeForward = driver2.gamepad.right_bumper
        val intakeReverse = driver2.gamepad.left_bumper
        intakeLauncher.update(
            spinUpLaunchers,
            nectarLauncherTrigger,
            pollenLauncherTrigger,
            intakeForward,
            intakeReverse
        )

        val nectarVel = intakeLauncher.measuredNectarVelocity
        val pollenVel = intakeLauncher.measuredPollenVelocity

        val packet = TelemetryPacket()
        packet.put("Launcher Vel", nectarVel)
        packet.put("Launcher Target", IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY)
        packet.put("Nectar (Right) Vel", nectarVel)
        packet.put("Nectar (Right) Target", IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY)
        packet.put("Pollen (Left) Vel", pollenVel)
        packet.put("Pollen (Left) Target", IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY)
        packet.put("Velocity Step Size", intakeLauncher.tuningVelocityStepTicks)
        packet.put("Intake Power", intakeLauncher.intakePower)
        FtcDashboard.getInstance().sendTelemetryPacket(packet)

        // Telemetry
        telemetry.addData("--- BioBuzz Dual Launcher Tuning ---", "")
        telemetry.addData("Controls", "A: Spin Up Both | RT: Shoot Both (Per-Side Speed Latched) | GP2 RB/LB: Intake")
        telemetry.addData("Speed Tuning", "D-Pad U/D: Nectar (Right) | D-Pad R/L: Pollen (Left)")
        telemetry.addData("Step Size", "%.0f ticks/sec (GP2 Y/B or GP1 RB/LB to change)", intakeLauncher.tuningVelocityStepTicks)
        telemetry.addData("Nectar (Right)", "%.1f ticks/sec (Target: %.0f | Servo: %s)", nectarVel, IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY, if (intakeLauncher.isNectarFiringLatched) "OPEN" else "REST")
        telemetry.addData("Pollen (Left)", "%.1f ticks/sec (Target: %.0f | Servo: %s)", pollenVel, IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY, if (intakeLauncher.isPollenFiringLatched) "OPEN" else "REST")
        telemetry.addData("Intake Power", "%.2f", intakeLauncher.intakePower)
        
        telemetry.update()
    }

    // We can't override stop() in LinearOpMode, so we shouldn't use it here.
    // Cleanup is handled by the NextOpMode when runOpMode finishes, or we could override onStop() if NextOpMode had one.
    // Instead we can just do this when opmode is no longer active in runOpMode if it was manually overridden,
    // but NextOpMode handles registered subsystems stop for us.
    // But since pedroMecanum isn't a registered subsystem in this class, we should register it or handle it.
    // Since NextOpMode doesn't provide an onStop, and LinearOpMode.stop() is final, we must remove it.

}
