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

        driver2.dpadUp.onPress { intakeLauncher.adjustNectarLauncherVelocity(50.0) }
        driver2.dpadDown.onPress { intakeLauncher.adjustNectarLauncherVelocity(-50.0) }
        driver2.dpadRight.onPress { intakeLauncher.adjustPollenLauncherVelocity(50.0) }
        driver2.dpadLeft.onPress { intakeLauncher.adjustPollenLauncherVelocity(-50.0) }

        telemetry.addData("Status", "Launcher Subsystem & Drivetrain Ready (Dedicated Controllers)")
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

        val spinUpLaunchers = driver2.gamepad.a
        val nectarLauncherTrigger = driver2.gamepad.right_trigger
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

        val launcherVel = robot.launcherMotor?.velocity ?: 0.0

        val packet = TelemetryPacket()
        packet.put("Launcher Vel", launcherVel)
        packet.put("Launcher Target", IntakeLauncherSubsystem.TARGET_VELOCITY)
        packet.put("Intake Power", intakeLauncher.intakePower)
        FtcDashboard.getInstance().sendTelemetryPacket(packet)

        // Telemetry
        telemetry.addData("--- BioBuzz Launcher Tuning ---", "")
        telemetry.addData("Controls", "A: Spin Up, RT/LT: Launcher, RB: Intake, LB: Reverse/Unjam")
        telemetry.addData("Tuning", "D-Pad Up/Down: Launcher Speed")
        telemetry.addData("Launcher Vel", "%.1f ticks/sec (Target: %.0f)", launcherVel, IntakeLauncherSubsystem.TARGET_VELOCITY)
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
