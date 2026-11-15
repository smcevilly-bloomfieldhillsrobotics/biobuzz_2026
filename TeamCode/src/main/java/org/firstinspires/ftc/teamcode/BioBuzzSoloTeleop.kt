package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.follower.Follower
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.NextOpMode
import java.util.Locale
import java.util.OptionalDouble
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.sign

/**
 * Dedicated 1-Player (Solo Driver) TeleOp:
 * All robot capabilities mapped to a SINGLE gamepad with ZERO button collisions.
 *
 * Controls (Gamepad 1 Only):
 * - Left Stick: Holonomic Translation (Forward, Backward, Strafe)
 * - Right Stick: Rotation (Manual Turn)
 * - Left Bumper (LB): Auto-Aim Assist (Holds heading centered on AprilTag while driving)
 * - Right Bumper (RB): Intake Forward (Collect)
 * - 'Y' Button: Intake Reverse (Unjam)
 * - 'A' Button: Spin Up Launchers (Toggle ON/OFF)
 * - Right Trigger (RT): Fire Nectar Launcher (Right Servo, speed-gated)
 * - Left Trigger (LT): Fire Pollen Launcher (Left Servo, speed-gated)
 * - 'X' Button: Automated Corner Routine (Shoot -> (0,0) Intake -> Shoot)
 * - 'B' Button: Cancel / Abort Automated Routine
 * - 'Back' Button: Reset Odometry to (0, 0, 0)
 * - D-Pad Up / Down: Adjust Nectar Launcher Target Speed (+/- 50 ticks/sec)
 * - D-Pad Right / Left: Adjust Pollen Launcher Target Speed (+/- 50 ticks/sec)
 */
@TeleOp(name = "BioBuzz Solo Teleop (1 Player)", group = "TeleOp")
class BioBuzzSoloTeleop : NextOpMode() {

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: Mecanum
    private lateinit var follower: Follower
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var odometry: OdometrySubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem
    private lateinit var aimingSubsystem: LimelightAimingSubsystem

    private val paths = PedroPaths()
    private var autoStatusMessage = "Manual Control"
    private var launcherSpinUpActive = false

    private var lastErrorTx = 0.0
    private var lastTimeSec = 0.0

    private val fieldCentric = false

    private fun getDeadbandStick(raw: Float, deadband: Float = 0.05f): Double {
        if (abs(raw) < deadband) return 0.0
        val s = sign(raw.toDouble())
        return s * ((abs(raw) - deadband) / (1.0 - deadband))
    }

    override fun onInit() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
        robot.initIntakeAndLauncher(hardwareMap)
        robot.initLimelight(hardwareMap)
        robot.initPinpoint(hardwareMap)

        pedroMecanum = robot.createPedroMecanum(hardwareMap)

        val pinpointLocalizer = PinpointLocalizer(hardwareMap, PinpointConfig { c ->
            c.name.set(PedroConstants.PINPOINT_DEVICE_NAME)
            c.xPodDirection.set(PedroConstants.X_POD_DIRECTION)
            c.yPodDirection.set(PedroConstants.Y_POD_DIRECTION)
            c.xPodOffset.set(PedroConstants.X_POD_OFFSET_MM)
            c.yPodOffset.set(PedroConstants.Y_POD_OFFSET_MM)
            c.offsetUnits.set(DistanceUnit.MM)
            if (PedroConstants.USE_CUSTOM_TICKS_PER_INCH) {
                c.ticksPerUnit.set(OptionalDouble.of(PedroConstants.CUSTOM_TICKS_PER_INCH))
                c.encoderResolutionUnit.set(DistanceUnit.INCH)
            }
        })
        follower = Follower(pinpointLocalizer, pedroMecanum, PedroAlgorithm())

        intakeLauncher = IntakeLauncherSubsystem(robot)
        odometry = OdometrySubsystem(robot)
        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)
        telemetrySubsystem = TelemetrySubsystem(telemetry)

        odometry.resetPosition(0.0, 0.0, 0.0)

        // Gamepad 1 Event Bindings
        driver1.back.onPress {
            odometry.resetPosition(0.0, 0.0, 0.0)
        }

        // 'A' toggles flywheel spin-up on and off
        driver1.a.onPress {
            launcherSpinUpActive = !launcherSpinUpActive
        }

        // 'X' triggers the automated corner sequence
        driver1.x.onPress {
            if (!isCommandActive) {
                val cmd = TeleopCornerIntakeShootCommand.create(
                    follower = follower,
                    robot = robot,
                    aimingSubsystem = aimingSubsystem,
                    paths = paths,
                    onStatusUpdate = { autoStatusMessage = it }
                )
                scheduleCommand(cmd)
            }
        }

        // 'B' cancels the automated sequence
        driver1.b.onPress {
            if (isCommandActive) {
                cancelActiveCommand()
                autoStatusMessage = "Auto sequence canceled! Manual Control"
                robot.intake?.power = 0.0
                robot.nectarLauncher?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
                launcherSpinUpActive = false
            }
        }

        // D-Pad tunes flywheel target velocities on the fly
        driver1.dpadUp.onPress { intakeLauncher.adjustNectarLauncherVelocity(50.0) }
        driver1.dpadDown.onPress { intakeLauncher.adjustNectarLauncherVelocity(-50.0) }
        driver1.dpadRight.onPress { intakeLauncher.adjustPollenLauncherVelocity(50.0) }
        driver1.dpadLeft.onPress { intakeLauncher.adjustPollenLauncherVelocity(-50.0) }

        telemetry.addData("Status", "BioBuzz Solo TeleOp (1 Player) Initialized")
        telemetry.addData("Controls", "A: Toggle Flywheels | RB: Intake | Y: Reverse Intake")
        telemetry.addData("Triggers", "RT: Fire Nectar | LT: Fire Pollen")
        telemetry.addData("Aim & Auto", "LB: Auto-Aim Assist | X: Corner Sequence | B: Cancel")
        telemetry.update()
    }

    override fun onLoop() {
        if (isCommandActive) {
            follower.update()
        } else {
            odometry.update(null)
        }
        aimingSubsystem.update(null)
        val aprilTag = aimingSubsystem.getBestAprilTag()

        // When automated routine is running, follower drives
        if (isCommandActive) {
            val fwd = -getDeadbandStick(driver1.gamepad.left_stick_y)
            val str = -getDeadbandStick(driver1.gamepad.left_stick_x)
            val rot = -getDeadbandStick(driver1.gamepad.right_stick_x)

            // Manual stick override cancels automation
            if (abs(fwd) > 0.3 || abs(str) > 0.3 || abs(rot) > 0.3) {
                cancelActiveCommand()
                autoStatusMessage = "Manual override by driver sticks! Manual Control"
                robot.intake?.power = 0.0
                robot.nectarLauncher?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
                launcherSpinUpActive = false
            }
        } else {
            // Manual Driving with Option A Auto-Aim (Hold LB)
            val forward = -driver1.gamepad.left_stick_y.toDouble()
            val strafe = -driver1.gamepad.left_stick_x.toDouble()
            val manualRotate = driver1.gamepad.right_stick_x.toDouble()

            val fwd = if (abs(forward) > 0.05) forward else 0.0
            val str = if (abs(strafe) > 0.05) strafe else 0.0
            val manualRot = if (abs(manualRotate) > 0.05) manualRotate else 0.0

            val autoAimRequested = driver1.gamepad.left_bumper
            val rot = if (autoAimRequested && aprilTag != null && aprilTag.isValid && abs(manualRot) < 0.05) {
                val kP = 0.030
                val kD = 0.000
                val minPower = 0.08
                val error = aprilTag.txDegrees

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

            pedroMecanum.drive(DrivePowers(fwd, str, rot), true)

            // Mechanism controls for Solo Driver:
            // - Flywheels: active via toggle 'A'
            // - Intake: RB = Forward (1.0), 'Y' = Reverse (-1.0)
            // - Feeder Servos: RT = Nectar fire, LT = Pollen fire
            val intakeFwd = driver1.gamepad.right_bumper
            val intakeRev = driver1.gamepad.y

            intakeLauncher.update(
                spinUpLaunchers = launcherSpinUpActive,
                nectarTrigger = driver1.gamepad.right_trigger,
                pollenTrigger = driver1.gamepad.left_trigger,
                rightBumper = intakeFwd,
                leftBumper = intakeRev
            )
        }

        // Hardware power reads
        val wheelPowers = pedroMecanum.wheelPowers
        val flPower = if (wheelPowers.isNotEmpty()) wheelPowers[0] else 0.0
        val frPower = if (wheelPowers.size > 1) wheelPowers[1] else 0.0
        val blPower = if (wheelPowers.size > 2) wheelPowers[2] else 0.0
        val brPower = if (wheelPowers.size > 3) wheelPowers[3] else 0.0

        val aimStatus = if (driver1.gamepad.left_bumper && aprilTag != null && aprilTag.isValid) {
            String.format(Locale.US, "ACTIVE LOCKED (tx: %.1f°)", aprilTag.txDegrees)
        } else if (driver1.gamepad.left_bumper) {
            "ACTIVE (Searching for Tag...)"
        } else {
            "READY (Hold LB)"
        }

        telemetry.addData("Flywheels State", if (launcherSpinUpActive) "SPINNING UP / ON (Press A to turn off)" else "OFF (Press A to spin up)")
        telemetry.addData("Auto-Aim Assist (Option A)", aimStatus)
        telemetry.addData("Auto Routine Status", autoStatusMessage)
        telemetrySubsystem.publishBioBuzzTeleopData(
            fieldCentric,
            intakeLauncher,
            odometry,
            aprilTag,
            flPower, frPower, blPower, brPower,
            robot.nectarLauncher?.velocity ?: 0.0,
            robot.pollenLauncher?.velocity ?: 0.0,
            robot.nectarLauncherServo?.position ?: 0.0,
            robot.pollenLauncherServo?.position ?: 0.0
        )
    }
}
