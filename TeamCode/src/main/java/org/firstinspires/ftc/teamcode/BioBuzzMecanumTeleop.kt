package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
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

/**
 * BioBuzz Mecanum TeleOp powered directly by Pedro Pathing's Mecanum Drivetrain & Pinpoint Odometry.
 * Features full manual driving, and press 'X' for automated shoot -> (0, 0) intake -> shoot sequence.
 */
@TeleOp(name = "BioBuzz Mecanum Teleop (Pedro)", group = "StarterBot")
class BioBuzzMecanumTeleop : NextOpMode() {

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: Mecanum
    private lateinit var follower: Follower
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var odometry: OdometrySubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem
    private lateinit var aimingSubsystem: LimelightAimingSubsystem

    private lateinit var controls: DriverControls
    private val paths = PedroPaths()
    private var autoStatusMessage = "Manual Control"

    // Drive mode locked permanently to Robot-Centric
    private val fieldCentric = false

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
        controls = DriverControls(driver1, driver2)

        odometry.resetPosition(0.0, 0.0, 0.0)

        // Bind driver controls:
        // - Back: Reset Odometry
        // - 'X': Trigger automated Shoot -> (0, 0) Corner Intake -> Shoot sequence
        // - 'B': Cancel automated sequence & return to manual control
        controls.bind(
            onResetOdometry = { odometry.resetPosition(0.0, 0.0, 0.0) },
            onTriggerCornerSequence = {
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
            },
            onCancelAutoSequence = {
                if (isCommandActive) {
                    cancelActiveCommand()
                    autoStatusMessage = "Auto sequence canceled! Manual Control"
                    robot.intake?.power = 0.0
                    robot.nectarLauncher?.velocity = 0.0
                    robot.pollenLauncher?.velocity = 0.0
                }
            }
        )

        telemetry.addData("Status", "Pedro Mecanum TeleOp Initialized")
        telemetry.addData("Auto Trigger", "Gamepad 1 'X' = Corner Sequence | 'B' = Cancel")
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

        // If automated sequence is executing, let follower control drive powers;
        // otherwise, allow manual driver stick controls with Option A Auto-Aim assist (Hold LB).
        if (!isCommandActive) {
            val powers = controls.getDrivePowersWithAutoAim(aprilTag?.txDegrees, aprilTag?.isValid == true)
            pedroMecanum.drive(powers, true)

            // Driver 2: Dual Launcher & Intake controls
            intakeLauncher.update(
                controls.spinUpLaunchers,
                controls.nectarLauncherTrigger,
                controls.pollenLauncherTrigger,
                controls.intakeForward,
                controls.intakeReverse
            )
        } else {
            // Cancel auto routine if driver pushes sticks significantly
            val p = controls.drivePowers
            if (abs(p.forward()) > 0.3 || abs(p.strafe()) > 0.3 || abs(p.turn()) > 0.3) {
                cancelActiveCommand()
                autoStatusMessage = "Manual override by driver sticks! Manual Control"
                robot.intake?.power = 0.0
                robot.nectarLauncher?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
            }
        }

        // Update Odometry and stream telemetry to FTC Dashboard
        val wheelPowers = pedroMecanum.wheelPowers
        val flPower = if (wheelPowers.isNotEmpty()) wheelPowers[0] else 0.0
        val frPower = if (wheelPowers.size > 1) wheelPowers[1] else 0.0
        val blPower = if (wheelPowers.size > 2) wheelPowers[2] else 0.0
        val brPower = if (wheelPowers.size > 3) wheelPowers[3] else 0.0

        val aimStatus = if (controls.isAutoAimRequested && aprilTag != null && aprilTag.isValid) {
            String.format(Locale.US, "ACTIVE LOCKED (tx: %.1f°)", aprilTag.txDegrees)
        } else if (controls.isAutoAimRequested) {
            "ACTIVE (Searching for Tag...)"
        } else {
            "READY (Hold LT / LB)"
        }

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
