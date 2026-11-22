package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.NextOpMode
import java.util.Locale
import java.util.OptionalDouble
import kotlin.math.abs

/**
 * Base TeleOp OpMode powered by Pedro Pathing Mecanum Drivetrain & Pinpoint Odometry.
 * Subclasses specify alliance color so the robot strictly tracks only its own alliance's
 * upright AprilTags and ignores upside-down or opposite-color tags.
 */
abstract class BioBuzzBaseTeleop : NextOpMode() {

    abstract val validTagIds: IntRange
    abstract val isBlueAlliance: Boolean
    abstract val allianceName: String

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
                        validTagIds = validTagIds,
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

        telemetry.addData("Alliance", allianceName)
        telemetry.addData("Recognized AprilTags", "$validTagIds (Upside-down tags strictly ignored)")
        telemetry.addData("Status", "TeleOp Initialized")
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

        // Strictly search ONLY own alliance's tags and strictly ignore upside-down tags
        val aprilTag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        val estimatedHeading = aimingSubsystem.estimateRobotHeadingDeg(validTagIds, ignoreUpsideDown = true)
        val targetDistanceInches = aimingSubsystem.getEffectiveTargetDistance(validTagIds, ignoreUpsideDown = true)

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
                controls.intakeReverse,
                targetDistanceInches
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
            "ACTIVE (Searching for Upright $allianceName Tags $validTagIds...)"
        } else {
            "READY (Hold A)"
        }

        telemetry.addData("Alliance", allianceName)
        telemetry.addData("Auto-Aim Assist (Option A)", aimStatus)
        if (estimatedHeading != null) {
            telemetry.addData("LL Upright Tag Heading", "%.1f°", estimatedHeading)
        }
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
