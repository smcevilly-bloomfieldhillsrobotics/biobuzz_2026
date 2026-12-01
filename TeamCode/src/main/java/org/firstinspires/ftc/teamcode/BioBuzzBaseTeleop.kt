package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.hardware.rev.RevBlinkinLedDriver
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
    private lateinit var rgbIndicator: RgbIndicatorSubsystem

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
            c.resetMode.set(PinpointLocalizer.ResetMode.NONE)
            if (PedroConstants.USE_CUSTOM_TICKS_PER_INCH) {
                c.ticksPerUnit.set(OptionalDouble.of(PedroConstants.CUSTOM_TICKS_PER_INCH))
                c.encoderResolutionUnit.set(DistanceUnit.INCH)
            }
        })
        follower = Follower(pinpointLocalizer, pedroMecanum, PedroAlgorithm())

        intakeLauncher = IntakeLauncherSubsystem(robot)
        odometry = OdometrySubsystem(robot)
        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)
        rgbIndicator = RgbIndicatorSubsystem(robot)
        telemetrySubsystem = TelemetrySubsystem(telemetry)
        controls = DriverControls(driver1, driver2)

        odometry.resetPosition(0.0, 0.0, 0.0)
        follower.setPose(Pose(0.0, 0.0, 0.0))

        // Bind driver controls:
        // - Back: Reset Odometry
        // - D-Pad Up: Scooper Up
        // - D-Pad Down: Scooper Down
        controls.bind(
            onResetOdometry = {
                odometry.resetPosition(0.0, 0.0, 0.0)
                follower.setPose(Pose(0.0, 0.0, 0.0))
            },
            onScooperUp = { intakeLauncher.setScooperUp() },
            onScooperDown = { intakeLauncher.setScooperDown() }
        )

        telemetry.addData("Alliance", allianceName)
        telemetry.addData("Recognized AprilTags", "$validTagIds (Upside-down tags strictly ignored)")
        telemetry.addData("Controls", "D-Pad Up/Down: Scoop")
        telemetry.addData("Status", "TeleOp Initialized")
        telemetry.update()

        rgbIndicator.updateStatus(aimingSubsystem.isInitialized, aprilTagValid = false, isAimed = false, isBlueAlliance = isBlueAlliance, isInitPhase = true)
    }

    override fun onInitLoop() {
        aimingSubsystem.update(null)

        val previewTag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        rgbIndicator.updateStatus(
            cameraInitialized = aimingSubsystem.isInitialized,
            aprilTagValid = (previewTag != null && previewTag.isValid),
            isAimed = false,
            isBlueAlliance = isBlueAlliance,
            isInitPhase = true
        )
    }

    override fun onLoop() {
        follower.update()
        odometry.update(null)
        aimingSubsystem.update(null)

        // Strictly search ONLY own alliance's tags and strictly ignore upside-down tags
        val aprilTag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        val estimatedHeading = aimingSubsystem.estimateRobotHeadingDeg(validTagIds, ignoreUpsideDown = true)
        // Direct AprilTag distance from camera
        val directAprilTagDistance = aprilTag?.distanceInches
        // Retained/effective AprilTag distance (with fallback if momentarily lost)
        val targetDistanceInches = aimingSubsystem.getEffectiveTargetDistance(validTagIds, ignoreUpsideDown = true)

        val isAimValid = aprilTag != null && aprilTag.isValid

        // Calculate live aiming status continuously (whether auto-aim is pressed or manual driving)
        val expectedOffset = controls.getAimOffsetDegrees(directAprilTagDistance ?: targetDistanceInches)
        val currentError = if (isAimValid) aprilTag.txDegrees - expectedOffset else null
        val isAimed = isAimValid && currentError != null && abs(currentError) <= 1.0

        // Always update RGB LED indicator in real-time
        rgbIndicator.updateStatus(
            cameraInitialized = aimingSubsystem.isInitialized,
            aprilTagValid = isAimValid,
            isAimed = isAimed,
            isBlueAlliance = isBlueAlliance,
            isInitPhase = false
        )

        // If automated sequence is executing, let follower control drive powers;
        // otherwise, allow manual driver stick controls with Option A Auto-Aim assist (Hold LB).
        if (!isCommandActive) {
            // Auto-aiming is based SOLELY on the AprilTag / Limelight tx optical offset
            // When scooper is down in teleop, drive speed is reduced to 50%
            val isScoopDown = (intakeLauncher.scooperPosition <= IntakeLauncherSubsystem.SCOOPER_DOWN_POSITION + 0.1)
            val driveSpeedScale = if (isScoopDown) 0.5 else 1.0

            val powers = controls.getDrivePowersWithAutoAim(
                aprilTag?.txDegrees,
                isAimValid,
                directAprilTagDistance ?: targetDistanceInches,
                speedScale = driveSpeedScale
            )
            pedroMecanum.drive(powers, true)

            // Driver 2: Dual Launcher & Intake controls
            intakeLauncher.update(
                controls.spinUpLaunchers,
                controls.nectarLauncherTrigger,
                controls.pollenLauncherTrigger,
                controls.intakeForward,
                controls.intakeReverse,
                targetDistanceInches,
                isAimed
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

        val expectedOffsetDeg = controls.getAimOffsetDegrees(directAprilTagDistance ?: targetDistanceInches)
        val currentTx = aprilTag?.txDegrees
        val aimErrorDeg = if (currentTx != null) currentTx - expectedOffsetDeg else null

        val aimLockStatus = when {
            controls.isAimedAtTarget -> "LOCKED ON TARGET (GREEN)"
            controls.isAutoAimRequested && aprilTag != null && aprilTag.isValid -> String.format(Locale.US, "TRACKING (Err: %+.1f°)", aimErrorDeg ?: 0.0)
            aprilTag != null && aprilTag.isValid -> String.format(Locale.US, "TAG IN SIGHT (tx: %.1f°, Target: %.1f°)", currentTx ?: 0.0, expectedOffsetDeg)
            else -> "SEARCHING FOR TAG..."
        }

        telemetry.addData("--- Auto-Aim & Targeting ---", "")
        telemetry.addData("Aim Status", aimLockStatus)
        telemetry.addData("Aim Error", if (aimErrorDeg != null) String.format(Locale.US, "%+.2f° (Tol: ±1.0°)", aimErrorDeg) else "N/A")
        telemetry.addData("Target Offset", "%.1f°", expectedOffsetDeg)
        telemetry.addData("AprilTag tx", if (currentTx != null) String.format(Locale.US, "%.2f°", currentTx) else "No Tag")
        telemetry.addData("Alliance", allianceName)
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
            robot.pollenLauncherServo?.position ?: 0.0,
            targetDistanceInches
        )
    }
}
