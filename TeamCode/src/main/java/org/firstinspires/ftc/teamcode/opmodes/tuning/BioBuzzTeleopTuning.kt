package org.firstinspires.ftc.teamcode.opmodes.tuning

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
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
 * TeleOp Tuning OpMode:
 * Features full driving, intake, and launcher functionality WITH live on-field adjustment
 * of Nectar & Pollen launcher target velocities, plus automated Corner Sequence on 'X'.
 */
@TeleOp(name = "Teleop Tuning", group = "Tuning")
class BioBuzzTeleopTuning : NextOpMode() {

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: Mecanum
    private lateinit var follower: Follower
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var odometry: OdometrySubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem
    private lateinit var aimingSubsystem: LimelightAimingSubsystem

    private lateinit var controls: DriverControls
    private val paths = PedroPaths()
    private var autoStatusMessage = "Manual Tuning Control"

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
        telemetrySubsystem = TelemetrySubsystem(telemetry)
        controls = DriverControls(driver1, driver2)

        odometry.resetPosition(0.0, 0.0, 0.0)
        follower.setPose(Pose(0.0, 0.0, 0.0))

        // Bind driver controls to live tuning callbacks (dynamic step size: 1, 5, 10, 25, 50, 100, 200 ticks/sec):
        controls.bind(
            onResetOdometry = {
                odometry.resetPosition(0.0, 0.0, 0.0)
                follower.setPose(Pose(0.0, 0.0, 0.0))
                controls.resetAimTracker()
            },
            onNectarVelocityUp = { intakeLauncher.adjustNectarLauncherVelocity(intakeLauncher.tuningVelocityStepTicks) },
            onNectarVelocityDown = { intakeLauncher.adjustNectarLauncherVelocity(-intakeLauncher.tuningVelocityStepTicks) },
            onPollenVelocityUp = { intakeLauncher.adjustPollenLauncherVelocity(intakeLauncher.tuningVelocityStepTicks) },
            onPollenVelocityDown = { intakeLauncher.adjustPollenLauncherVelocity(-intakeLauncher.tuningVelocityStepTicks) },
        )

        // Step size controls: Gamepad 2 Y/B or Gamepad 1 RB/LB (1 -> 5 -> 10 -> 25 -> 50 -> 100 -> 200 ticks/sec)
        driver2.y.onPress { intakeLauncher.increaseVelocityTuningStep() }
        driver2.b.onPress { intakeLauncher.decreaseVelocityTuningStep() }
        driver1.rightBumper.onPress { intakeLauncher.increaseVelocityTuningStep() }
        driver1.leftBumper.onPress { intakeLauncher.decreaseVelocityTuningStep() }

        // Also mirror D-Pad speed tuning onto Gamepad 1 so 1-controller solo tuning works seamlessly
        driver1.dpadUp.onPress { intakeLauncher.adjustNectarLauncherVelocity(intakeLauncher.tuningVelocityStepTicks) }
        driver1.dpadDown.onPress { intakeLauncher.adjustNectarLauncherVelocity(-intakeLauncher.tuningVelocityStepTicks) }
        driver1.dpadRight.onPress { intakeLauncher.adjustPollenLauncherVelocity(intakeLauncher.tuningVelocityStepTicks) }
        driver1.dpadLeft.onPress { intakeLauncher.adjustPollenLauncherVelocity(-intakeLauncher.tuningVelocityStepTicks) }

        telemetry.addData("Status", "TeleOp Tuning Mode Initialized")
        telemetry.addData("Speed Tuning", "D-Pad U/D: Nectar (Right) | D-Pad L/R: Pollen (Left)")
        telemetry.addData("Step Size", "GP2 Y/B or GP1 RB/LB (1, 5, 10, 25, 50, 100, 200)")
        telemetry.update()
    }

    override fun onLoop() {
        if (isCommandActive) {
            follower.update()
            val fPose = follower.pose()
            odometry.syncFromPose(fPose.x(), fPose.y(), fPose.heading())
        } else {
            odometry.update(null)
        }
        aimingSubsystem.refresh()
        val usePinpointGyro = odometry.isInitialized && !isCommandActive
        val aprilTag = if (usePinpointGyro) {
            aimingSubsystem.getBestAprilTag(ignoreUpsideDown = true)
        } else {
            aimingSubsystem.getStableAprilTag(ignoreUpsideDown = true)
        }
        val filteredDist = if (usePinpointGyro) {
            aimingSubsystem.getFilteredHorizontalDistanceInches(
                liveTag = aprilTag,
                odomHeadingDeg = odometry.heading,
                odomVelXInPerSec = odometry.velXInchesPerSec,
                odomVelYInPerSec = odometry.velYInchesPerSec
            )
        } else null
        val targetDist = filteredDist ?: aprilTag?.horizontalDistanceInches?.takeIf { it > 0.0 }

        if (!isCommandActive) {
            val powers = controls.getDrivePowersWithAutoAim(
                targetTxDegrees = aprilTag?.txDegrees,
                isTagValid = aprilTag?.isValid == true,
                targetDistanceInches = targetDist,
                odomHeadingDeg = if (usePinpointGyro) odometry.heading else null,
                odomHeadingVelDegPerSec = if (usePinpointGyro) odometry.headingVelocityDegPerSec else null,
                visionTimestampMs = aprilTag?.frameTimestampMs,
                visionLatencySec = aprilTag?.totalLatencySec ?: 0.0,
                odomVelXInPerSec = if (usePinpointGyro) odometry.velXInchesPerSec else 0.0,
                odomVelYInPerSec = if (usePinpointGyro) odometry.velYInchesPerSec else 0.0,
                odomXIn = if (usePinpointGyro) odometry.posX else null,
                odomYIn = if (usePinpointGyro) odometry.posY else null,
                visionTagCount = aprilTag?.tagCount ?: 1
            )
            pedroMecanum.drive(powers, true)

            // Dual Launcher & Intake controls (shootTrigger works from GP2 RT or GP1 RT for solo tuning)
            val shootTrigger = kotlin.math.max(controls.nectarLauncherTrigger, driver1.gamepad.right_trigger)
            intakeLauncher.update(
                controls.spinUpLaunchers,
                shootTrigger,
                controls.pollenLauncherTrigger,
                controls.intakeForward,
                controls.intakeReverse,
                targetDist,
                controls.isAimedAtTarget,
                aprilTag?.avgTagHeightInches
            )
        } else {
            val p = controls.drivePowers
            if (abs(p.forward()) > 0.3 || abs(p.strafe()) > 0.3 || abs(p.turn()) > 0.3) {
                cancelActiveCommand()
                intakeLauncher.invalidateCommandCache()
                autoStatusMessage = "Manual override by driver sticks! Manual Control"
                robot.intake?.power = 0.0
                robot.intake2?.power = 0.0
                robot.nectarLauncher?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
            }
        }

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
            "READY (Hold LT on GP1/GP2)"
        }

        telemetry.addData(
            "Velocity Step Size",
            "%.0f ticks/sec (GP2 Y/B or GP1 RB/LB to change | Base N:%.0f P:%.0f)",
            intakeLauncher.tuningVelocityStepTicks,
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
        )
        telemetry.addData("Auto-Aim Assist", aimStatus)
        telemetry.addData("Auto Routine Status", autoStatusMessage)
        telemetrySubsystem.publishBioBuzzTeleopData(
            fieldCentric,
            intakeLauncher,
            odometry,
            aprilTag,
            flPower, frPower, blPower, brPower,
            intakeLauncher.measuredNectarVelocity,
            intakeLauncher.measuredPollenVelocity,
            robot.nectarLauncherServo?.position ?: 0.0,
            robot.pollenLauncherServo?.position ?: 0.0,
            targetDist
        )
    }
}
