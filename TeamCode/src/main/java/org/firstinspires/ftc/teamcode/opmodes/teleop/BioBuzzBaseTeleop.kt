package org.firstinspires.ftc.teamcode.opmodes.teleop

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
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
import com.qualcomm.hardware.rev.RevBlinkinLedDriver
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.NextCommand
import org.firstinspires.ftc.teamcode.nextftc.NextOpMode
import java.util.Locale
import java.util.OptionalDouble
import kotlin.math.abs
import kotlin.math.hypot

/**
 * Base TeleOp OpMode powered by Pedro Pathing Mecanum Drivetrain & Pinpoint Odometry.
 * Subclasses specify alliance color so the robot strictly tracks only its own alliance's
 * upright AprilTags and ignores upside-down or opposite-color tags.
 */
abstract class BioBuzzBaseTeleop : NextOpMode() {

    companion object {
        @JvmField var SHOW_DIAGNOSTIC_TAG_HEADING = false
        /** Disabled by default so Pinpoint dead-wheel + IMU odometry is never shifted by 3D AprilTag / Hive-tilt variance. */
        @JvmField var ENABLE_TELEOP_VISION_POSE_FUSION = false
    }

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
    private lateinit var fieldLocalizer: TeleopFieldLocalizer
    private val paths = PedroPaths()
    private var autoStatusMessage = "Manual Control"
    private var flightLogger: RobotFlightLogger? = null

    private var cachedBatteryVoltage: Double? = null
    private var lastVoltageSampleMs: Long = 0L
    private var lastTelemetryPublishMs: Long = 0L

    private val fieldCentric = false

    private fun readBatteryVoltageCached(nowMs: Long): Double? {
        if (cachedBatteryVoltage != null && (nowMs - lastVoltageSampleMs) in 0L..500L) {
            return cachedBatteryVoltage
        }
        lastVoltageSampleMs = nowMs
        try {
            var best = Double.POSITIVE_INFINITY
            for (sensor in hardwareMap.voltageSensor) {
                val v = sensor.voltage
                if (v > 0.0 && v < best) best = v
            }
            if (best.isFinite() && best > 0.0) {
                cachedBatteryVoltage = best
            }
        } catch (_: Throwable) {
        }
        return cachedBatteryVoltage
    }

    override fun onInit() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
        robot.initIntakeAndLauncher(hardwareMap, energizeServos = false)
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
        val allianceColor = if (isBlueAlliance) AllianceColor.BLUE else AllianceColor.RED
        fieldLocalizer = TeleopFieldLocalizer(allianceColor)
        cachedBatteryVoltage = null
        lastVoltageSampleMs = 0L
        lastTelemetryPublishMs = 0L

        val handoffPose = FieldPoseHandoff.peekForAlliance(allianceColor)
        if (handoffPose != null) {
            odometry.resetPosition(handoffPose.xInches, handoffPose.yInches, handoffPose.headingDeg)
            follower.setPose(Pose(handoffPose.xInches, handoffPose.yInches, Math.toRadians(handoffPose.headingDeg)))
            fieldLocalizer.markLocalizedFromHandoff(handoffPose)
        } else {
            odometry.resetPosition(0.0, 0.0, 0.0)
            follower.setPose(Pose(0.0, 0.0, 0.0))
        }

        // Bind driver controls:
        // - Back: Reset Odometry
        // - D-Pad Up: Scooper Up
        // - D-Pad Down: Scooper Down
        controls.bind(
            onResetOdometry = {
                odometry.resetPosition(0.0, 0.0, 0.0)
                follower.setPose(Pose(0.0, 0.0, 0.0))
                fieldLocalizer.resetLocalization()
                FieldPoseHandoff.clear()
                controls.resetAimTracker()
            },
            onScooperUp = { intakeLauncher.setScooperUp() },
            onScooperDown = { intakeLauncher.setScooperDown() }
        )

        telemetry.addData("Alliance", allianceName)
        telemetry.addData(
            "Field Pose",
            if (handoffPose != null) String.format(Locale.US, "AUTO HANDOFF (%.1f, %.1f, %.0f°)", handoffPose.xInches, handoffPose.yInches, handoffPose.headingDeg)
            else "LOCAL (Will auto-lock on 2+ AprilTags)"
        )
        telemetry.addData("Recognized AprilTags", "$validTagIds (Upside-down tags strictly ignored)")
        telemetry.addData("Controls", "Hold LT (GP1/GP2): Auto-Aim | GP2 D-Pad Up/Down: Scoop")
        telemetry.addData("Status", "TeleOp Initialized")
        telemetry.update()

        rgbIndicator.updateStatus(aimingSubsystem.isInitialized, aprilTagValid = false, isAimed = false, isBlueAlliance = isBlueAlliance, isInitPhase = true)
    }

    override fun onInitLoop() {
        aimingSubsystem.refresh()

        val previewTag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        rgbIndicator.updateStatus(
            cameraInitialized = aimingSubsystem.isInitialized,
            aprilTagValid = (previewTag != null && previewTag.isValid),
            isAimed = false,
            isBlueAlliance = isBlueAlliance,
            isInitPhase = true
        )
    }

    override fun onStartCommand(): NextCommand? {
        robot.energizeLauncherAndScooperServos()
        intakeLauncher.invalidateCommandCache()
        flightLogger?.close()
        flightLogger = RobotFlightLogger("TeleOp_$allianceName").also {
            it.log(RobotFlightLogger.LogRow(phaseOrStep = "TELEOP_START", event = "OPMODE_START"))
        }
        return null
    }

    override fun onStop() {
        flightLogger?.log(RobotFlightLogger.LogRow(phaseOrStep = "TELEOP_STOP", event = "OPMODE_STOP"))
        flightLogger?.close()
        flightLogger = null
    }

    override fun onLoop() {
        val nowMs = System.currentTimeMillis()
        // 1. Sample sensors ONCE per loop; NEVER call follower.update() during manual driving
        //    so Follower does not command 0.0 BRAKE to the 4 drive motors every loop!
        if (isCommandActive) {
            follower.update()
            val fPose = follower.pose()
            odometry.syncFromPose(fPose.x(), fPose.y(), fPose.heading())
        } else {
            odometry.update(null)
        }
        aimingSubsystem.refresh()

        // 2. Single cached AprilTag lookup + TeleOp field localization (Auto handoff / MT1 cold-start / soft XY fusion)
        val usePinpointGyro = odometry.isInitialized && !isCommandActive
        val aprilTag = if (usePinpointGyro) {
            aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        } else {
            aimingSubsystem.getStableAprilTag(validTagIds, ignoreUpsideDown = true)
        }

        if (usePinpointGyro && ENABLE_TELEOP_VISION_POSE_FUSION) {
            val locUpdate = fieldLocalizer.update(
                nowMs = nowMs,
                odomXIn = odometry.posX,
                odomYIn = odometry.posY,
                odomHeadingDeg = odometry.heading,
                angularVelDegPerSec = odometry.headingVelocityDegPerSec,
                visionEstimate = aimingSubsystem.getCachedVisionEstimate(),
                odomVelXInPerSec = odometry.velXInchesPerSec,
                odomVelYInPerSec = odometry.velYInchesPerSec,
                imuAssistedSupplier = { capH -> aimingSubsystem.solveImuAssistedFieldPositionXY(capH) }
            )
            when (locUpdate.action) {
                TeleopFieldLocalizer.PoseAction.SNAP_FULL_POSE -> {
                    odometry.resetPosition(locUpdate.newXInches, locUpdate.newYInches, locUpdate.newHeadingDeg)
                    follower.setPose(Pose(locUpdate.newXInches, locUpdate.newYInches, Math.toRadians(locUpdate.newHeadingDeg)))
                    controls.resetAimTracker()
                }
                TeleopFieldLocalizer.PoseAction.BLEND_XY_ONLY -> {
                    odometry.setPositionXY(locUpdate.newXInches, locUpdate.newYInches)
                }
                TeleopFieldLocalizer.PoseAction.NONE -> Unit
            }
        } else if (usePinpointGyro && fieldLocalizer.isFieldLocalized) {
            fieldLocalizer.updateActiveSide(odometry.posY)
        }

        val fieldTargetXY = if (usePinpointGyro) fieldLocalizer.getActiveFieldTargetXY() else null
        val odometryFieldDist = fieldTargetXY?.let { (tx, ty) ->
            hypot(tx - odometry.posX, ty - odometry.posY).coerceIn(18.0, 130.0)
        }

        val filteredHorizDist = if (usePinpointGyro) {
            aimingSubsystem.getFilteredHorizontalDistanceInches(
                liveTag = aprilTag,
                odomHeadingDeg = odometry.heading,
                odomVelXInPerSec = odometry.velXInchesPerSec,
                odomVelYInPerSec = odometry.velYInchesPerSec,
                nowMs = nowMs
            )
        } else null
        val directHorizDist = aprilTag?.horizontalDistanceInches?.takeIf { it > 0.0 }
        val targetDistanceInches = filteredHorizDist
            ?: directHorizDist
            ?: odometryFieldDist
            ?: aimingSubsystem.latestHorizontalDistanceInches
        val targetTagHeightInches = aprilTag?.avgTagHeightInches ?: aimingSubsystem.latestTagHeightInches
        val isLiveTagValid = aprilTag != null && aprilTag.isValid
        val batteryVoltage = readBatteryVoltageCached(nowMs)

        val expectedOffset = controls.getAimOffsetDegrees(targetDistanceInches)
        var isAimed = false

        // 3. Drive motors & mechanisms IMMEDIATELY (zero intermediate hardware stalls)
        if (!isCommandActive) {
            val isScoopDown = (intakeLauncher.scooperPosition <= IntakeLauncherSubsystem.SCOOPER_DOWN_POSITION + 0.1)
            val driveSpeedScale = if (isScoopDown) 0.5 else 1.0

            val powers = controls.getDrivePowersWithAutoAim(
                targetTxDegrees = aprilTag?.txDegrees,
                isTagValid = isLiveTagValid,
                targetDistanceInches = targetDistanceInches,
                speedScale = driveSpeedScale,
                odomHeadingDeg = if (usePinpointGyro) odometry.heading else null,
                odomHeadingVelDegPerSec = if (usePinpointGyro) odometry.headingVelocityDegPerSec else null,
                visionTimestampMs = aprilTag?.frameTimestampMs,
                visionLatencySec = aprilTag?.totalLatencySec ?: 0.0,
                odomVelXInPerSec = if (usePinpointGyro) odometry.velXInchesPerSec else 0.0,
                odomVelYInPerSec = if (usePinpointGyro) odometry.velYInchesPerSec else 0.0,
                odomXIn = if (usePinpointGyro) odometry.posX else null,
                odomYIn = if (usePinpointGyro) odometry.posY else null,
                visionTagCount = aprilTag?.tagCount ?: 1,
                fieldTargetXIn = fieldTargetXY?.first,
                fieldTargetYIn = fieldTargetXY?.second,
                batteryVoltage = batteryVoltage
            )
            pedroMecanum.drive(powers, true)

            // Unified aim-lock state across PID, launcher interlock, and RGB indicator (strictly vision-confirmed)
            isAimed = controls.isAimedAtTarget

            // Driver 2: Dual Launcher & Intake controls (horizontal floor distance + Hive tip-height boost)
            val effectiveLaunchDist = controls.latestEstimatedDistanceInches ?: targetDistanceInches
            intakeLauncher.update(
                controls.spinUpLaunchers,
                controls.nectarLauncherTrigger,
                controls.pollenLauncherTrigger,
                controls.intakeForward,
                controls.intakeReverse,
                effectiveLaunchDist,
                isAimed,
                targetTagHeightInches
            )
        } else {
            val currentError = if (isLiveTagValid) aprilTag.txDegrees - expectedOffset else null
            isAimed = isLiveTagValid && currentError != null && abs(currentError) <= 1.0
            // Cancel auto routine if driver pushes sticks significantly
            val p = controls.drivePowers
            if (abs(p.forward()) > 0.3 || abs(p.strafe()) > 0.3 || abs(p.turn()) > 0.3) {
                cancelActiveCommand()
                follower.setPose(Pose(odometry.posX, odometry.posY, Math.toRadians(odometry.heading)))
                intakeLauncher.invalidateCommandCache()
                autoStatusMessage = "Manual override by driver sticks! Manual Control"
                robot.intake?.power = 0.0
                robot.intake2?.power = 0.0
                robot.nectarLauncher?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
            }
        }

        val isVisionTrackValid = isLiveTagValid || controls.isAimVisionConfirmed

        // 4. Deduplicated RGB indicator update (only writes to PWM/I2C on state transitions; never green on blind pre-turn)
        rgbIndicator.updateStatus(
            cameraInitialized = aimingSubsystem.isInitialized,
            aprilTagValid = isVisionTrackValid,
            isAimed = isAimed,
            isBlueAlliance = isBlueAlliance,
            isInitPhase = false
        )

        val currentTx = aprilTag?.txDegrees
        val aimErrorDeg = controls.lastAimErrorDegrees ?: if (currentTx != null) currentTx - expectedOffset else null
        val servosOpenNow = intakeLauncher.isNectarFiringLatched || intakeLauncher.isPollenFiringLatched ||
            abs((robot.nectarLauncherServo?.position ?: IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION) - IntakeLauncherSubsystem.RIGHT_SERVO_LAUNCH_POSITION) < 0.08 ||
            abs((robot.pollenLauncherServo?.position ?: IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION) - IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION) < 0.08
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = if (isCommandActive) "AUTO_ROUTINE" else "MANUAL_DRIVE",
                odomXIn = odometry.posX,
                odomYIn = odometry.posY,
                odomHeadingDeg = odometry.heading,
                odomVxInPerSec = odometry.velXInchesPerSec,
                odomVyInPerSec = odometry.velYInchesPerSec,
                odomOmegaDegPerSec = odometry.headingVelocityDegPerSec,
                tag = aprilTag,
                effectiveHorizDistIn = controls.latestEstimatedDistanceInches ?: targetDistanceInches,
                aimOffsetDeg = expectedOffset,
                aimErrDeg = aimErrorDeg,
                isAimed = isAimed,
                targetVelTicksPerSec = intakeLauncher.currentTargetVelocity,
                nectarVelTicksPerSec = intakeLauncher.measuredNectarVelocity,
                pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity,
                intakePower = intakeLauncher.intakePower,
                servosOpen = servosOpenNow
            )
        )

        // 5. Throttled telemetry to Driver Hub & FTC Dashboard (~25Hz) so control loop stays at 100–200+Hz
        val telemetryIntervalMs = TelemetrySubsystem.TELEMETRY_INTERVAL_MS.coerceAtLeast(0L)
        if (lastTelemetryPublishMs == 0L || (nowMs - lastTelemetryPublishMs) >= telemetryIntervalMs) {
            lastTelemetryPublishMs = nowMs

            val wheelPowers = pedroMecanum.wheelPowers
            val flPower = if (wheelPowers.isNotEmpty()) wheelPowers[0] else 0.0
            val frPower = if (wheelPowers.size > 1) wheelPowers[1] else 0.0
            val blPower = if (wheelPowers.size > 2) wheelPowers[2] else 0.0
            val brPower = if (wheelPowers.size > 3) wheelPowers[3] else 0.0

            val estimatedHeading = if (SHOW_DIAGNOSTIC_TAG_HEADING) {
                aimingSubsystem.estimateRobotHeadingDeg(validTagIds, ignoreUpsideDown = true)
            } else null

            val aimLockStatus = when {
                controls.isAimedAtTarget -> "LOCKED ON TARGET (GREEN)"
                controls.isAutoAimRequested && isVisionTrackValid ->
                    String.format(Locale.US, "TRACKING VISION (Err: %+.1f°)", aimErrorDeg ?: 0.0)
                controls.isAutoAimRequested && aimErrorDeg != null ->
                    String.format(Locale.US, "PRE-TURN [%s] (Err: %+.1f°)", controls.latestAimSource.name, aimErrorDeg)
                isVisionTrackValid ->
                    String.format(Locale.US, "TAG IN SIGHT (%d tags | tx: %.1f°)", aprilTag?.tagCount ?: 0, currentTx ?: 0.0)
                fieldLocalizer.isFieldLocalized ->
                    "READY (FIELD POSE LOCKED - ${fieldLocalizer.activeSide.name})"
                else -> "SEARCHING FOR TAG..."
            }

            telemetry.addData("--- Auto-Aim & Targeting ---", "")
            telemetry.addData("Aim Status", aimLockStatus)
            telemetry.addData(
                "Aim Error",
                if (aimErrorDeg != null) String.format(
                    Locale.US,
                    "%+.2f° (%s | RateFF: %s)",
                    aimErrorDeg,
                    controls.latestAimSource.name,
                    if (DriverControls.USE_RATE_FF_CONTROLLER) "ON" else "OFF"
                ) else "N/A"
            )
            telemetry.addData(
                "Field Pose",
                if (fieldLocalizer.isFieldLocalized) String.format(Locale.US, "LOCKED (%s | Fusions: %d)", fieldLocalizer.activeSide.name, fieldLocalizer.fusionCorrectionsCount)
                else "LOCAL (Waiting for 2+ tags)"
            )
            telemetry.addData("Target Offset", "%.1f° | Batt: %s", expectedOffset, batteryVoltage?.let { String.format(Locale.US, "%.2fV", it) } ?: "N/A")
            telemetry.addData("AprilTag tx", if (currentTx != null) String.format(Locale.US, "%.2f° (%d tags)", currentTx, aprilTag.tagCount) else "No Tag")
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
                intakeLauncher.measuredNectarVelocity,
                intakeLauncher.measuredPollenVelocity,
                robot.nectarLauncherServo?.position ?: 0.0,
                robot.pollenLauncherServo?.position ?: 0.0,
                controls.latestEstimatedDistanceInches ?: targetDistanceInches
            )
        }
    }
}
