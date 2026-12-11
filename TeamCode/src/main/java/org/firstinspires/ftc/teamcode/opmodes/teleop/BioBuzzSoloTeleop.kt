package org.firstinspires.ftc.teamcode.opmodes.teleop

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.NextCommand
import org.firstinspires.ftc.teamcode.nextftc.NextOpMode
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.subsystems.DriverControls
import org.firstinspires.ftc.teamcode.subsystems.IntakeLauncherSubsystem
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem
import org.firstinspires.ftc.teamcode.subsystems.RgbIndicatorSubsystem
import org.firstinspires.ftc.teamcode.subsystems.RobotFlightLogger
import org.firstinspires.ftc.teamcode.subsystems.RobotHardware
import org.firstinspires.ftc.teamcode.subsystems.TelemetrySubsystem
import org.firstinspires.ftc.teamcode.vision.FieldPoseHandoff
import org.firstinspires.ftc.teamcode.vision.LimelightAimingSubsystem
import org.firstinspires.ftc.teamcode.vision.TeleopFieldLocalizer
import java.util.Locale
import java.util.OptionalDouble
import kotlin.math.abs
import kotlin.math.hypot

/**
 * Dedicated 1-Player (Solo Driver) Drive & Shoot TeleOp (`Gamepad 1` only):
 * Combines full competition Mecanum driving, Pinpoint-IMU + Pure-Kotlin AprilTag Auto-Aim,
 * distance-scaled shared-shaft flywheel shooting, intake, and scooper onto a single controller
 * with zero button collisions.
 *
 * Controls (Gamepad 1 Only):
 * - **Left Stick**: Drive / Strafe (`0.5x` precision scale automatically when Scooper is down)
 * - **Right Stick X**: Manual Turn
 * - **Left Trigger (`LT`, hold)**: Gyro-Fused AprilTag Auto-Aim (with 360° blind pre-turn & strafe lead)
 * - **Right Trigger (`RT`, hold)**: Shoot Both Barrels (auto-spins flywheels if off, opens servos once
 *   Pollen encoder hits target speed, runs intake at 100%, and stays latched open until `RT` is released)
 * - **`A` Button**: Toggle Flywheel Pre-Spin ON / OFF (for instant zero-delay shots on `RT`)
 * - **Right Bumper (`RB`, hold) or `X` Button (tap in play)**: Intake Forward (momentary hold or hands-free latch)
 * - **Left Bumper (`LB`, hold)**: Intake Reverse / Unjam (also clears hands-free intake latch)
 * - **D-Pad Up / D-Pad Down**: Scooper Up / Scooper Down (for perimeter Flowers)
 * - **D-Pad Right / D-Pad Left**: Fine-adjust Flywheel Target Velocity (`+25 / -25` ticks/sec)
 * - **Alliance Selection**: In `INIT`, press `B` for RED (`30..37`), `X` for BLUE (`38..45`), or `Y` to toggle
 *   (during active play, `Back + Y` toggles alliance)
 * - **`Back` Button**: Reset Odometry to `(0, 0, 0°)`
 */
@TeleOp(name = "BioBuzz Solo Teleop (1 Player)", group = "Competition")
class BioBuzzSoloTeleop : NextOpMode() {

    companion object {
        const val SOLO_VELOCITY_STEP_TICKS = 25.0

        data class SoloMechanismCommand(
            val spinUpFlywheels: Boolean,
            val shootTrigger: Float,
            val intakeForward: Boolean,
            val intakeReverse: Boolean,
            val updatedIntakeLatch: Boolean
        )

        /**
         * Resolves 1-player flywheel, shoot, and intake commands cleanly so pulling `RT` can shoot
         * even if pre-spin (`A`) wasn't toggled beforehand, and `LB` (reverse) overrides & clears
         * any hands-free `X` intake latch.
         */
        @JvmStatic
        fun resolveSoloMechanisms(
            preSpinLatched: Boolean,
            intakeLatched: Boolean,
            rightTrigger: Float,
            rightBumper: Boolean,
            leftBumper: Boolean
        ): SoloMechanismCommand {
            val shootPulled = rightTrigger > 0.1f
            val nextIntakeLatch = if (leftBumper) false else intakeLatched
            val effectiveIntakeFwd = !leftBumper && (rightBumper || nextIntakeLatch)
            val effectiveSpinUp = preSpinLatched || shootPulled
            return SoloMechanismCommand(
                spinUpFlywheels = effectiveSpinUp,
                shootTrigger = rightTrigger,
                intakeForward = effectiveIntakeFwd,
                intakeReverse = leftBumper,
                updatedIntakeLatch = nextIntakeLatch
            )
        }
    }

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

    private var isBlueAlliance: Boolean = false
    private var preSpinLatched: Boolean = false
    private var handsFreeIntakeLatched: Boolean = false
    private var flightLogger: RobotFlightLogger? = null

    private var cachedBatteryVoltage: Double? = null
    private var lastVoltageSampleMs: Long = 0L
    private var lastTelemetryPublishMs: Long = 0L

    private var lastInitX = false
    private var lastInitB = false
    private var lastInitY = false

    private val fieldCentric = false

    private val activeAlliance: AllianceColor
        get() = if (isBlueAlliance) AllianceColor.BLUE else AllianceColor.RED

    private val validTagIds: IntRange
        get() = if (isBlueAlliance) 38..45 else 30..37

    private val allianceName: String
        get() = if (isBlueAlliance) "BLUE ALLIANCE (SOLO)" else "RED ALLIANCE (SOLO)"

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

    private fun switchAlliance(targetAlliance: AllianceColor) {
        val nextBlue = (targetAlliance == AllianceColor.BLUE)
        if (isBlueAlliance == nextBlue && ::fieldLocalizer.isInitialized) return
        isBlueAlliance = nextBlue
        fieldLocalizer = TeleopFieldLocalizer(targetAlliance)
        val handoffPose = FieldPoseHandoff.peekForAlliance(targetAlliance)
        if (handoffPose != null) {
            odometry.resetPosition(handoffPose.xInches, handoffPose.yInches, handoffPose.headingDeg)
            follower.setPose(Pose(handoffPose.xInches, handoffPose.yInches, Math.toRadians(handoffPose.headingDeg)))
            fieldLocalizer.markLocalizedFromHandoff(handoffPose)
        } else {
            fieldLocalizer.resetLocalization()
        }
        if (::controls.isInitialized) {
            controls.resetAimTracker()
        }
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

        preSpinLatched = false
        handsFreeIntakeLatched = false
        cachedBatteryVoltage = null
        lastVoltageSampleMs = 0L
        lastTelemetryPublishMs = 0L
        lastInitX = false
        lastInitB = false
        lastInitY = false

        // Auto-detect initial alliance from post-Autonomous FieldPoseHandoff or saved AutoConfig
        val redHandoff = FieldPoseHandoff.peekForAlliance(AllianceColor.RED)
        val blueHandoff = FieldPoseHandoff.peekForAlliance(AllianceColor.BLUE)
        val initialAlliance = when {
            redHandoff != null && blueHandoff != null ->
                if (blueHandoff.timestampMs >= redHandoff.timestampMs) AllianceColor.BLUE else AllianceColor.RED
            blueHandoff != null -> AllianceColor.BLUE
            redHandoff != null -> AllianceColor.RED
            else -> try {
                AutoConfigManager.loadConfig().alliance
            } catch (_: Throwable) {
                AllianceColor.RED
            }
        }
        isBlueAlliance = (initialAlliance == AllianceColor.BLUE)
        fieldLocalizer = TeleopFieldLocalizer(initialAlliance)

        val handoffPose = FieldPoseHandoff.peekForAlliance(initialAlliance)
        if (handoffPose != null) {
            odometry.resetPosition(handoffPose.xInches, handoffPose.yInches, handoffPose.headingDeg)
            follower.setPose(Pose(handoffPose.xInches, handoffPose.yInches, Math.toRadians(handoffPose.headingDeg)))
            fieldLocalizer.markLocalizedFromHandoff(handoffPose)
        } else {
            odometry.resetPosition(0.0, 0.0, 0.0)
            follower.setPose(Pose(0.0, 0.0, 0.0))
        }

        bindSoloGamepad1Controls()
        publishInitTelemetry()
        rgbIndicator.updateStatus(
            cameraInitialized = aimingSubsystem.isInitialized,
            aprilTagValid = false,
            isAimed = false,
            isBlueAlliance = isBlueAlliance,
            isInitPhase = true
        )
    }

    private fun bindSoloGamepad1Controls() {
        // 'A' (when not holding Start for DS controller assignment): toggle continuous flywheel pre-spin
        driver1.a.onPress {
            if (!driver1.gamepad.start) {
                preSpinLatched = !preSpinLatched
            }
        }

        // 'X': toggle hands-free continuous intake ON/OFF during active play
        driver1.x.onPress {
            if (!driver1.gamepad.back) {
                handsFreeIntakeLatched = !handsFreeIntakeLatched
            }
        }

        // 'Back' + 'Y' during play toggles Alliance; standalone 'Back' resets odometry
        driver1.y.onPress {
            if (driver1.gamepad.back) {
                switchAlliance(if (isBlueAlliance) AllianceColor.RED else AllianceColor.BLUE)
            }
        }
        driver1.back.onPress {
            if (!driver1.gamepad.y) {
                odometry.resetPosition(0.0, 0.0, 0.0)
                follower.setPose(Pose(0.0, 0.0, 0.0))
                fieldLocalizer.resetLocalization()
                FieldPoseHandoff.clear()
                controls.resetAimTracker()
            }
        }

        // D-Pad Up / Down: Scooper Up / Down
        driver1.dpadUp.onPress { intakeLauncher.setScooperUp() }
        driver1.dpadDown.onPress { intakeLauncher.setScooperDown() }

        // D-Pad Right / Left: Fine flywheel speed trim (+25 / -25 ticks/sec)
        driver1.dpadRight.onPress { intakeLauncher.adjustVelocity(+SOLO_VELOCITY_STEP_TICKS) }
        driver1.dpadLeft.onPress { intakeLauncher.adjustVelocity(-SOLO_VELOCITY_STEP_TICKS) }
    }

    private fun publishInitTelemetry() {
        val handoffPose = FieldPoseHandoff.peekForAlliance(activeAlliance)
        telemetry.addData("Mode", "1-PLAYER SOLO DRIVE & SHOOT (Gamepad 1 Only)")
        telemetry.addData("Alliance [INIT: B=RED | X=BLUE | Y=Toggle]", "$allianceName ($validTagIds)")
        telemetry.addData(
            "Field Pose",
            if (handoffPose != null) String.format(Locale.US, "AUTO HANDOFF (%.1f, %.1f, %.0f°)", handoffPose.xInches, handoffPose.yInches, handoffPose.headingDeg)
            else "LOCAL (Will auto-lock on 2+ AprilTags)"
        )
        telemetry.addData("Drive & Aim", "Sticks: Drive/Turn | Hold LT: Auto-Aim | Back: Reset Odom")
        telemetry.addData("Shoot & Intake", "Hold RT: Shoot (Auto-Spin) | A: Pre-Spin | RB/X: Intake | LB: Unjam")
        telemetry.addData("Scoop & Speed", "D-Pad Up/Down: Scooper | D-Pad Right/Left: Speed ±25")
        telemetry.update()
    }

    override fun onInitLoop() {
        val gp = gamepad1
        if (gp.x && !lastInitX && !gp.start) {
            switchAlliance(AllianceColor.BLUE)
        } else if (gp.b && !lastInitB && !gp.start) {
            switchAlliance(AllianceColor.RED)
        } else if (gp.y && !lastInitY && !gp.start) {
            switchAlliance(if (isBlueAlliance) AllianceColor.RED else AllianceColor.BLUE)
        }
        lastInitX = gp.x
        lastInitB = gp.b
        lastInitY = gp.y

        aimingSubsystem.refresh()
        val previewTag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        rgbIndicator.updateStatus(
            cameraInitialized = aimingSubsystem.isInitialized,
            aprilTagValid = (previewTag != null && previewTag.isValid),
            isAimed = false,
            isBlueAlliance = isBlueAlliance,
            isInitPhase = true
        )
        publishInitTelemetry()
    }

    override fun onStartCommand(): NextCommand? {
        robot.energizeLauncherAndScooperServos()
        intakeLauncher.invalidateCommandCache()
        handsFreeIntakeLatched = false // Clear any INIT button presses so intake starts off cleanly
        flightLogger?.close()
        flightLogger = RobotFlightLogger("TeleOp_SOLO_${activeAlliance.name}").also {
            it.log(RobotFlightLogger.LogRow(phaseOrStep = "SOLO_TELEOP_START", event = "OPMODE_START"))
        }
        return null
    }

    override fun onStop() {
        flightLogger?.log(RobotFlightLogger.LogRow(phaseOrStep = "SOLO_TELEOP_STOP", event = "OPMODE_STOP"))
        flightLogger?.close()
        flightLogger = null
    }

    override fun onLoop() {
        val nowMs = System.currentTimeMillis()
        odometry.update(null)
        aimingSubsystem.refresh()

        val usePinpointGyro = odometry.isInitialized
        val aprilTag = if (usePinpointGyro) {
            aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        } else {
            aimingSubsystem.getStableAprilTag(validTagIds, ignoreUpsideDown = true)
        }

        if (usePinpointGyro && BioBuzzBaseTeleop.ENABLE_TELEOP_VISION_POSE_FUSION) {
            val locUpdate = fieldLocalizer.update(
                nowMs = nowMs,
                odomXIn = odometry.posX,
                odomYIn = odometry.posY,
                odomHeadingDeg = odometry.heading,
                angularVelDegPerSec = odometry.headingVelocityDegPerSec,
                visionEstimate = aimingSubsystem.getCachedVisionEstimate(),
                odomVelXInPerSec = odometry.velXInchesPerSec,
                odomVelYInPerSec = odometry.velYInchesPerSec,
                imuAssistedSupplier = { capH -> aimingSubsystem.solveImuAssistedFieldPositionXY(capH) },
                kotlinColdStartSupplier = { aimingSubsystem.solveKotlinColdStartVisionEstimate() },
                frameLatencySec = aimingSubsystem.getCachedFrameTiming()?.second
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

        val isScoopDown = (intakeLauncher.scooperPosition <= IntakeLauncherSubsystem.SCOOPER_DOWN_POSITION + 0.1)
        val driveSpeedScale = if (isScoopDown) 0.5 else 1.0

        // Gamepad 1: Drive + Left Trigger (LT) Auto-Aim (strictly GP1 only so unused GP2 cannot interfere)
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
            batteryVoltage = batteryVoltage,
            allowDriver2AutoAim = false
        )
        pedroMecanum.drive(powers, true)

        val isAimed = controls.isAimedAtTarget
        val mechCmd = resolveSoloMechanisms(
            preSpinLatched = preSpinLatched,
            intakeLatched = handsFreeIntakeLatched,
            rightTrigger = driver1.gamepad.right_trigger,
            rightBumper = driver1.gamepad.right_bumper,
            leftBumper = driver1.gamepad.left_bumper
        )
        handsFreeIntakeLatched = mechCmd.updatedIntakeLatch

        val effectiveLaunchDist = controls.latestEstimatedDistanceInches ?: targetDistanceInches
        intakeLauncher.update(
            mechCmd.spinUpFlywheels,
            mechCmd.shootTrigger,
            0.0f, // LT on GP1 is Auto-Aim; RT fires both barrels via shared single-button latch!
            mechCmd.intakeForward,
            mechCmd.intakeReverse,
            effectiveLaunchDist,
            isAimed,
            targetTagHeightInches
        )

        val isVisionTrackValid = isLiveTagValid || controls.isAimVisionConfirmed
        rgbIndicator.updateStatus(
            cameraInitialized = aimingSubsystem.isInitialized,
            aprilTagValid = isVisionTrackValid,
            isAimed = isAimed,
            isBlueAlliance = isBlueAlliance,
            isInitPhase = false
        )

        val currentTx = aprilTag?.txDegrees
        val aimErrorDeg = controls.lastAimErrorDegrees ?: if (currentTx != null) currentTx - expectedOffset else null
        val servosOpenNow = intakeLauncher.isNectarFiringLatched || intakeLauncher.isPollenFiringLatched
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = "SOLO_DRIVE",
                odomXIn = odometry.posX,
                odomYIn = odometry.posY,
                odomHeadingDeg = odometry.heading,
                odomVxInPerSec = odometry.velXInchesPerSec,
                odomVyInPerSec = odometry.velYInchesPerSec,
                odomOmegaDegPerSec = odometry.headingVelocityDegPerSec,
                tag = aprilTag,
                effectiveHorizDistIn = effectiveLaunchDist,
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

        val telemetryIntervalMs = TelemetrySubsystem.TELEMETRY_INTERVAL_MS.coerceAtLeast(0L)
        if (lastTelemetryPublishMs == 0L || (nowMs - lastTelemetryPublishMs) >= telemetryIntervalMs) {
            lastTelemetryPublishMs = nowMs

            val wheelPowers = pedroMecanum.wheelPowers
            val flPower = if (wheelPowers.isNotEmpty()) wheelPowers[0] else 0.0
            val frPower = if (wheelPowers.size > 1) wheelPowers[1] else 0.0
            val blPower = if (wheelPowers.size > 2) wheelPowers[2] else 0.0
            val brPower = if (wheelPowers.size > 3) wheelPowers[3] else 0.0

            val gp1AutoAimRequested = driver1.gamepad.left_trigger > DriverControls.AUTO_AIM_TRIGGER_THRESHOLD
            val aimLockStatus = when {
                controls.isAimedAtTarget -> "LOCKED ON TARGET (GREEN)"
                gp1AutoAimRequested && isVisionTrackValid ->
                    String.format(Locale.US, "TRACKING VISION (Err: %+.1f°)", aimErrorDeg ?: 0.0)
                gp1AutoAimRequested && aimErrorDeg != null ->
                    String.format(Locale.US, "PRE-TURN [%s] (Err: %+.1f°)", controls.latestAimSource.name, aimErrorDeg)
                isVisionTrackValid ->
                    String.format(Locale.US, "TAG IN SIGHT (%d tags | tx: %.1f°)", aprilTag?.tagCount ?: 0, currentTx ?: 0.0)
                fieldLocalizer.isFieldLocalized ->
                    "READY (FIELD POSE LOCKED - ${fieldLocalizer.activeSide.name})"
                else -> "SEARCHING FOR TAG..."
            }

            telemetry.addData("--- 1-Player Solo TeleOp (GP1 Only) ---", "")
            telemetry.addData("Alliance [Back+Y: Switch]", "$allianceName ($validTagIds)")
            telemetry.addData("Aim Status [Hold LT]", aimLockStatus)
            telemetry.addData(
                "Flywheel & Intake",
                "Pre-Spin [A]: %s | Shoot [RT]: %s | Intake [RB/X]: %s",
                if (preSpinLatched) "ON" else "OFF (RT auto-spins)",
                if (servosOpenNow) "FIRING" else if (driver1.gamepad.right_trigger > 0.1f) "SPINNING TO SPEED..." else "READY",
                when {
                    mechCmd.intakeReverse -> "REVERSE (LB)"
                    handsFreeIntakeLatched -> "LATCHED ON (X)"
                    mechCmd.intakeForward -> "ON (RB)"
                    else -> "OFF"
                }
            )
            telemetry.addData(
                "Field Pose",
                if (fieldLocalizer.isFieldLocalized) String.format(Locale.US, "LOCKED (%s | Fusions: %d)", fieldLocalizer.activeSide.name, fieldLocalizer.fusionCorrectionsCount)
                else "LOCAL (Waiting for 2+ tags)"
            )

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
                effectiveLaunchDist
            )
        }
    }
}
