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
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.revhub.drivetrains.Mecanum
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import org.firstinspires.ftc.teamcode.nextftc.NextGamepad
import java.util.Locale

/**
 * Dedicated Auto-Aim PIDF Tuning TeleOp with Alliance Selection & RGB Indicator Light Feedback.
 *
 * 1. GAMEPAD 1 CONTROLLER TUNING:
 *    - 'X' Button: Select KP (Proportional gain)
 *    - 'Y' Button: Select KI (Integral gain)
 *    - 'B' Button: Select KD (Derivative gain)
 *    - 'A' Button: Select KF (Feedforward gain)
 *    - 'Back' Button: Select Max Turn Power
 *    - D-Pad Left / Right: Cycle active parameter (KP, KI, KD, KF, MaxPwr, Offset, Alliance)
 *    - D-Pad Up / Down: Increase / Decrease active parameter or toggle Alliance (RED/BLUE)
 *    - Right Bumper / Left Bumper: Increase / Decrease step size (0.0001 to 0.1)
 *    - 'Start' Button: Toggle Force Auto-Aim ON/OFF (or pull Left Trigger to aim)
 *    - Left Stick: Drive/Strafe robot while auto-aiming
 *
 * 2. RGB LIGHT INDICATOR:
 *    - PURPLE: Camera Offline
 *    - RED / BLUE: Selected Alliance Standby
 *    - ORANGE: Alliance AprilTag Detected
 *    - GREEN: Locked & Aimed at Target
 *
 * 3. FTC DASHBOARD TUNING (Real-time live graphs):
 *    - Open http://192.168.43.1:8080/dash
 *    - Under "DriverControls", adjust KP, KI, KD, KF, MAX_TURN_POWER, STATIC_AIM_OFFSET_DEGREES
 */
@TeleOp(name = "Auto Aim PID Tuner", group = "Tuning")
class AutoAimPIDTuner : LinearOpMode() {

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: Mecanum
    private lateinit var odometry: OdometrySubsystem
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var rgbIndicator: RgbIndicatorSubsystem
    private lateinit var controls: DriverControls

    // Alliance Selection: false = RED ALLIANCE (Tags 30..37), true = BLUE ALLIANCE (Tags 38..45)
    private var isBlueAlliance = false
    private var fieldLocalizer = TeleopFieldLocalizer(AllianceColor.RED)
    private var cachedBatteryVoltage: Double? = null
    private var lastVoltageSampleMs = 0L
    private var lastTelemetryPublishMs = 0L

    // Selected parameter for Gamepad adjustment:
    // 0=AIM_KP_VEL (or KP), 1=AIM_KV_TURN, 2=AIM_KD_RATE (or KD), 3=KF (kS), 4=MaxTurnPower, 5=AimOffset, 6=Alliance, 7=RateFF Mode
    private var selectedParam = 0
    private val paramNames = arrayOf(
        "KP_VEL (deg/s/deg)",
        "KV_TURN (pwr/deg/s)",
        "KD_RATE (pwr/deg/s)",
        "KF / kS (Friction)",
        "Max Turn Pwr",
        "Aim Offset (°)",
        "Alliance Side",
        "RateFF Mode"
    )

    // Step sizes for tuning adjustment
    private val stepSizes = arrayOf(0.0001, 0.0005, 0.001, 0.005, 0.01, 0.05, 0.1, 0.5)
    private var currentStepIndex = 2 // Default: 0.001 step size

    // Gamepad button edge detection
    private var lastX = false
    private var lastY = false
    private var lastB = false
    private var lastA = false
    private var lastBack = false
    private var lastStart = false
    private var lastDpadUp = false
    private var lastDpadDown = false
    private var lastDpadLeft = false
    private var lastDpadRight = false
    private var lastRightBumper = false
    private var lastLeftBumper = false

    private var forceAutoAim = false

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

    override fun runOpMode() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
        robot.initIntakeAndLauncher(hardwareMap) // Initializes aimLightServo / Blinkin
        robot.initLimelight(hardwareMap)
        robot.initPinpoint(hardwareMap)

        pedroMecanum = robot.createPedroMecanum(hardwareMap)
        odometry = OdometrySubsystem(robot)
        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)
        rgbIndicator = RgbIndicatorSubsystem(robot)

        val driver1 = NextGamepad(gamepad1)
        val driver2 = NextGamepad(gamepad2)
        controls = DriverControls(driver1, driver2)

        telemetry.addLine("=== AUTO AIM PIDF TUNER INITIALIZED ===")
        telemetry.addLine("Connect laptop to http://192.168.43.1:8080/dash")
        telemetry.addLine("Select parameter with X(P), Y(I), B(D), A(F), Back(MaxPwr), D-Pad L/R")
        telemetry.addLine("Toggle Alliance via D-Pad L/R -> Alliance Side -> D-Pad Up/Down")
        telemetry.addLine("Press START to toggle continuous Auto-Aim.")
        telemetry.update()

        // Init phase loop: update visual indicators while waiting for start
        while (!isStarted && !isStopRequested) {
            driver1.update()
            driver2.update()
            handleGamepadInput()

            val filterRange = if (isBlueAlliance) 38..45 else 30..37
            aimingSubsystem.update(null)
            val aprilTag = aimingSubsystem.getBestAprilTag(filterRange = filterRange, ignoreUpsideDown = true)

            rgbIndicator.updateStatus(
                cameraInitialized = aimingSubsystem.isInitialized,
                aprilTagValid = ((aprilTag != null) && aprilTag.isValid),
                isAimed = false,
                isBlueAlliance = isBlueAlliance,
                isInitPhase = true,
            )

            telemetry.addData("Alliance Selected", if (isBlueAlliance) "BLUE ALLIANCE (Tags 38-45)" else "RED ALLIANCE (Tags 30-37)")
            telemetry.addData("RGB Light State", rgbIndicator.currentState.name)
            telemetry.update()
            sleep(20)
        }

        if (isStopRequested) return

        while (opModeIsActive()) {
            val nowMs = System.currentTimeMillis()
            driver1.update()
            driver2.update()
            handleGamepadInput()

            // Update sensors (matches BioBuzzBaseTeleop loop cadence & Pinpoint IMU fusion)
            odometry.update(null)
            val filterRange = if (isBlueAlliance) 38..45 else 30..37
            aimingSubsystem.refresh()
            val aprilTag = if (odometry.isInitialized) {
                aimingSubsystem.getBestAprilTag(filterRange = filterRange, ignoreUpsideDown = true)
            } else {
                aimingSubsystem.getStableAprilTag(filterRange = filterRange, ignoreUpsideDown = true)
            }

            if (odometry.isInitialized) {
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
                        controls.resetAimTracker()
                    }
                    TeleopFieldLocalizer.PoseAction.BLEND_XY_ONLY -> {
                        odometry.setPositionXY(locUpdate.newXInches, locUpdate.newYInches)
                    }
                    TeleopFieldLocalizer.PoseAction.NONE -> Unit
                }
            }

            val fieldTargetXY = if (odometry.isInitialized) fieldLocalizer.getActiveFieldTargetXY() else null
            val targetTx = aprilTag?.txDegrees
            val isLiveTagValid = aprilTag?.isValid == true

            val autoAimActive = forceAutoAim || controls.isAutoAimRequested
            val horizDist = aprilTag?.horizontalDistanceInches?.takeIf { it > 0.0 }
            val batteryVoltage = readBatteryVoltageCached(nowMs)
            val powers = controls.getDrivePowersWithAutoAim(
                targetTxDegrees = targetTx,
                isTagValid = isLiveTagValid,
                targetDistanceInches = horizDist,
                odomHeadingDeg = if (odometry.isInitialized) odometry.heading else null,
                odomHeadingVelDegPerSec = if (odometry.isInitialized) odometry.headingVelocityDegPerSec else null,
                visionTimestampMs = aprilTag?.frameTimestampMs,
                visionLatencySec = aprilTag?.totalLatencySec ?: 0.0,
                forceAutoAim = forceAutoAim,
                odomVelXInPerSec = if (odometry.isInitialized) odometry.velXInchesPerSec else 0.0,
                odomVelYInPerSec = if (odometry.isInitialized) odometry.velYInchesPerSec else 0.0,
                odomXIn = if (odometry.isInitialized) odometry.posX else null,
                odomYIn = if (odometry.isInitialized) odometry.posY else null,
                visionTagCount = aprilTag?.tagCount ?: 1,
                fieldTargetXIn = fieldTargetXY?.first,
                fieldTargetYIn = fieldTargetXY?.second,
                batteryVoltage = batteryVoltage
            )
            val isVisionValid = isLiveTagValid || controls.isAimVisionConfirmed
            val isAnyTrackValid = isVisionValid || controls.lastAimErrorDegrees != null

            pedroMecanum.drive(powers, true)

            // Update RGB Indicator Light state (strictly vision-confirmed)
            rgbIndicator.updateStatus(
                cameraInitialized = aimingSubsystem.isInitialized,
                aprilTagValid = isVisionValid,
                isAimed = controls.isAimedAtTarget,
                isBlueAlliance = isBlueAlliance,
                isInitPhase = false
            )

            // Throttled Dashboard & Driver Station telemetry (~25Hz) to match competition loop cadence
            val telemetryIntervalMs = TelemetrySubsystem.TELEMETRY_INTERVAL_MS.coerceAtLeast(0L)
            if (lastTelemetryPublishMs == 0L || (nowMs - lastTelemetryPublishMs) >= telemetryIntervalMs) {
                lastTelemetryPublishMs = nowMs

                val packet = TelemetryPacket()
                val error = controls.lastAimErrorDegrees
                    ?: if (isLiveTagValid && (targetTx != null)) targetTx - controls.getAimOffsetDegrees(horizDist) else 0.0
                packet.put("Target Offset (°)", if (isLiveTagValid) targetTx ?: 0.0 else 0.0)
                packet.put("Aim Error (°)", if (isAnyTrackValid) error else 0.0)
                packet.put("Aim Source", controls.latestAimSource.name)
                packet.put("Tag Count", (aprilTag?.tagCount ?: 0).toDouble())
                packet.put("Gyro Fused", if (controls.isUsingGyroFusion) 1.0 else 0.0)
                packet.put("Field Localized", if (fieldLocalizer.isFieldLocalized) 1.0 else 0.0)
                packet.put("Turn Power", powers.turn())
                packet.put("AIM_KP_VEL", DriverControls.AIM_KP_VEL)
                packet.put("AIM_KV_TURN", DriverControls.AIM_KV_TURN)
                packet.put("AIM_KD_RATE", DriverControls.AIM_KD_RATE)
                packet.put("KF", DriverControls.KF)
                packet.put("Max Turn Power", DriverControls.MAX_TURN_POWER)
                packet.put("Static Aim Offset (°)", DriverControls.STATIC_AIM_OFFSET_DEGREES)
                packet.put("Is Aimed Locked", if (controls.isAimedAtTarget) 1.0 else 0.0)
                packet.put("Auto-Aim Active", if (autoAimActive) 1.0 else 0.0)
                packet.put("Alliance", if (isBlueAlliance) "BLUE" else "RED")
                FtcDashboard.getInstance().sendTelemetryPacket(packet)

                val stateStr = when {
                    autoAimActive && controls.isAimedAtTarget -> "LOCKED ON TARGET"
                    autoAimActive && isVisionValid -> String.format(Locale.US, "TRACKING VISION (tx: %+.2f° | err: %+.2f°)", targetTx ?: 0.0, error)
                    autoAimActive && isAnyTrackValid -> String.format(Locale.US, "PRE-TURN [%s] (err: %+.2f°)", controls.latestAimSource.name, error)
                    autoAimActive -> "SEARCHING FOR TARGET..."
                    else -> "OFF (Hold LT on GP1/GP2 or Press START)"
                }

                val allianceStr = if (isBlueAlliance) "BLUE ALLIANCE (Tags 38-45)" else "RED ALLIANCE (Tags 30-37)"

                telemetry.addData("1. Alliance", allianceStr)
                telemetry.addData("2. Auto-Aim State", stateStr)
                telemetry.addData("3. Target Tag", if ((aprilTag != null) && aprilTag.isValid) "#${aprilTag.id} (${aprilTag.tagCount} tags) | Dist: %.1f in | tx: %+.2f°".format(Locale.US, aprilTag.distanceInches, targetTx) else "None Detected | FieldPose: ${if (fieldLocalizer.isFieldLocalized) "LOCKED" else "LOCAL"}")
                telemetry.addData("4. RGB Light Indicator", "%s | Source: %s | Batt: %s".format(Locale.US, rgbIndicator.currentState.name, controls.latestAimSource.name, batteryVoltage?.let { String.format(Locale.US, "%.2fV", it) } ?: "N/A"))
                telemetry.addData(
                    "5. RateFF & Config",
                    "KP_V: %.2f | KV: %.4f | KD_R: %.4f | kS: %.3f | Max: %.2f | Off: %.1f°",
                    DriverControls.AIM_KP_VEL, DriverControls.AIM_KV_TURN, DriverControls.AIM_KD_RATE,
                    DriverControls.KF, DriverControls.MAX_TURN_POWER, DriverControls.STATIC_AIM_OFFSET_DEGREES,
                )
                val selectedValueStr = when (selectedParam) {
                    0 -> String.format(Locale.US, "%.3f", DriverControls.AIM_KP_VEL)
                    1 -> String.format(Locale.US, "%.4f", DriverControls.AIM_KV_TURN)
                    2 -> String.format(Locale.US, "%.4f", DriverControls.AIM_KD_RATE)
                    3 -> String.format(Locale.US, "%.4f", DriverControls.KF)
                    4 -> String.format(Locale.US, "%.2f", DriverControls.MAX_TURN_POWER)
                    5 -> String.format(Locale.US, "%.1f°", DriverControls.STATIC_AIM_OFFSET_DEGREES)
                    6 -> if (isBlueAlliance) "BLUE" else "RED"
                    else -> if (DriverControls.USE_RATE_FF_CONTROLLER) "RATE_FF (ON)" else "LEGACY_PDF"
                }
                telemetry.addData(
                    "6. Selected Param",
                    "%s = %s | Step: %.4f (Bumpers change step)",
                    paramNames[selectedParam],
                    selectedValueStr,
                    stepSizes[currentStepIndex]
                )
                telemetry.addData(
                    "7. Controls",
                    "X: KP_V | Y: KV | B: KD_R | A: kS | Back: Max | D-Pad L/R: Cycle | START: Aim (%s)",
                    if (forceAutoAim) "ON" else "OFF"
                )
                telemetry.update()
            }
        }

        rgbIndicator.stop()
        pedroMecanum.drive(DrivePowers(0.0, 0.0, 0.0), false)
    }

    private fun handleGamepadInput() {
        // Direct parameter selection shortcuts (0=KP_VEL, 1=KV_TURN, 2=KD_RATE, 3=KF/kS, 4=MaxTurnPower)
        if (gamepad1.x && !lastX) selectedParam = 0
        if (gamepad1.y && !lastY) selectedParam = 1
        if (gamepad1.b && !lastB) selectedParam = 2
        if (gamepad1.a && !lastA) selectedParam = 3
        if (gamepad1.back && !lastBack) selectedParam = 4
        lastX = gamepad1.x
        lastY = gamepad1.y
        lastB = gamepad1.b
        lastA = gamepad1.a
        lastBack = gamepad1.back

        // D-Pad Left / Right parameter cycling (0..7)
        if (gamepad1.dpad_right && !lastDpadRight) {
            selectedParam = (selectedParam + 1) % paramNames.size
        }
        if (gamepad1.dpad_left && !lastDpadLeft) {
            selectedParam = if (selectedParam - 1 < 0) paramNames.size - 1 else selectedParam - 1
        }
        lastDpadRight = gamepad1.dpad_right
        lastDpadLeft = gamepad1.dpad_left

        // Toggle Force Auto-Aim
        if (gamepad1.start && !lastStart) {
            forceAutoAim = !forceAutoAim
        }
        lastStart = gamepad1.start

        // Adjust step size using Bumpers
        if (gamepad1.right_bumper && !lastRightBumper) {
            currentStepIndex = (currentStepIndex + 1).coerceAtMost(stepSizes.size - 1)
        }
        if (gamepad1.left_bumper && !lastLeftBumper) {
            currentStepIndex = (currentStepIndex - 1).coerceAtLeast(0)
        }
        lastRightBumper = gamepad1.right_bumper
        lastLeftBumper = gamepad1.left_bumper

        // Adjust parameter value using D-Pad Up / Down
        val step = stepSizes[currentStepIndex]
        if (gamepad1.dpad_up && !lastDpadUp) {
            when (selectedParam) {
                0 -> DriverControls.AIM_KP_VEL += step * 10.0
                1 -> DriverControls.AIM_KV_TURN += step
                2 -> DriverControls.AIM_KD_RATE += step
                3 -> DriverControls.KF += step
                4 -> DriverControls.MAX_TURN_POWER = (DriverControls.MAX_TURN_POWER + step).coerceAtMost(1.0)
                5 -> DriverControls.STATIC_AIM_OFFSET_DEGREES += step * 10.0
                6 -> {
                    isBlueAlliance = !isBlueAlliance
                    fieldLocalizer = TeleopFieldLocalizer(if (isBlueAlliance) AllianceColor.BLUE else AllianceColor.RED)
                    controls.resetAimTracker()
                }
                7 -> DriverControls.USE_RATE_FF_CONTROLLER = !DriverControls.USE_RATE_FF_CONTROLLER
            }
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            when (selectedParam) {
                0 -> DriverControls.AIM_KP_VEL = (DriverControls.AIM_KP_VEL - step * 10.0).coerceAtLeast(0.0)
                1 -> DriverControls.AIM_KV_TURN = (DriverControls.AIM_KV_TURN - step).coerceAtLeast(0.0)
                2 -> DriverControls.AIM_KD_RATE = (DriverControls.AIM_KD_RATE - step).coerceAtLeast(0.0)
                3 -> DriverControls.KF = (DriverControls.KF - step).coerceAtLeast(0.0)
                4 -> DriverControls.MAX_TURN_POWER = (DriverControls.MAX_TURN_POWER - step).coerceAtLeast(0.0)
                5 -> DriverControls.STATIC_AIM_OFFSET_DEGREES -= step * 10.0
                6 -> {
                    isBlueAlliance = !isBlueAlliance
                    fieldLocalizer = TeleopFieldLocalizer(if (isBlueAlliance) AllianceColor.BLUE else AllianceColor.RED)
                    controls.resetAimTracker()
                }
                7 -> DriverControls.USE_RATE_FF_CONTROLLER = !DriverControls.USE_RATE_FF_CONTROLLER
            }
        }
        lastDpadUp = gamepad1.dpad_up
        lastDpadDown = gamepad1.dpad_down
    }
}
