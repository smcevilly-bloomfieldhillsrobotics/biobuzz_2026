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

    // Selected parameter for Gamepad adjustment:
    // 0=KP, 1=KD, 2=KF, 3=MaxTurnPower, 4=AimOffset, 5=Alliance
    private var selectedParam = 0
    private val paramNames = arrayOf("KP (Prop)", "KD (Deriv)", "KF (FeedFwd)", "Max Turn Pwr", "Aim Offset (°)", "Alliance Side")

    // Step sizes for PID adjustment
    private val stepSizes = arrayOf(0.0001, 0.0005, 0.001, 0.005, 0.01, 0.05, 0.1)
    private var currentStepIndex = 2 // Default: 0.001 step size

    // Gamepad button edge detection
    private var lastX = false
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
            val targetTx = aprilTag?.txDegrees
            val isLiveTagValid = aprilTag?.isValid == true

            val autoAimActive = forceAutoAim || controls.isAutoAimRequested
            val horizDist = aprilTag?.horizontalDistanceInches?.takeIf { it > 0.0 }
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
                odomVelYInPerSec = if (odometry.isInitialized) odometry.velYInchesPerSec else 0.0
            )
            val isTagValid = isLiveTagValid || controls.lastAimErrorDegrees != null

            pedroMecanum.drive(powers, true)

            // Update RGB Indicator Light state
            rgbIndicator.updateStatus(
                cameraInitialized = aimingSubsystem.isInitialized,
                aprilTagValid = isTagValid,
                isAimed = controls.isAimedAtTarget,
                isBlueAlliance = isBlueAlliance,
                isInitPhase = false
            )

            // Send telemetry packet to FTC Dashboard graphing
            val packet = TelemetryPacket()
            val error = controls.lastAimErrorDegrees
                ?: if (isLiveTagValid && (targetTx != null)) targetTx - controls.getAimOffsetDegrees(horizDist) else 0.0
            packet.put("Target Offset (°)", if (isLiveTagValid) targetTx ?: 0.0 else 0.0)
            packet.put("Aim Error (°)", if (isTagValid) error else 0.0)
            packet.put("Tag Count", (aprilTag?.tagCount ?: 0).toDouble())
            packet.put("Gyro Fused", if (controls.isUsingGyroFusion) 1.0 else 0.0)
            packet.put("Turn Power", powers.turn())
            packet.put("KP", DriverControls.KP)
            packet.put("KD", DriverControls.KD)
            packet.put("KF", DriverControls.KF)
            packet.put("Max Turn Power", DriverControls.MAX_TURN_POWER)
            packet.put("Static Aim Offset (°)", DriverControls.STATIC_AIM_OFFSET_DEGREES)
            packet.put("Is Aimed Locked", if (controls.isAimedAtTarget) 1.0 else 0.0)
            packet.put("Auto-Aim Active", if (autoAimActive) 1.0 else 0.0)
            packet.put("Alliance", if (isBlueAlliance) "BLUE" else "RED")
            FtcDashboard.getInstance().sendTelemetryPacket(packet)

            // Stream Telemetry to Driver Station
            val stateStr = when {
                autoAimActive && controls.isAimedAtTarget -> "LOCKED ON TARGET"
                autoAimActive && isTagValid -> String.format(Locale.US, "TRACKING (tx: %+.2f° | error: %+.2f°)", targetTx ?: 0.0, error)
                autoAimActive -> "SEARCHING FOR TARGET..."
                else -> "OFF (Hold LT on GP1/GP2 or Press START)"
            }

            val allianceStr = if (isBlueAlliance) "BLUE ALLIANCE (Tags 38-45)" else "RED ALLIANCE (Tags 30-37)"

            telemetry.addData("1. Alliance", allianceStr)
            telemetry.addData("2. Auto-Aim State", stateStr)
            telemetry.addData("3. Target Tag", if ((aprilTag != null) && aprilTag.isValid) "#${aprilTag.id} (${aprilTag.tagCount} tags) | Dist: %.1f in | tx: %+.2f°".format(Locale.US, aprilTag.distanceInches, targetTx) else "None Detected")
            telemetry.addData("4. RGB Light Indicator", "%s (Pos: %.3f) | GyroFused: %s".format(Locale.US, rgbIndicator.currentState.name, rgbIndicator.currentPosition, if (controls.isUsingGyroFusion) "ON" else "OFF"))
            telemetry.addData(
                "5. Current PDF & Config",
                "KP: %.4f | KD: %.4f | KF: %.4f | MaxPwr: %.2f | Offset: %.1f°",
                DriverControls.KP, DriverControls.KD, DriverControls.KF,
                DriverControls.MAX_TURN_POWER, DriverControls.STATIC_AIM_OFFSET_DEGREES,
            )
            telemetry.addData(
                "6. Selected Param",
                "%s: %s | Step Size: %.4f (Use Bumpers to change step)",
                paramNames[selectedParam],
                if (selectedParam == 5) (if (isBlueAlliance) "BLUE" else "RED") else "Active",
                stepSizes[currentStepIndex]
            )
            telemetry.addData(
                "7. Controls",
                "X: P | B: D | A: F | Back: MaxPwr | D-Pad L/R: Cycle | START: Aim (%s)",
                if (forceAutoAim) "ON" else "OFF"
            )
            telemetry.update()
        }

        rgbIndicator.stop()
        pedroMecanum.drive(DrivePowers(0.0, 0.0, 0.0), false)
    }

    private fun handleGamepadInput() {
        // Direct parameter selection shortcuts (0=KP, 1=KD, 2=KF, 3=MaxTurnPower)
        if (gamepad1.x && !lastX) selectedParam = 0
        if (gamepad1.b && !lastB) selectedParam = 1
        if (gamepad1.a && !lastA) selectedParam = 2
        if (gamepad1.back && !lastBack) selectedParam = 3
        lastX = gamepad1.x
        lastB = gamepad1.b
        lastA = gamepad1.a
        lastBack = gamepad1.back

        // D-Pad Left / Right parameter cycling (0..5)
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
                0 -> DriverControls.KP += step
                1 -> DriverControls.KD += step
                2 -> DriverControls.KF += step
                3 -> DriverControls.MAX_TURN_POWER = (DriverControls.MAX_TURN_POWER + step).coerceAtMost(1.0)
                4 -> DriverControls.STATIC_AIM_OFFSET_DEGREES += step * 10.0
                5 -> isBlueAlliance = !isBlueAlliance // Toggle Alliance
            }
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            when (selectedParam) {
                0 -> DriverControls.KP = (DriverControls.KP - step).coerceAtLeast(0.0)
                1 -> DriverControls.KD = (DriverControls.KD - step).coerceAtLeast(0.0)
                2 -> DriverControls.KF = (DriverControls.KF - step).coerceAtLeast(0.0)
                3 -> DriverControls.MAX_TURN_POWER = (DriverControls.MAX_TURN_POWER - step).coerceAtLeast(0.0)
                4 -> DriverControls.STATIC_AIM_OFFSET_DEGREES -= step * 10.0
                5 -> isBlueAlliance = !isBlueAlliance // Toggle Alliance
            }
        }
        lastDpadUp = gamepad1.dpad_up
        lastDpadDown = gamepad1.dpad_down
    }
}
