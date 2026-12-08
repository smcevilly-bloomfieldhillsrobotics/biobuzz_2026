package org.firstinspires.ftc.teamcode.opmodes.tuning

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.config.Config
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import java.util.Locale

/**
 * Dedicated Launcher PIDF Tuning TeleOp.
 *
 * 1. FTC DASHBOARD TUNING (Real-time live updates):
 *    - Open http://192.168.43.1:8080/dash
 *    - Under "LauncherConfig", adjust:
 *        - TARGET_VELOCITY (ticks/sec)
 *        - P, I, D, F
 *    - Graph "Target Vel", "Launcher Vel", and "Error" live on the dashboard plot!
 *
 * 2. GAMEPAD 1 CONTROLLER TUNING:
 *    - 'A' Button: Toggle Flywheel Spin-Up (ON / OFF)
 *    - Right Trigger: Fire / Open Feeder Servo
 *    - Right Bumper: Run Intake Forward (feed ball to test velocity drop on impact)
 *    - Left Bumper: Reverse Intake (unjam)
 *    - D-Pad Up / Down: Adjust active PIDF parameter (+ / -)
 *    - 'X' Button: Select P parameter
 *    - 'Y' Button: Select I parameter
 *    - 'B' Button: Select D parameter
 *    - D-Pad Right / Left: Adjust Target Velocity (+/- 50 ticks/sec)
 */
@TeleOp(name = "Launcher PIDF Tuner", group = "Tuning")
class LauncherPIDFTuner : LinearOpMode() {

    private val robot = RobotHardware()

    // Tracking last applied values
    private var lastP = -1.0
    private var lastI = -1.0
    private var lastD = -1.0
    private var lastF = -1.0

    // Selected parameter for Gamepad adjustment: 0=P, 1=I, 2=D, 3=F
    private var selectedParam = 0
    private val paramNames = arrayOf("P", "I", "D", "F")

    // Master step sizes for PIDF adjustment (Added 10.0 per request)
    private val stepSizes = arrayOf(0.01, 0.05, 0.1, 0.5, 1.0, 5.0, 10.0)
    private var currentStepIndex = 6 // Defaults to 10.0

    private lateinit var aimingSubsystem: LimelightAimingSubsystem

    // Button edge detectors
    private var lastA = false
    private var lastDpadUp = false
    private var lastDpadDown = false
    private var lastDpadLeft = false
    private var lastDpadRight = false
    private var lastX = false
    private var lastY = false
    private var lastBack = false
    private var lastStart = false
    private var lastRightBumper = false
    private var lastLeftBumper = false

    private var flywheelsSpinning = false

    override fun runOpMode() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initIntakeAndLauncher(hardwareMap)
        robot.initLimelight(hardwareMap)
        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)

        // Set initial rest servo position
        robot.launcherServo?.position = LauncherConfig.SERVO_REST_POS

        applyPIDF(force = true)

        telemetry.addLine("=== LAUNCHER PIDF TUNER INITIALIZED ===")
        telemetry.addLine("Connect laptop to http://192.168.43.1:8080/dash")
        telemetry.addLine("Find 'LauncherConfig' in dashboard panel to adjust P, I, D, F")
        telemetry.addLine("Press START to begin tuning.")
        telemetry.update()

        waitForStart()

        while (opModeIsActive()) {
            handleGamepadInput()

            // Update Limelight for AprilTag distance
            aimingSubsystem.update(null)
            val aprilTag = aimingSubsystem.getBestAprilTag(ignoreUpsideDown = true)

            // Check if PIDF values were updated in Dashboard
            if (LauncherConfig.P != lastP || LauncherConfig.I != lastI || LauncherConfig.D != lastD || LauncherConfig.F != lastF) {
                applyPIDF()
            }

            // Single launcher motor velocity command (Pure positive speed)
            if (flywheelsSpinning) {
                robot.launcherMotor?.velocity = LauncherConfig.TARGET_VELOCITY
                robot.pollenLauncher?.velocity = LauncherConfig.TARGET_VELOCITY
            } else {
                robot.launcherMotor?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
            }

            // Feeder servo controls:
            // - Right Trigger (RT): Controls Right Feeder Servo (Rest: 0.50, Launch: 0.15)
            // - Left Trigger (LT): Controls Left Feeder Servo (Rest: 0.15, Launch: 0.50)
            val rightTriggerPressed = gamepad1.right_trigger > 0.1f
            val leftTriggerPressed = gamepad1.left_trigger > 0.1f

            val rightServoPos = if (rightTriggerPressed) LauncherConfig.SERVO_LAUNCH_POS else LauncherConfig.SERVO_REST_POS
            val leftServoPos = if (leftTriggerPressed) 0.50 else 0.15

            robot.nectarLauncherServo?.position = rightServoPos
            robot.pollenLauncherServo?.position = leftServoPos

            // Intake control via 'B' button (uses slower SHOOTING_INTAKE_POWER while triggers are open)
            val isShootingNow = rightTriggerPressed || leftTriggerPressed
            val activeIntakeMag = if (isShootingNow) {
                LauncherConfig.SHOOTING_INTAKE_POWER.coerceIn(0.0, 1.0)
            } else {
                LauncherConfig.INTAKE_FORWARD_POWER.coerceIn(0.0, 1.0)
            }
            val intakePower = if (gamepad1.b) activeIntakeMag else 0.0
            robot.intake?.power = intakePower
            robot.intake2?.power = -intakePower

            // Velocity feedback
            val launcherVel = robot.launcherMotor?.velocity ?: 0.0
            val error = LauncherConfig.TARGET_VELOCITY - launcherVel

            // Sync distance & tip-height parameters from LauncherConfig (FTC Dashboard)
            syncScalingConfigFromDashboard()

            // Projected speed based on horizontal floor distance + Hive tip-height boost
            val horizDist = aprilTag?.horizontalDistanceInches ?: 0.0
            val slantDist = aprilTag?.distanceInches ?: 0.0
            val tagHeight = aprilTag?.avgTagHeightInches
            val tipBoost = IntakeLauncherSubsystem.computeTipHeightVelocityBoost(tagHeight)
            val projectedVel = if (horizDist > 0.0) {
                IntakeLauncherSubsystem.getDistanceScaledVelocity(LauncherConfig.TARGET_VELOCITY, horizDist, tagHeight)
            } else {
                IntakeLauncherSubsystem.getDistanceScaledVelocity(LauncherConfig.TARGET_VELOCITY, 0.0, tagHeight)
            }

            // Read hardware PIDF to confirm what the hub is actually running
            val hwPIDF = robot.launcherMotor?.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER)

            // Send packet to FTC Dashboard graph
            val packet = TelemetryPacket()
            packet.put("Target Vel", if (flywheelsSpinning) LauncherConfig.TARGET_VELOCITY else 0.0)
            packet.put("Launcher Vel", launcherVel)
            packet.put("Error", if (flywheelsSpinning) error else 0.0)
            packet.put("P", LauncherConfig.P)
            packet.put("I", LauncherConfig.I)
            packet.put("D", LauncherConfig.D)
            packet.put("F", LauncherConfig.F)
            if (aprilTag != null && aprilTag.isValid) {
                packet.put("AprilTag Horiz Dist (in)", horizDist)
                packet.put("AprilTag 3D Slant Dist (in)", slantDist)
                tagHeight?.let { packet.put("AprilTag Floor Height (in)", it) }
                packet.put("Tip Height Boost (ticks/s)", tipBoost)
                packet.put("AprilTag Offset (°)", aprilTag.txDegrees)
                packet.put("Projected Vel (Scaled)", projectedVel)
            }
            FtcDashboard.getInstance().sendTelemetryPacket(packet)

            // Driver Station telemetry
            val stateStr = if (flywheelsSpinning) String.format(Locale.US, "SPINNING (Target: %.0f)", LauncherConfig.TARGET_VELOCITY) else "STOPPED"
            telemetry.addData("1. State", stateStr)
            telemetry.addData("2. Actual Launcher Vel", "%.1f ticks/sec (Error: %+.1f)", launcherVel, error)

            if (aprilTag != null && aprilTag.isValid) {
                val tagStr = if (aprilTag.id >= 0) "#${aprilTag.id}" else "Lock"
                val heightStr = tagHeight?.let { String.format(Locale.US, "%.1f\"", it) } ?: "N/A"
                telemetry.addData(
                    "3. AprilTag",
                    "%s | Horiz: %.1f\" (3D: %.1f\") | H: %s (Tip: %+.0f) | Scaled: %.0f",
                    tagStr, horizDist, slantDist, heightStr, tipBoost, projectedVel
                )
            } else {
                telemetry.addData("3. AprilTag", "No Target Detected (Point camera at Hive)")
            }

            telemetry.addData(
                "4. Live Tuned PIDF",
                "P: %.2f | I: %.3f | D: %.3f | F: %.2f",
                LauncherConfig.P, LauncherConfig.I, LauncherConfig.D, LauncherConfig.F
            )
            if (hwPIDF != null) {
                telemetry.addData(
                    "5. Hub Hardware PIDF",
                    "P: %.2f | I: %.3f | D: %.3f | F: %.2f",
                    hwPIDF.p, hwPIDF.i, hwPIDF.d, hwPIDF.f
                )
            }
            telemetry.addData("Selected Param (Gamepad)", "${paramNames[selectedParam]} (Use D-Pad Up/Down to adjust by %.2f)", stepSizes[currentStepIndex])
            telemetry.addData("Controls", "START: Spin | B: Run Intake | RT: Right Servo | LT: Left Servo | Bumpers: Step Size")
            telemetry.update()

            sleep(10)
        }

        robot.launcherMotor?.velocity = 0.0
        robot.pollenLauncher?.velocity = 0.0
        robot.intake?.power = 0.0
        robot.intake2?.power = 0.0
    }

    private fun applyPIDF(force: Boolean = false) {
        if (!force && LauncherConfig.P == lastP && LauncherConfig.I == lastI && LauncherConfig.D == lastD && LauncherConfig.F == lastF) return

        val pidf = PIDFCoefficients(LauncherConfig.P, LauncherConfig.I, LauncherConfig.D, LauncherConfig.F)
        robot.launcherMotor?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf)
        robot.pollenLauncher?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf)

        lastP = LauncherConfig.P
        lastI = LauncherConfig.I
        lastD = LauncherConfig.D
        lastF = LauncherConfig.F

        // Keep companion object in IntakeLauncherSubsystem synced
        IntakeLauncherSubsystem.LAUNCHER_P = LauncherConfig.P
        IntakeLauncherSubsystem.LAUNCHER_I = LauncherConfig.I
        IntakeLauncherSubsystem.LAUNCHER_D = LauncherConfig.D
        IntakeLauncherSubsystem.LAUNCHER_F = LauncherConfig.F
        IntakeLauncherSubsystem.TARGET_VELOCITY = LauncherConfig.TARGET_VELOCITY
        syncScalingConfigFromDashboard()
    }

    private fun syncScalingConfigFromDashboard() {
        IntakeLauncherSubsystem.BASE_DISTANCE_INCHES = LauncherConfig.BASE_DISTANCE_INCHES
        IntakeLauncherSubsystem.VELOCITY_STEP_TICKS = LauncherConfig.VELOCITY_STEP_TICKS
        IntakeLauncherSubsystem.DISTANCE_SCALE_STEP_INCHES = LauncherConfig.DISTANCE_SCALE_STEP_INCHES
        IntakeLauncherSubsystem.TIPPED_UP_TAG_HEIGHT_INCHES = LauncherConfig.TIPPED_UP_TAG_HEIGHT_INCHES
        IntakeLauncherSubsystem.TIPPED_DOWN_TAG_HEIGHT_INCHES = LauncherConfig.TIPPED_DOWN_TAG_HEIGHT_INCHES
        IntakeLauncherSubsystem.TIPPED_DOWN_VELOCITY_OFFSET_TICKS = LauncherConfig.TIPPED_DOWN_VELOCITY_OFFSET_TICKS
        LimelightAimingSubsystem.TIPPED_UP_TAG_HEIGHT_INCHES = LauncherConfig.TIPPED_UP_TAG_HEIGHT_INCHES
        LimelightAimingSubsystem.TIPPED_DOWN_TAG_HEIGHT_INCHES = LauncherConfig.TIPPED_DOWN_TAG_HEIGHT_INCHES
        IntakeLauncherSubsystem.INTAKE_FORWARD_POWER = LauncherConfig.INTAKE_FORWARD_POWER
        IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER = LauncherConfig.SHOOTING_INTAKE_POWER
    }

    private fun handleGamepadInput() {
        // 'X' selects P, 'Y' selects I, 'A' selects F
        // 'Back' selects D (freed 'B' for Intake control)
        if (gamepad1.x && !lastX) selectedParam = 0
        if (gamepad1.y && !lastY) selectedParam = 1
        if (gamepad1.back && !lastBack) selectedParam = 2
        if (gamepad1.a && !lastA) selectedParam = 3
        lastX = gamepad1.x
        lastY = gamepad1.y
        lastBack = gamepad1.back
        lastA = gamepad1.a

        // 'Start' Button toggles spin-up (Moved from 'A' to free it for 'F')
        val startPressed = gamepad1.start
        if (startPressed && !lastStart) {
            flywheelsSpinning = !flywheelsSpinning
        }
        lastStart = startPressed

        // Target Velocity tuning via D-Pad Left/Right (+/- 50)
        if (gamepad1.dpad_right && !lastDpadRight) {
            LauncherConfig.TARGET_VELOCITY += 50.0
            applyPIDF()
        }
        if (gamepad1.dpad_left && !lastDpadLeft) {
            LauncherConfig.TARGET_VELOCITY = (LauncherConfig.TARGET_VELOCITY - 50.0).coerceAtLeast(200.0)
            applyPIDF()
        }
        lastDpadRight = gamepad1.dpad_right
        lastDpadLeft = gamepad1.dpad_left

        // Step size index via Bumpers
        if (gamepad1.right_bumper && !lastRightBumper) {
            currentStepIndex = (currentStepIndex + 1).coerceAtMost(stepSizes.size - 1)
        }
        if (gamepad1.left_bumper && !lastLeftBumper) {
            currentStepIndex = (currentStepIndex - 1).coerceAtLeast(0)
        }
        lastRightBumper = gamepad1.right_bumper
        lastLeftBumper = gamepad1.left_bumper

        // Parameter increment/decrement via D-Pad Up/Down
        val step = stepSizes[currentStepIndex]

        if (gamepad1.dpad_up && !lastDpadUp) {
            when (selectedParam) {
                0 -> LauncherConfig.P += step
                1 -> LauncherConfig.I += step
                2 -> LauncherConfig.D += step
                3 -> LauncherConfig.F += step
            }
            applyPIDF()
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            when (selectedParam) {
                0 -> LauncherConfig.P = (LauncherConfig.P - step).coerceAtLeast(0.0)
                1 -> LauncherConfig.I = (LauncherConfig.I - step).coerceAtLeast(0.0)
                2 -> LauncherConfig.D = (LauncherConfig.D - step).coerceAtLeast(0.0)
                3 -> LauncherConfig.F = (LauncherConfig.F - step).coerceAtLeast(0.0)
            }
            applyPIDF()
        }
        lastDpadUp = gamepad1.dpad_up
        lastDpadDown = gamepad1.dpad_down
    }
}
