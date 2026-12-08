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

    // Selected parameter for Gamepad adjustment:
    // 0=P, 1=I, 2=D, 3=F, 4=Nectar Vel (Right), 5=Pollen Vel (Left), 6=Both Vel
    private var selectedParam = 4
    private val paramNames = arrayOf("P", "I", "D", "F", "Nectar Vel (Right)", "Pollen Vel (Left)", "Both Vel")

    // Master step sizes for PIDF & Velocity adjustment (0.01 up to 200.0 ticks/sec)
    private val stepSizes = arrayOf(0.01, 0.05, 0.1, 0.5, 1.0, 5.0, 10.0, 25.0, 50.0, 100.0, 200.0)
    private var currentStepIndex = 8 // Defaults to 50.0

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
    private var isNectarLatched = false
    private var isPollenLatched = false
    private var lastSyncedMasterTarget = LauncherConfig.TARGET_VELOCITY

    override fun runOpMode() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initIntakeAndLauncher(hardwareMap)
        robot.initLimelight(hardwareMap)
        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)

        // Set initial rest servo positions (Right = Nectar, Left = Pollen)
        robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
        robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION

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

            // If legacy master TARGET_VELOCITY was edited in Dashboard, sync both independent targets
            if (LauncherConfig.TARGET_VELOCITY != lastSyncedMasterTarget) {
                LauncherConfig.NECTAR_TARGET_VELOCITY = LauncherConfig.TARGET_VELOCITY
                LauncherConfig.POLLEN_TARGET_VELOCITY = LauncherConfig.TARGET_VELOCITY
                lastSyncedMasterTarget = LauncherConfig.TARGET_VELOCITY
            }

            // Dual independent launcher motor velocity commands (Right = Nectar, Left = Pollen)
            val nectarTarget = if (flywheelsSpinning) LauncherConfig.NECTAR_TARGET_VELOCITY else 0.0
            val pollenTarget = if (flywheelsSpinning) LauncherConfig.POLLEN_TARGET_VELOCITY else 0.0
            robot.nectarLauncher?.velocity = nectarTarget
            robot.pollenLauncher?.velocity = pollenTarget

            // Velocity feedback per side
            val nectarVel = robot.nectarLauncher?.velocity ?: 0.0
            val pollenVel = robot.pollenLauncher?.velocity ?: 0.0
            val nectarError = LauncherConfig.NECTAR_TARGET_VELOCITY - nectarVel
            val pollenError = LauncherConfig.POLLEN_TARGET_VELOCITY - pollenVel

            // Single shoot button (Right Trigger) with per-side speed-gated latches (stays open until RT released)
            val shootTriggerPressed = gamepad1.right_trigger > 0.1f
            val nectarAtSpeed = flywheelsSpinning && robot.nectarLauncher != null &&
                nectarVel >= (nectarTarget - IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS)
            val pollenAtSpeed = flywheelsSpinning && robot.pollenLauncher != null &&
                pollenVel >= (pollenTarget - IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS)

            if (shootTriggerPressed && flywheelsSpinning) {
                if (nectarAtSpeed) isNectarLatched = true
                if (pollenAtSpeed) isPollenLatched = true
            } else {
                isNectarLatched = false
                isPollenLatched = false
            }

            val rightServoPos = if (isNectarLatched) LauncherConfig.SERVO_LAUNCH_POS else LauncherConfig.SERVO_REST_POS
            val leftServoPos = if (isPollenLatched) IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION else IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION

            robot.nectarLauncherServo?.position = rightServoPos
            robot.pollenLauncherServo?.position = leftServoPos

            // Intake control via 'B' button (uses SHOOTING_INTAKE_POWER while shooting, 100% default)
            val isShootingNow = shootTriggerPressed || isNectarLatched || isPollenLatched
            val activeIntakeMag = if (isShootingNow) {
                LauncherConfig.SHOOTING_INTAKE_POWER.coerceIn(0.0, 1.0)
            } else {
                LauncherConfig.INTAKE_FORWARD_POWER.coerceIn(0.0, 1.0)
            }
            val intakePower = if (gamepad1.b) -activeIntakeMag else 0.0
            robot.intake?.power = intakePower
            robot.intake2?.power = -intakePower

            // Sync distance & tip-height parameters from LauncherConfig (FTC Dashboard)
            syncScalingConfigFromDashboard()

            // Projected speed based on horizontal floor distance + Hive tip-height boost
            val horizDist = aprilTag?.horizontalDistanceInches ?: 0.0
            val slantDist = aprilTag?.distanceInches ?: 0.0
            val tagHeight = aprilTag?.avgTagHeightInches
            val tipBoost = IntakeLauncherSubsystem.computeTipHeightVelocityBoost(tagHeight)
            val distArg = if (horizDist > 0.0) horizDist else 0.0
            val projectedNectarVel = IntakeLauncherSubsystem.getDistanceScaledVelocity(LauncherConfig.NECTAR_TARGET_VELOCITY, distArg, tagHeight)
            val projectedPollenVel = IntakeLauncherSubsystem.getDistanceScaledVelocity(LauncherConfig.POLLEN_TARGET_VELOCITY, distArg, tagHeight)

            // Read hardware PIDF to confirm what the hub is actually running
            val hwPIDF = robot.nectarLauncher?.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER)
                ?: robot.pollenLauncher?.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER)

            // Send packet to FTC Dashboard graph
            val packet = TelemetryPacket()
            packet.put("Target Vel", nectarTarget)
            packet.put("Launcher Vel", nectarVel)
            packet.put("Nectar (Right) Target", nectarTarget)
            packet.put("Nectar (Right) Vel", nectarVel)
            packet.put("Nectar (Right) Error", if (flywheelsSpinning) nectarError else 0.0)
            packet.put("Pollen (Left) Target", pollenTarget)
            packet.put("Pollen (Left) Vel", pollenVel)
            packet.put("Pollen (Left) Error", if (flywheelsSpinning) pollenError else 0.0)
            packet.put("Error", if (flywheelsSpinning) nectarError else 0.0)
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
                packet.put("Projected Vel (Scaled)", projectedNectarVel)
                packet.put("Projected Pollen Vel (Scaled)", projectedPollenVel)
            }
            FtcDashboard.getInstance().sendTelemetryPacket(packet)

            // Driver Station telemetry
            val stateStr = if (flywheelsSpinning) {
                String.format(Locale.US, "SPINNING (N:%.0f | P:%.0f)", LauncherConfig.NECTAR_TARGET_VELOCITY, LauncherConfig.POLLEN_TARGET_VELOCITY)
            } else {
                "STOPPED"
            }
            telemetry.addData("1. State", stateStr)
            telemetry.addData("2a. Nectar (Right)", "%.1f ticks/s (Err: %+.1f | Servo: %s)", nectarVel, nectarError, if (isNectarLatched) "OPEN" else "REST")
            telemetry.addData("2b. Pollen (Left)", "%.1f ticks/s (Err: %+.1f | Servo: %s)", pollenVel, pollenError, if (isPollenLatched) "OPEN" else "REST")

            if (aprilTag != null && aprilTag.isValid) {
                val tagStr = if (aprilTag.id >= 0) "#${aprilTag.id}" else "Lock"
                val heightStr = tagHeight?.let { String.format(Locale.US, "%.1f\"", it) } ?: "N/A"
                telemetry.addData(
                    "3. AprilTag",
                    "%s | Horiz: %.1f\" (3D: %.1f\") | H: %s (Tip: %+.0f) | N:%.0f P:%.0f",
                    tagStr, horizDist, slantDist, heightStr, tipBoost, projectedNectarVel, projectedPollenVel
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
            telemetry.addData("Selected Param", "${paramNames[selectedParam]} | Step: %.2f (D-Pad L/R: Param, Bumpers: Step, D-Pad U/D: +/-)", stepSizes[currentStepIndex])
            telemetry.addData("Controls", "START: Spin | RT: Shoot Both (Speed-Latched) | B: Intake | X/Y/Back/A: P/I/D/F")
            telemetry.update()

            sleep(10)
        }

        robot.nectarLauncher?.velocity = 0.0
        robot.pollenLauncher?.velocity = 0.0
        robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
        robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
        robot.intake?.power = 0.0
        robot.intake2?.power = 0.0
    }

    private fun applyPIDF(force: Boolean = false) {
        if (!force && LauncherConfig.P == lastP && LauncherConfig.I == lastI && LauncherConfig.D == lastD && LauncherConfig.F == lastF) return

        val pidf = PIDFCoefficients(LauncherConfig.P, LauncherConfig.I, LauncherConfig.D, LauncherConfig.F)
        robot.nectarLauncher?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf)
        robot.pollenLauncher?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf)

        lastP = LauncherConfig.P
        lastI = LauncherConfig.I
        lastD = LauncherConfig.D
        lastF = LauncherConfig.F

        // Keep companion object in IntakeLauncherSubsystem & per-side LauncherConfig synced
        LauncherConfig.NECTAR_P = LauncherConfig.P
        LauncherConfig.NECTAR_I = LauncherConfig.I
        LauncherConfig.NECTAR_D = LauncherConfig.D
        LauncherConfig.NECTAR_F = LauncherConfig.F
        LauncherConfig.POLLEN_P = LauncherConfig.P
        LauncherConfig.POLLEN_I = LauncherConfig.I
        LauncherConfig.POLLEN_D = LauncherConfig.D
        LauncherConfig.POLLEN_F = LauncherConfig.F
        IntakeLauncherSubsystem.LAUNCHER_P = LauncherConfig.P
        IntakeLauncherSubsystem.LAUNCHER_I = LauncherConfig.I
        IntakeLauncherSubsystem.LAUNCHER_D = LauncherConfig.D
        IntakeLauncherSubsystem.LAUNCHER_F = LauncherConfig.F
        IntakeLauncherSubsystem.NECTAR_P = LauncherConfig.P
        IntakeLauncherSubsystem.NECTAR_I = LauncherConfig.I
        IntakeLauncherSubsystem.NECTAR_D = LauncherConfig.D
        IntakeLauncherSubsystem.NECTAR_F = LauncherConfig.F
        IntakeLauncherSubsystem.POLLEN_P = LauncherConfig.P
        IntakeLauncherSubsystem.POLLEN_I = LauncherConfig.I
        IntakeLauncherSubsystem.POLLEN_D = LauncherConfig.D
        IntakeLauncherSubsystem.POLLEN_F = LauncherConfig.F
        IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = LauncherConfig.NECTAR_TARGET_VELOCITY
        IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = LauncherConfig.POLLEN_TARGET_VELOCITY
        syncScalingConfigFromDashboard()
    }

    private fun syncScalingConfigFromDashboard() {
        IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY = LauncherConfig.NECTAR_TARGET_VELOCITY
        IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY = LauncherConfig.POLLEN_TARGET_VELOCITY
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

        // Cycle active parameter (P, I, D, F, Nectar Vel, Pollen Vel, Both Vel) via D-Pad Left/Right
        if (gamepad1.dpad_right && !lastDpadRight) {
            selectedParam = (selectedParam + 1) % paramNames.size
        }
        if (gamepad1.dpad_left && !lastDpadLeft) {
            selectedParam = (selectedParam - 1 + paramNames.size) % paramNames.size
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

        // Parameter increment/decrement via D-Pad Up/Down using selectable step size
        val step = stepSizes[currentStepIndex]

        if (gamepad1.dpad_up && !lastDpadUp) {
            when (selectedParam) {
                0 -> LauncherConfig.P += step
                1 -> LauncherConfig.I += step
                2 -> LauncherConfig.D += step
                3 -> LauncherConfig.F += step
                4 -> LauncherConfig.NECTAR_TARGET_VELOCITY = (LauncherConfig.NECTAR_TARGET_VELOCITY + step).coerceIn(200.0, 2400.0)
                5 -> LauncherConfig.POLLEN_TARGET_VELOCITY = (LauncherConfig.POLLEN_TARGET_VELOCITY + step).coerceIn(200.0, 2400.0)
                6 -> {
                    LauncherConfig.NECTAR_TARGET_VELOCITY = (LauncherConfig.NECTAR_TARGET_VELOCITY + step).coerceIn(200.0, 2400.0)
                    LauncherConfig.POLLEN_TARGET_VELOCITY = (LauncherConfig.POLLEN_TARGET_VELOCITY + step).coerceIn(200.0, 2400.0)
                    LauncherConfig.TARGET_VELOCITY = LauncherConfig.NECTAR_TARGET_VELOCITY
                    lastSyncedMasterTarget = LauncherConfig.TARGET_VELOCITY
                }
            }
            applyPIDF(force = true)
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            when (selectedParam) {
                0 -> LauncherConfig.P = (LauncherConfig.P - step).coerceAtLeast(0.0)
                1 -> LauncherConfig.I = (LauncherConfig.I - step).coerceAtLeast(0.0)
                2 -> LauncherConfig.D = (LauncherConfig.D - step).coerceAtLeast(0.0)
                3 -> LauncherConfig.F = (LauncherConfig.F - step).coerceAtLeast(0.0)
                4 -> LauncherConfig.NECTAR_TARGET_VELOCITY = (LauncherConfig.NECTAR_TARGET_VELOCITY - step).coerceAtLeast(200.0)
                5 -> LauncherConfig.POLLEN_TARGET_VELOCITY = (LauncherConfig.POLLEN_TARGET_VELOCITY - step).coerceAtLeast(200.0)
                6 -> {
                    LauncherConfig.NECTAR_TARGET_VELOCITY = (LauncherConfig.NECTAR_TARGET_VELOCITY - step).coerceAtLeast(200.0)
                    LauncherConfig.POLLEN_TARGET_VELOCITY = (LauncherConfig.POLLEN_TARGET_VELOCITY - step).coerceAtLeast(200.0)
                    LauncherConfig.TARGET_VELOCITY = LauncherConfig.NECTAR_TARGET_VELOCITY
                    lastSyncedMasterTarget = LauncherConfig.TARGET_VELOCITY
                }
            }
            applyPIDF(force = true)
        }
        lastDpadUp = gamepad1.dpad_up
        lastDpadDown = gamepad1.dpad_down
    }
}
