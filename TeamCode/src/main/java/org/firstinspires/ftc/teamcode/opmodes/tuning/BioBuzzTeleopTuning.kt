package org.firstinspires.ftc.teamcode.opmodes.tuning

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.VoltageSensor
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.auto.PedroAlgorithm
import org.firstinspires.ftc.teamcode.auto.PedroConstants
import org.firstinspires.ftc.teamcode.nextftc.NextOpMode
import org.firstinspires.ftc.teamcode.subsystems.DriverControls
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPidfAutoTuner
import org.firstinspires.ftc.teamcode.subsystems.FlywheelPidfAutoTuner.MotorSelection
import org.firstinspires.ftc.teamcode.subsystems.IntakeLauncherSubsystem
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem
import org.firstinspires.ftc.teamcode.subsystems.RobotFlightLogger
import org.firstinspires.ftc.teamcode.subsystems.RobotHardware
import org.firstinspires.ftc.teamcode.subsystems.TelemetrySubsystem
import org.firstinspires.ftc.teamcode.vision.BallApexAutoTuner
import org.firstinspires.ftc.teamcode.vision.LimelightAimingSubsystem
import java.util.Locale
import java.util.OptionalDouble
import kotlin.math.abs

/**
 * Unified TeleOp Tuning OpMode (2-Controller Split: Gamepad 1 = Driving, Gamepad 2 = Tuning):
 * - **Gamepad 1 (Driver)**: Mecanum driving (`Left/Right Sticks`), AprilTag + Pinpoint Gyro Auto-Aim (`LT`),
 *   and Odometry Reset (`Back`). No tuning bindings on Gamepad 1 so driving never alters tuning values.
 * - **Gamepad 2 (Tuner)**:
 *     - Launcher & Intake test controls: Spin-Up (`A`), per-side speed-gated latched Shoot (`RT`),
 *       Intake Forward (`RB`), Intake Reverse/Unjam (`LB`).
 *     - Selectable **Tuning Mode** (`GP2 Start`): `SPEED` -> `LAUNCHER PIDF` -> `AUTO-AIM`.
 *     - Selectable **Target Motor** (`GP2 X`): `BOTH (Nectar R + Pollen L)` -> `NECTAR (Right)` -> `POLLEN (Left)`.
 *     - Dynamic **Step Size** (`GP2 Y` = Increase, `GP2 B` = Decrease):
 *         - `SPEED`: `[1, 5, 10, 25, 50, 100, 200]` ticks/sec
 *         - `LAUNCHER PIDF`: `[0.01, 0.05, 0.1, 0.5, 1.0, 5.0, 10.0, 25.0]`
 *         - `AUTO-AIM`: `[0.0001, 0.0005, 0.001, 0.005, 0.01, 0.05, 0.1, 0.5]`
 *     - **Parameter / Value Adjust** (`GP2 D-Pad`): `Left/Right` selects parameter, `Up/Down` adjusts by `±Step`.
 *     - **Automated Flywheel PIDF Auto-Tuner** (`GP2 R3` or `GP2 Back + Y`, abort with `GP2 B`).
 *     - **Manual Flash Save** (`GP2 L3` or `GP2 Back + X`): persists speeds & PIDFs to JSON.
 */
@TeleOp(name = "Teleop Tuning", group = "Tuning")
class BioBuzzTeleopTuning : NextOpMode() {

    enum class TuningMode(val label: String) {
        SPEED("SPEED (Velocity)"),
        BALL_APEX("BALL-APEX AUTO-VEL"),
        LAUNCHER_PIDF("LAUNCHER PIDF"),
        AUTO_AIM("AUTO-AIM");

        fun next(): TuningMode = when (this) {
            SPEED -> BALL_APEX
            BALL_APEX -> LAUNCHER_PIDF
            LAUNCHER_PIDF -> AUTO_AIM
            AUTO_AIM -> SPEED
        }
    }

    enum class PidfParam(val label: String) {
        P("P"),
        I("I"),
        D("D"),
        F("F");

        fun next(): PidfParam = values()[(ordinal + 1) % values().size]
        fun prev(): PidfParam = values()[(ordinal - 1 + values().size) % values().size]
    }

    enum class AutoAimParam(val label: String) {
        KP_VEL("AIM_KP_VEL (deg/s per deg)"),
        KV_TURN("AIM_KV_TURN (pwr per deg/s)"),
        KD_RATE("AIM_KD_RATE (rate fb)"),
        KF_KS("KF / kS (static friction)"),
        MAX_TURN("MAX_TURN_POWER"),
        AIM_OFFSET("STATIC_AIM_OFFSET_DEG");

        fun next(): AutoAimParam = values()[(ordinal + 1) % values().size]
        fun prev(): AutoAimParam = values()[(ordinal - 1 + values().size) % values().size]
    }

    companion object {
        val AUTO_AIM_TUNING_STEPS = doubleArrayOf(0.0001, 0.0005, 0.001, 0.005, 0.01, 0.05, 0.1, 0.5)
        const val DEFAULT_AUTO_AIM_STEP_INDEX = 4 // 0.01 default
    }

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: Mecanum
    private lateinit var follower: Follower
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var odometry: OdometrySubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var controls: DriverControls
    private var voltageSensor: VoltageSensor? = null
    private var flightLogger: RobotFlightLogger? = null

    private val autoTuner = FlywheelPidfAutoTuner()
    private val ballApexTuner = BallApexAutoTuner()
    private var tuningMode: TuningMode = TuningMode.SPEED
    private var targetMotor: MotorSelection = MotorSelection.BOTH
    private var selectedPidfParam: PidfParam = PidfParam.P
    private var selectedAutoAimParam: AutoAimParam = AutoAimParam.KP_VEL
    private var autoAimStepIndex: Int = DEFAULT_AUTO_AIM_STEP_INDEX

    private var tuningStatusMessage = "Ready (GP2 R3 or Back+Y: Auto-Tune PIDF | GP2 L3 or Back+X: Save JSON)"
    private var lastTelemetryMs = 0L

    private val fieldCentric = false

    override fun onInit() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
        robot.initIntakeAndLauncher(hardwareMap)
        robot.initLimelight(hardwareMap)
        robot.initPinpoint(hardwareMap)
        voltageSensor = try {
            hardwareMap.voltageSensor.firstOrNull()
        } catch (_: Throwable) {
            null
        }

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
        flightLogger = RobotFlightLogger("TeleopTuning")

        odometry.resetPosition(0.0, 0.0, 0.0)
        follower.setPose(Pose(0.0, 0.0, 0.0))

        bindTuningControls()
        loadApexPoints()

        telemetry.addData("Status", "TeleOp Tuning Initialized (GP1: Driving | GP2: Tuning)")
        telemetry.addData("GP1 (Driver)", "Sticks: Drive/Turn | LT: Auto-Aim | Back: Reset Odometry")
        telemetry.addData("GP2 Mode / Motor", "START: Mode (SPEED/APEX/PIDF/AIM) | X: Motor (BOTH/NECTAR/POLLEN)")
        telemetry.addData("GP2 Adjust / Step", "D-Pad L/R: Param | D-Pad U/D: +/- | Y/B: Step Size +/-")
        telemetry.addData("GP2 Ball-Apex Vel", "Back+A (any mode) or R3 in APEX mode (Pipe 1=Pollen, Pipe 2=Nectar) | B: Abort")
        telemetry.addData("GP2 PIDF Auto-Tune", "R3 or Back+Y (in SPEED/PIDF/AIM) | B: Abort")
        telemetry.addData("GP2 Save Flash", "L3 or Back+X -> ${IntakeLauncherSubsystem.TUNING_JSON_PATH}")
        telemetry.update()
    }

    private fun bindTuningControls() {
        // --- GAMEPAD 1: Driving-Only Discrete Binding (Odometry Reset) ---
        driver1.back.onPress {
            odometry.resetPosition(0.0, 0.0, 0.0)
            follower.setPose(Pose(0.0, 0.0, 0.0))
            controls.resetAimTracker()
            tuningStatusMessage = "Odometry reset to (0, 0, 0°) by Driver 1"
        }

        // --- GAMEPAD 2: Dedicated Tuning Controls ---

        // GP2 START (when neither A nor B is held for DS gamepad assignment): cycle Tuning Mode
        driver2.start.onPress {
            if (!driver2.gamepad.a && !driver2.gamepad.b && !driver1.gamepad.start) {
                tuningMode = tuningMode.next()
                tuningStatusMessage = "Mode -> ${tuningMode.label}"
            }
        }

        // GP2 X: Back+X saves tuning to JSON; standalone X cycles Target Motor (BOTH -> NECTAR -> POLLEN)
        driver2.x.onPress {
            if (driver2.gamepad.back) {
                saveCurrentTuningToFlash()
            } else if (!autoTuner.isRunning && !ballApexTuner.isRunning) {
                targetMotor = targetMotor.next()
                tuningStatusMessage = "Target Motor -> ${targetMotor.label}"
            }
        }

        // GP2 Back + A: Start / resume Ball-Apex Velocity Auto-Tuner from any mode
        // GP2 A (while the tuner waits for a label): mark last shot MADE
        driver2.a.onPress {
            if (labelApexShot(BallApexAutoTuner.HumanLabel.MADE)) return@onPress
            if (driver2.gamepad.back && !driver2.gamepad.start) {
                triggerBallApexAutoTune()
            }
        }

        // GP2 Left Stick Click (L3): Save current speeds & PIDFs to JSON
        driver2.leftStickButton.onPress { saveCurrentTuningToFlash() }

        // GP2 Right Stick Click (R3): Start Ball-Apex Vel Auto-Tuner in BALL_APEX mode, otherwise Flywheel PIDF Auto-Tuner
        driver2.rightStickButton.onPress {
            if (tuningMode == TuningMode.BALL_APEX) {
                triggerBallApexAutoTune()
            } else {
                triggerAutoTune()
            }
        }

        // GP2 Y: Back+Y triggers active Auto-Tune; standalone Y increases active step size
        driver2.y.onPress {
            if (driver2.gamepad.back) {
                if (tuningMode == TuningMode.BALL_APEX) {
                    triggerBallApexAutoTune()
                } else {
                    triggerAutoTune()
                }
            } else if (!autoTuner.isRunning && !ballApexTuner.isRunning) {
                increaseActiveStep()
            }
        }

        // GP2 B: Immediately aborts any active Auto-Tuner; Back+B clears Ball-Apex distance points; otherwise decreases step
        driver2.b.onPress {
            if (ballApexTuner.isRunning) {
                abortBallApexAutoTune("Aborted via GP2 B")
            } else if (autoTuner.isRunning) {
                abortAutoTune("Aborted via GP2 B")
            } else if (driver2.gamepad.back) {
                clearApexPoints()
            } else {
                decreaseActiveStep()
            }
        }

        // GP2 D-Pad: label the last Ball-Apex shot when the tuner is waiting (Up=LONG, Down=SHORT, Left=no ball);
        // otherwise select parameter (L/R) and adjust value (U/D)
        driver2.dpadRight.onPress { handleDpadHorizontal(forward = true) }
        driver2.dpadLeft.onPress {
            if (!labelApexShot(BallApexAutoTuner.HumanLabel.NO_BALL)) handleDpadHorizontal(forward = false)
        }
        driver2.dpadUp.onPress {
            if (!labelApexShot(BallApexAutoTuner.HumanLabel.LONG)) handleDpadVertical(sign = +1.0)
        }
        driver2.dpadDown.onPress {
            if (!labelApexShot(BallApexAutoTuner.HumanLabel.SHORT)) handleDpadVertical(sign = -1.0)
        }
    }

    /** Applies Driver 2's shot call if the Ball-Apex tuner is waiting for one. Returns true if consumed. */
    private fun labelApexShot(label: BallApexAutoTuner.HumanLabel): Boolean {
        if (!ballApexTuner.isAwaitingLabel) return false
        val vel = ballApexTuner.candidateVelocityTicksPerSec
        val cmd = ballApexTuner.applyHumanLabel(label, runtime) ?: return false
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = "APEX_HUMAN_LABEL",
                event = String.format(Locale.US, "HUMAN_LABEL:%s:vel=%.0f:next=%.0f", label.name, vel, ballApexTuner.candidateVelocityTicksPerSec),
                targetVelTicksPerSec = vel,
                pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity
            )
        )
        applyBallApexCommand(cmd)
        return true
    }

    private fun activeStepValue(): Double = when (tuningMode) {
        TuningMode.SPEED, TuningMode.BALL_APEX -> intakeLauncher.tuningVelocityStepTicks
        TuningMode.LAUNCHER_PIDF -> intakeLauncher.tuningPidfStep
        TuningMode.AUTO_AIM -> AUTO_AIM_TUNING_STEPS[autoAimStepIndex]
    }

    private fun increaseActiveStep() {
        when (tuningMode) {
            TuningMode.SPEED, TuningMode.BALL_APEX -> intakeLauncher.increaseVelocityTuningStep()
            TuningMode.LAUNCHER_PIDF -> intakeLauncher.increasePidfTuningStep()
            TuningMode.AUTO_AIM -> autoAimStepIndex = (autoAimStepIndex + 1).coerceAtMost(AUTO_AIM_TUNING_STEPS.lastIndex)
        }
    }

    private fun decreaseActiveStep() {
        when (tuningMode) {
            TuningMode.SPEED, TuningMode.BALL_APEX -> intakeLauncher.decreaseVelocityTuningStep()
            TuningMode.LAUNCHER_PIDF -> intakeLauncher.decreasePidfTuningStep()
            TuningMode.AUTO_AIM -> autoAimStepIndex = (autoAimStepIndex - 1).coerceAtLeast(0)
        }
    }

    private fun handleDpadHorizontal(forward: Boolean) {
        if (autoTuner.isRunning || ballApexTuner.isRunning) return
        when (tuningMode) {
            TuningMode.SPEED, TuningMode.BALL_APEX -> {
                targetMotor = if (forward) targetMotor.next() else when (targetMotor) {
                    MotorSelection.BOTH -> MotorSelection.POLLEN
                    MotorSelection.NECTAR -> MotorSelection.BOTH
                    MotorSelection.POLLEN -> MotorSelection.NECTAR
                }
                tuningStatusMessage = "Target Motor -> ${targetMotor.label}"
            }
            TuningMode.LAUNCHER_PIDF -> {
                selectedPidfParam = if (forward) selectedPidfParam.next() else selectedPidfParam.prev()
            }
            TuningMode.AUTO_AIM -> {
                selectedAutoAimParam = if (forward) selectedAutoAimParam.next() else selectedAutoAimParam.prev()
            }
        }
    }

    private fun handleDpadVertical(sign: Double) {
        if (autoTuner.isRunning || ballApexTuner.isRunning) return
        val delta = sign * activeStepValue()
        when (tuningMode) {
            TuningMode.SPEED, TuningMode.BALL_APEX -> {
                when (targetMotor) {
                    MotorSelection.BOTH -> intakeLauncher.adjustVelocity(delta)
                    MotorSelection.NECTAR -> intakeLauncher.adjustNectarLauncherVelocity(delta)
                    MotorSelection.POLLEN -> intakeLauncher.adjustPollenLauncherVelocity(delta)
                }
            }
            TuningMode.LAUNCHER_PIDF -> adjustSelectedPidf(delta)
            TuningMode.AUTO_AIM -> adjustSelectedAutoAim(delta)
        }
    }

    private fun adjustSelectedPidf(delta: Double) {
        if (targetMotor.includesNectar) {
            val p = if (selectedPidfParam == PidfParam.P) (IntakeLauncherSubsystem.NECTAR_P + delta).coerceAtLeast(0.0) else IntakeLauncherSubsystem.NECTAR_P
            val i = if (selectedPidfParam == PidfParam.I) (IntakeLauncherSubsystem.NECTAR_I + delta).coerceAtLeast(0.0) else IntakeLauncherSubsystem.NECTAR_I
            val d = if (selectedPidfParam == PidfParam.D) (IntakeLauncherSubsystem.NECTAR_D + delta).coerceAtLeast(0.0) else IntakeLauncherSubsystem.NECTAR_D
            val f = if (selectedPidfParam == PidfParam.F) (IntakeLauncherSubsystem.NECTAR_F + delta).coerceAtLeast(0.0) else IntakeLauncherSubsystem.NECTAR_F
            intakeLauncher.setNectarPIDF(p, i, d, f)
        }
        if (targetMotor.includesPollen) {
            val p = if (selectedPidfParam == PidfParam.P) (IntakeLauncherSubsystem.POLLEN_P + delta).coerceAtLeast(0.0) else IntakeLauncherSubsystem.POLLEN_P
            val i = if (selectedPidfParam == PidfParam.I) (IntakeLauncherSubsystem.POLLEN_I + delta).coerceAtLeast(0.0) else IntakeLauncherSubsystem.POLLEN_I
            val d = if (selectedPidfParam == PidfParam.D) (IntakeLauncherSubsystem.POLLEN_D + delta).coerceAtLeast(0.0) else IntakeLauncherSubsystem.POLLEN_D
            val f = if (selectedPidfParam == PidfParam.F) (IntakeLauncherSubsystem.POLLEN_F + delta).coerceAtLeast(0.0) else IntakeLauncherSubsystem.POLLEN_F
            intakeLauncher.setPollenPIDF(p, i, d, f)
        }
    }

    private fun adjustSelectedAutoAim(delta: Double) {
        when (selectedAutoAimParam) {
            AutoAimParam.KP_VEL -> DriverControls.AIM_KP_VEL = (DriverControls.AIM_KP_VEL + delta).coerceIn(0.2, 25.0)
            AutoAimParam.KV_TURN -> DriverControls.AIM_KV_TURN = (DriverControls.AIM_KV_TURN + delta).coerceIn(0.0, 0.05)
            AutoAimParam.KD_RATE -> DriverControls.AIM_KD_RATE = (DriverControls.AIM_KD_RATE + delta).coerceIn(0.0, 0.05)
            AutoAimParam.KF_KS -> DriverControls.KF = (DriverControls.KF + delta).coerceIn(0.0, 0.45)
            AutoAimParam.MAX_TURN -> DriverControls.MAX_TURN_POWER = (DriverControls.MAX_TURN_POWER + delta).coerceIn(0.15, 1.0)
            AutoAimParam.AIM_OFFSET -> DriverControls.STATIC_AIM_OFFSET_DEGREES =
                (DriverControls.STATIC_AIM_OFFSET_DEGREES + delta).coerceIn(-25.0, 25.0)
        }
    }

    private fun triggerAutoTune() {
        if (autoTuner.isRunning || ballApexTuner.isRunning) return
        // Single canonical encoder on the shared flywheel shaft (Pollen motor)
        val pVel = robot.pollenLauncher?.velocity ?: 0.0
        autoTuner.start(
            motorSelection = FlywheelPidfAutoTuner.MotorSelection.POLLEN,
            nowSec = runtime,
            currentNectarVel = pVel,
            currentPollenVel = pVel,
            desiredNectarTargetVel = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
            desiredPollenTargetVel = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
        )
        tuningStatusMessage = autoTuner.statusMessage
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = "AUTOTUNE_START",
                event = "PIDF_AUTOTUNE_START:POLLEN_SHARED",
                nectarVelTicksPerSec = pVel,
                pollenVelTicksPerSec = pVel
            )
        )
    }

    private fun abortAutoTune(reason: String) {
        val cmd = autoTuner.abort(reason)
        autoTuner.applyToHardware(robot, intakeLauncher, cmd)
        tuningStatusMessage = cmd.statusMessage
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = "AUTOTUNE_ABORT",
                event = "PIDF_AUTOTUNE_ABORT:$reason",
                nectarVelTicksPerSec = intakeLauncher.measuredNectarVelocity,
                pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity
            )
        )
    }

    private fun selectedApexChannel(): BallApexAutoTuner.BarrelChannel =
        if (targetMotor == MotorSelection.NECTAR) {
            BallApexAutoTuner.BarrelChannel.NECTAR_RIGHT
        } else {
            BallApexAutoTuner.BarrelChannel.POLLEN_LEFT
        }

    private fun triggerBallApexAutoTune() {
        if (autoTuner.isRunning || ballApexTuner.isRunning) return
        val channel = selectedApexChannel()
        val liveTag = aimingSubsystem.getBestAprilTag(ignoreUpsideDown = true)
        val liveDist = liveTag?.horizontalDistanceInches?.takeIf { it > 0.0 }
            ?: aimingSubsystem.latestHorizontalDistanceInches
            ?: IntakeLauncherSubsystem.BASE_DISTANCE_INCHES
        val startVel = if (ballApexTuner.phase == BallApexAutoTuner.Phase.PAUSED_NO_BALL &&
            ballApexTuner.barrelChannel == channel
        ) {
            ballApexTuner.candidateVelocityTicksPerSec
        } else {
            IntakeLauncherSubsystem.getDistanceScaledVelocity(
                IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
                liveDist,
                liveTag?.avgTagHeightInches
            )
        }
        aimingSubsystem.restoreAprilTagPipeline()
        ballApexTuner.start(
            channel = channel,
            nowSec = runtime,
            initialVelocityTicksPerSec = startVel
        )
        tuningStatusMessage = ballApexTuner.statusMessage
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = "APEX_AUTOTUNE_START",
                event = "BALL_APEX_START:${channel.name}:pipe=${channel.pipelineIndex()}:vel=${String.format(Locale.US, "%.0f", startVel)}",
                targetVelTicksPerSec = startVel,
                nectarVelTicksPerSec = intakeLauncher.measuredNectarVelocity,
                pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity
            )
        )
    }

    private fun abortBallApexAutoTune(reason: String) {
        val cmd = ballApexTuner.abort(reason)
        applyBallApexCommand(cmd)
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = "APEX_AUTOTUNE_ABORT",
                event = "BALL_APEX_ABORT:$reason",
                nectarVelTicksPerSec = intakeLauncher.measuredNectarVelocity,
                pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity
            )
        )
    }

    private fun applyBallApexCommand(cmd: BallApexAutoTuner.StepCommand) {
        if (aimingSubsystem.requestedPipelineIndex != cmd.desiredPipelineIndex) {
            aimingSubsystem.switchToPipeline(cmd.desiredPipelineIndex)
        }
        if (cmd.flywheelTargetVelocity > 0.0) {
            intakeLauncher.driveSharedFlywheelVelocity(cmd.flywheelTargetVelocity)
        } else {
            intakeLauncher.stopFlywheels()
        }

        val leftPos = if (cmd.openLeftPollenServo) {
            IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION
        } else {
            IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
        }
        val rightPos = if (cmd.openRightNectarServo) {
            IntakeLauncherSubsystem.RIGHT_SERVO_LAUNCH_POSITION
        } else {
            IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
        }
        robot.pollenLauncherServo?.position = leftPos
        robot.nectarLauncherServo?.position = rightPos

        if (cmd.intakePowerMagnitude > 0.0) {
            intakeLauncher.runIntakeForward(cmd.intakePowerMagnitude)
        } else {
            intakeLauncher.stopIntake()
        }

        if (!cmd.isActive) {
            intakeLauncher.invalidateCommandCache()
        }

        tuningStatusMessage = cmd.statusMessage

        cmd.completedShotEvaluation?.let { ev ->
            flightLogger?.log(
                RobotFlightLogger.LogRow(
                    phaseOrStep = "BALL_APEX_SHOT",
                    event = String.format(
                        Locale.US,
                        "APEX_SHOT_%d:%s:estH=%.1f:errH=%+.1f:latErr=%+.2f:vel=%.0f:dip=%.0f:frames=%d:rawBlobFrames=%d:maxBlobs=%d:selFrames=%d:mask=%d:span=%.1f:shrink=%.2f:static=%b",
                        ev.shotNumber,
                        ev.outcome.name,
                        ev.estimatedEntryHeightInches,
                        ev.heightErrorFromSweetSpotInches,
                        ev.lateralErrorDeg,
                        ev.testedVelocityTicksPerSec,
                        ev.rpmDropTicksPerSec,
                        ev.validFrameCount,
                        ballApexTuner.shotRawBlobFrames,
                        ballApexTuner.shotMaxRawBlobs,
                        ballApexTuner.shotSelectedFrames,
                        ballApexTuner.staticMaskCount,
                        ev.trajectoryAngularSpanDeg,
                        ev.areaShrinkRatio,
                        ev.rejectedAsStaticClutter
                    ),
                    targetVelTicksPerSec = ev.testedVelocityTicksPerSec,
                    nectarVelTicksPerSec = intakeLauncher.measuredNectarVelocity,
                    pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity
                )
            )
        }

        cmd.convergedBaseVelocityAt56In?.let { solvedBaseAt56 ->
            val shotVel = cmd.convergedShotVelocity
            val shotDist = cmd.convergedHorizDistInches
            if (shotVel != null && shotDist != null && shotDist > 0.0) {
                addApexCalibrationPoint(shotDist, shotVel, ballApexTuner.barrelChannel)
            }
            val fit = fitApexCurve()
            val summary: String
            if (fit != null) {
                // >= 2 distances: apply the full fitted curve (base @ 56" + slope)
                intakeLauncher.adjustVelocity(fit.targetVelocityAtBase - IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY)
                IntakeLauncherSubsystem.VELOCITY_STEP_TICKS = fit.velocityStepPer10In.coerceIn(0.0, 150.0)
                summary = String.format(
                    Locale.US,
                    "CURVE FIT (%d pts): Base@56\"=%.0f, +%.1f/10\" (R²=%.2f)",
                    fit.sampleCount, fit.targetVelocityAtBase, fit.velocityStepPer10In, fit.rSquared
                )
            } else {
                // Single distance: shift base using the existing slope
                intakeLauncher.adjustVelocity(solvedBaseAt56 - IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY)
                summary = String.format(Locale.US, "1 pt: Base@56\"=%.0f (move to a new distance & tune again to fit slope)", solvedBaseAt56)
            }
            val saved = IntakeLauncherSubsystem.saveTuningToJson()
            tuningStatusMessage = "$summary ${if (saved) "[SAVED]" else "(save failed)"}"
            flightLogger?.log(
                RobotFlightLogger.LogRow(
                    phaseOrStep = "APEX_AUTOTUNE_DONE",
                    event = String.format(
                        Locale.US,
                        "BALL_APEX_CONVERGED:dist=%.1f:vel=%.0f:base56=%.1f:step10=%.1f:pts=%d:saved=%b",
                        shotDist ?: 0.0, shotVel ?: 0.0,
                        IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
                        IntakeLauncherSubsystem.VELOCITY_STEP_TICKS,
                        apexPoints.size, saved
                    ),
                    targetVelTicksPerSec = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
                    nectarVelTicksPerSec = intakeLauncher.measuredNectarVelocity,
                    pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity
                )
            )
        }
    }

    // ---------------- Multi-distance Ball-Apex calibration points ----------------

    data class ApexPoint(val distanceInches: Double, val velocity: Double, val channel: String)

    private val apexPoints = ArrayList<ApexPoint>()
    private val apexPointsFile = java.io.File("/sdcard/FIRST/biobuzz_apex_points.csv")

    /** Adds a converged point; replaces an existing point of the same barrel within 3" (re-tune at same spot). */
    private fun addApexCalibrationPoint(distanceInches: Double, velocity: Double, channel: BallApexAutoTuner.BarrelChannel) {
        apexPoints.removeAll { it.channel == channel.name && abs(it.distanceInches - distanceInches) < 3.0 }
        apexPoints.add(ApexPoint(distanceInches, velocity, channel.name))
        apexPoints.sortBy { it.distanceInches }
        saveApexPoints()
    }

    /** Shared flywheel shaft: fits ONE curve through all converged points (both barrels). */
    private fun fitApexCurve(): BioBuzzCalibrationTeleop.LinearVelocityFit? =
        BioBuzzCalibrationTeleop.fitLinearVelocityCurve(
            apexPoints.map {
                BioBuzzCalibrationTeleop.CalibrationSample(it.distanceInches, it.velocity, org.firstinspires.ftc.teamcode.vision.HiveCellState.TIPPED_UP)
            }
        )

    private fun saveApexPoints() {
        try {
            apexPointsFile.parentFile?.mkdirs()
            apexPointsFile.writeText(apexPoints.joinToString("\n") {
                String.format(Locale.US, "%.2f,%.1f,%s", it.distanceInches, it.velocity, it.channel)
            })
        } catch (_: Throwable) {
        }
    }

    private fun loadApexPoints() {
        apexPoints.clear()
        try {
            if (!apexPointsFile.isFile) return
            for (line in apexPointsFile.readLines()) {
                val p = line.split(",")
                if (p.size < 3) continue
                val d = p[0].trim().toDoubleOrNull() ?: continue
                val v = p[1].trim().toDoubleOrNull() ?: continue
                apexPoints.add(ApexPoint(d, v, p[2].trim()))
            }
            apexPoints.sortBy { it.distanceInches }
        } catch (_: Throwable) {
        }
    }

    private fun clearApexPoints() {
        apexPoints.clear()
        saveApexPoints()
        tuningStatusMessage = "Cleared all Ball-Apex distance points"
    }

    private fun saveCurrentTuningToFlash() {
        val ok = IntakeLauncherSubsystem.saveTuningToJson()
        tuningStatusMessage = if (ok) {
            String.format(
                Locale.US,
                "SAVED JSON (N:%.0f P=%.1f/F=%.2f | P:%.0f P=%.1f/F=%.2f)",
                IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
                IntakeLauncherSubsystem.NECTAR_P,
                IntakeLauncherSubsystem.NECTAR_F,
                IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
                IntakeLauncherSubsystem.POLLEN_P,
                IntakeLauncherSubsystem.POLLEN_F
            )
        } else {
            "JSON Save Failed (check Control Hub storage)"
        }
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = tuningMode.name,
                event = "TUNING_SAVED_JSON:$ok",
                targetVelTicksPerSec = IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
                nectarVelTicksPerSec = intakeLauncher.measuredNectarVelocity,
                pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity
            )
        )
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
        val batteryVolts = voltageSensor?.voltage

        if (!isCommandActive) {
            if (ballApexTuner.isRunning) {
                val manualDrive = controls.drivePowers
                if (abs(manualDrive.forward()) > 0.35 || abs(manualDrive.strafe()) > 0.35 || abs(manualDrive.turn()) > 0.35) {
                    abortBallApexAutoTune("Manual drive stick override")
                }
            }

            val forceApexAimLock = ballApexTuner.isRunning &&
                ballApexTuner.phase == BallApexAutoTuner.Phase.LOCK_APRILTAG
            val powers = controls.getDrivePowersWithAutoAim(
                targetTxDegrees = aprilTag?.txDegrees,
                isTagValid = aprilTag?.isValid == true,
                targetDistanceInches = targetDist,
                odomHeadingDeg = if (usePinpointGyro) odometry.heading else null,
                odomHeadingVelDegPerSec = if (usePinpointGyro) odometry.headingVelocityDegPerSec else null,
                visionTimestampMs = aprilTag?.frameTimestampMs,
                visionLatencySec = aprilTag?.totalLatencySec ?: 0.0,
                forceAutoAim = forceApexAimLock,
                odomVelXInPerSec = if (usePinpointGyro) odometry.velXInchesPerSec else 0.0,
                odomVelYInPerSec = if (usePinpointGyro) odometry.velYInchesPerSec else 0.0,
                odomXIn = if (usePinpointGyro) odometry.posX else null,
                odomYIn = if (usePinpointGyro) odometry.posY else null,
                visionTagCount = aprilTag?.tagCount ?: 1,
                batteryVoltage = batteryVolts,
                allowDriver2AutoAim = false
            )
            pedroMecanum.drive(powers, true)

            if (ballApexTuner.isRunning) {
                val pVel = intakeLauncher.readPollenVelocity()
                val reportedPipe = aimingSubsystem.getReportedPipelineIndex()
                val colorBlobs = if (ballApexTuner.phase != BallApexAutoTuner.Phase.LOCK_APRILTAG) {
                    aimingSubsystem.getColorBlobSamples(ballApexTuner.barrelChannel.pipelineIndex())
                } else {
                    emptyList()
                }
                val apexCmd = ballApexTuner.update(
                    nowSec = runtime,
                    measuredFlywheelVelTicksPerSec = pVel,
                    aprilTag = aprilTag,
                    filteredHorizDistInches = targetDist,
                    aimErrorDeg = controls.lastAimErrorDegrees,
                    reportedPipelineIndex = reportedPipe,
                    colorBlobs = colorBlobs
                )
                applyBallApexCommand(apexCmd)
                if (ballApexTuner.phase == BallApexAutoTuner.Phase.SPINUP_AND_BASELINE ||
                    ballApexTuner.phase == BallApexAutoTuner.Phase.LAUNCH_AND_TRACK
                ) {
                    val blobStr = colorBlobs.take(4).joinToString(";") {
                        String.format(Locale.US, "%.1f/%.1f/%.3f", it.txDegrees, it.tyDegrees, it.areaPercent)
                    }
                    val sel = ballApexTuner.lastFrameSelected
                    flightLogger?.log(
                        RobotFlightLogger.LogRow(
                            phaseOrStep = "APEX_BLOBS",
                            event = String.format(
                                Locale.US,
                                "pipe=%s n=%d mask=%d sel=%s blobs=[%s]",
                                reportedPipe?.toString() ?: "?",
                                colorBlobs.size,
                                ballApexTuner.staticMaskCount,
                                if (sel != null) String.format(Locale.US, "%.1f/%.1f/%.3f", sel.txDegrees, sel.tyDegrees, sel.areaPercent) else "none",
                                blobStr
                            ),
                            targetVelTicksPerSec = apexCmd.flywheelTargetVelocity,
                            pollenVelTicksPerSec = pVel,
                            intakePower = intakeLauncher.intakePower
                        )
                    )
                }
            } else if (autoTuner.isRunning) {
                val pVel = robot.pollenLauncher?.velocity ?: 0.0
                val nVel = pVel
                val cmd = autoTuner.update(runtime, pVel, pVel)
                autoTuner.applyToHardware(robot, intakeLauncher, cmd)
                tuningStatusMessage = cmd.statusMessage

                if (cmd.phase == FlywheelPidfAutoTuner.Phase.COMPLETED) {
                    val saved = IntakeLauncherSubsystem.saveTuningToJson()
                    tuningStatusMessage = if (saved) cmd.statusMessage else "${cmd.statusMessage} (JSON save skipped)"
                    flightLogger?.log(
                        RobotFlightLogger.LogRow(
                            phaseOrStep = "AUTOTUNE_DONE",
                            event = "PIDF_AUTOTUNE_DONE:${cmd.statusMessage}",
                            nectarVelTicksPerSec = nVel,
                            pollenVelTicksPerSec = pVel
                        )
                    )
                } else if (cmd.phase == FlywheelPidfAutoTuner.Phase.ABORTED) {
                    flightLogger?.log(
                        RobotFlightLogger.LogRow(
                            phaseOrStep = "AUTOTUNE_ABORT",
                            event = "PIDF_AUTOTUNE_ABORT:${cmd.statusMessage}",
                            nectarVelTicksPerSec = nVel,
                            pollenVelTicksPerSec = pVel
                        )
                    )
                }
            } else {
                val spinUp = driver2.gamepad.a && !driver2.gamepad.start
                val shootTrigger = controls.nectarLauncherTrigger
                intakeLauncher.update(
                    spinUp,
                    shootTrigger,
                    controls.pollenLauncherTrigger,
                    controls.intakeForward,
                    controls.intakeReverse,
                    targetDist,
                    controls.isAimedAtTarget,
                    aprilTag?.avgTagHeightInches
                )
            }
        } else {
            val p = controls.drivePowers
            if (abs(p.forward()) > 0.3 || abs(p.strafe()) > 0.3 || abs(p.turn()) > 0.3) {
                cancelActiveCommand()
                intakeLauncher.invalidateCommandCache()
                tuningStatusMessage = "Manual override by driver sticks!"
                robot.intake?.power = 0.0
                robot.intake2?.power = 0.0
                intakeLauncher.stopFlywheels()
            }
        }

        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = when {
                    ballApexTuner.isRunning -> "APEX_${ballApexTuner.phase.name}"
                    autoTuner.isRunning -> "AUTOTUNE_${autoTuner.phase.name}"
                    else -> tuningMode.name
                },
                odomXIn = odometry.posX,
                odomYIn = odometry.posY,
                odomHeadingDeg = odometry.heading,
                odomVxInPerSec = odometry.velXInchesPerSec,
                odomVyInPerSec = odometry.velYInchesPerSec,
                odomOmegaDegPerSec = odometry.headingVelocityDegPerSec,
                tag = aprilTag,
                effectiveHorizDistIn = targetDist,
                aimOffsetDeg = controls.getAimOffsetDegrees(targetDist),
                aimErrDeg = controls.lastAimErrorDegrees,
                isAimed = controls.isAimedAtTarget,
                targetVelTicksPerSec = intakeLauncher.currentTargetVelocity,
                nectarVelTicksPerSec = intakeLauncher.measuredNectarVelocity,
                pollenVelTicksPerSec = intakeLauncher.measuredPollenVelocity,
                intakePower = intakeLauncher.intakePower,
                servosOpen = intakeLauncher.isNectarFiringLatched || intakeLauncher.isPollenFiringLatched
            )
        )

        val nowMs = System.currentTimeMillis()
        if (nowMs - lastTelemetryMs < TelemetrySubsystem.TELEMETRY_INTERVAL_MS) {
            return
        }
        lastTelemetryMs = nowMs

        val wheelPowers = pedroMecanum.wheelPowers
        val flPower = if (wheelPowers.isNotEmpty()) wheelPowers[0] else 0.0
        val frPower = if (wheelPowers.size > 1) wheelPowers[1] else 0.0
        val blPower = if (wheelPowers.size > 2) wheelPowers[2] else 0.0
        val brPower = if (wheelPowers.size > 3) wheelPowers[3] else 0.0

        val gp1AutoAimRequested = driver1.gamepad.left_trigger > DriverControls.AUTO_AIM_TRIGGER_THRESHOLD
        val aimStatus = if (gp1AutoAimRequested && aprilTag != null && aprilTag.isValid) {
            String.format(Locale.US, "ACTIVE LOCKED (tx: %.1f° | err: %+.2f°)", aprilTag.txDegrees, controls.lastAimErrorDegrees ?: 0.0)
        } else if (gp1AutoAimRequested) {
            "ACTIVE (Searching / Gyro Pre-Turn...)"
        } else {
            "READY (Hold GP1 LT)"
        }

        val distTelemetry = if (aprilTag != null && aprilTag.isValid && aprilTag.distanceInches > 0.0) {
            val horizFor3d = targetDist ?: aprilTag.horizontalDistanceInches
            val live3dDist = if (horizFor3d > 0.0) {
                LimelightAimingSubsystem.compute3dSlantDistanceFromHorizontal(horizFor3d, aprilTag.hiveState)
            } else {
                aprilTag.distanceInches
            }
            val tagLabel = if (aprilTag.id >= 0) "#${aprilTag.id}" else "Cluster"
            String.format(
                Locale.US,
                "3D: %.1f in | Horiz: %.1f in | %s [%s, %d tag(s)] | tx: %+.1f°",
                live3dDist,
                horizFor3d,
                tagLabel,
                aprilTag.hiveState.name,
                aprilTag.tagCount,
                aprilTag.txDegrees
            )
        } else if (targetDist != null && targetDist > 0.0) {
            val est3dDist = LimelightAimingSubsystem.compute3dSlantDistanceFromHorizontal(
                targetDist,
                aimingSubsystem.latestHiveState
            )
            String.format(Locale.US, "3D: %.1f in (Filtered) | Horiz: %.1f in", est3dDist, targetDist)
        } else {
            "No AprilTag Detected"
        }

        telemetry.addData("1. Tuning Mode [GP2 START]", tuningMode.label)
        telemetry.addData("2. Target Motor [GP2 X]", targetMotor.label)
        telemetry.addData("3. GP2 Param & Step", formatActiveTuningLine())
        telemetry.addData(
            "4. Base Speeds (@56\")",
            "Nectar (Right): %.0f | Pollen (Left): %.0f ticks/s",
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
        )
        telemetry.addData("5. Target Distance", distTelemetry)
        telemetry.addData("6. Auto-Tune / Save [GP2]", tuningStatusMessage)
        telemetry.addData("Auto-Aim Assist [GP1 LT]", aimStatus)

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

    private fun formatActiveTuningLine(): String {
        val step = activeStepValue()
        return when (tuningMode) {
            TuningMode.SPEED -> String.format(
                Locale.US,
                "Adjust %s by ±%.0f ticks/s (D-Pad U/D: +/- | D-Pad L/R or X: Motor | Y/B: Step | Back+A: Apex Auto-Tune)",
                targetMotor.label,
                step
            )
            TuningMode.BALL_APEX -> {
                val ch = selectedApexChannel()
                val lastEv = ballApexTuner.lastShotEvaluation
                val lastSummary = if (lastEv != null && lastEv.estimatedEntryHeightInches.isFinite()) {
                    String.format(Locale.US, " | Last #%d: %s (%.1f\")", lastEv.shotNumber, lastEv.outcome.name, lastEv.estimatedEntryHeightInches)
                } else ""
                val pts = if (apexPoints.isEmpty()) "none" else apexPoints.joinToString(" ") {
                    String.format(Locale.US, "%.0f\"→%.0f%s", it.distanceInches, it.velocity, if (it.channel.startsWith("NECTAR")) "R" else "Y")
                }
                val fit = fitApexCurve()
                val fitStr = if (fit != null) {
                    String.format(Locale.US, " | Fit: %.0f@56\" +%.1f/10\"", fit.targetVelocityAtBase, fit.velocityStepPer10In)
                } else " | Fit: need 2+ distances 4\"+ apart"
                String.format(
                    Locale.US,
                    "%s%s | Pts: %s%s (R3: Tune here | B: Abort | Back+B: Clear pts)",
                    ch.label,
                    lastSummary,
                    pts,
                    fitStr
                )
            }
            TuningMode.LAUNCHER_PIDF -> {
                val nVal = when (selectedPidfParam) {
                    PidfParam.P -> IntakeLauncherSubsystem.NECTAR_P
                    PidfParam.I -> IntakeLauncherSubsystem.NECTAR_I
                    PidfParam.D -> IntakeLauncherSubsystem.NECTAR_D
                    PidfParam.F -> IntakeLauncherSubsystem.NECTAR_F
                }
                val pVal = when (selectedPidfParam) {
                    PidfParam.P -> IntakeLauncherSubsystem.POLLEN_P
                    PidfParam.I -> IntakeLauncherSubsystem.POLLEN_I
                    PidfParam.D -> IntakeLauncherSubsystem.POLLEN_D
                    PidfParam.F -> IntakeLauncherSubsystem.POLLEN_F
                }
                String.format(
                    Locale.US,
                    "Coeff [%s] (N=%.2f | P=%.2f) | Step: ±%.2f (D-Pad L/R: P/I/D/F | D-Pad U/D: +/- | Y/B: Step)",
                    selectedPidfParam.label,
                    nVal,
                    pVal,
                    step
                )
            }
            TuningMode.AUTO_AIM -> {
                val cur = when (selectedAutoAimParam) {
                    AutoAimParam.KP_VEL -> DriverControls.AIM_KP_VEL
                    AutoAimParam.KV_TURN -> DriverControls.AIM_KV_TURN
                    AutoAimParam.KD_RATE -> DriverControls.AIM_KD_RATE
                    AutoAimParam.KF_KS -> DriverControls.KF
                    AutoAimParam.MAX_TURN -> DriverControls.MAX_TURN_POWER
                    AutoAimParam.AIM_OFFSET -> DriverControls.STATIC_AIM_OFFSET_DEGREES
                }
                String.format(
                    Locale.US,
                    "%s = %.4f | Step: ±%.4f (D-Pad L/R: Param | D-Pad U/D: +/- | Y/B: Step)",
                    selectedAutoAimParam.label,
                    cur,
                    step
                )
            }
        }
    }

    override fun onStop() {
        if (ballApexTuner.isRunning) {
            val cmd = ballApexTuner.abort("OpMode stopped")
            applyBallApexCommand(cmd)
        } else {
            aimingSubsystem.restoreAprilTagPipeline()
        }
        if (autoTuner.isRunning) {
            val cmd = autoTuner.abort("OpMode stopped")
            autoTuner.applyToHardware(robot, intakeLauncher, cmd)
        }
        flightLogger?.close()
        flightLogger = null
    }
}
