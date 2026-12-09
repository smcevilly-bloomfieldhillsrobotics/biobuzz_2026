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
        LAUNCHER_PIDF("LAUNCHER PIDF"),
        AUTO_AIM("AUTO-AIM");

        fun next(): TuningMode = when (this) {
            SPEED -> LAUNCHER_PIDF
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

        telemetry.addData("Status", "TeleOp Tuning Initialized (GP1: Driving | GP2: Tuning)")
        telemetry.addData("GP1 (Driver)", "Sticks: Drive/Turn | LT: Auto-Aim | Back: Reset Odometry")
        telemetry.addData("GP2 Mode / Motor", "START: Mode (SPEED/PIDF/AIM) | X: Motor (BOTH/NECTAR/POLLEN)")
        telemetry.addData("GP2 Adjust / Step", "D-Pad L/R: Param | D-Pad U/D: +/- | Y/B: Step Size +/-")
        telemetry.addData("GP2 Auto-Tune", "R3 or Back+Y: Auto-Tune PIDF | B: Abort")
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
            } else if (!autoTuner.isRunning) {
                targetMotor = targetMotor.next()
                tuningStatusMessage = "Target Motor -> ${targetMotor.label}"
            }
        }

        // GP2 Left Stick Click (L3): Save current speeds & PIDFs to JSON
        driver2.leftStickButton.onPress { saveCurrentTuningToFlash() }

        // GP2 Right Stick Click (R3): Start Flywheel PIDF Auto-Tuner on selected motor(s)
        driver2.rightStickButton.onPress { triggerAutoTune() }

        // GP2 Y: Back+Y triggers Auto-Tune; standalone Y increases active step size
        driver2.y.onPress {
            if (driver2.gamepad.back) {
                triggerAutoTune()
            } else if (!autoTuner.isRunning) {
                increaseActiveStep()
            }
        }

        // GP2 B: Immediately aborts Auto-Tuner if running; otherwise decreases active step size
        driver2.b.onPress {
            if (autoTuner.isRunning) {
                abortAutoTune("Aborted via GP2 B")
            } else if (!driver2.gamepad.back) {
                decreaseActiveStep()
            }
        }

        // GP2 D-Pad Left/Right & Up/Down: Select parameter and adjust value
        driver2.dpadRight.onPress { handleDpadHorizontal(forward = true) }
        driver2.dpadLeft.onPress { handleDpadHorizontal(forward = false) }
        driver2.dpadUp.onPress { handleDpadVertical(sign = +1.0) }
        driver2.dpadDown.onPress { handleDpadVertical(sign = -1.0) }
    }

    private fun activeStepValue(): Double = when (tuningMode) {
        TuningMode.SPEED -> intakeLauncher.tuningVelocityStepTicks
        TuningMode.LAUNCHER_PIDF -> intakeLauncher.tuningPidfStep
        TuningMode.AUTO_AIM -> AUTO_AIM_TUNING_STEPS[autoAimStepIndex]
    }

    private fun increaseActiveStep() {
        when (tuningMode) {
            TuningMode.SPEED -> intakeLauncher.increaseVelocityTuningStep()
            TuningMode.LAUNCHER_PIDF -> intakeLauncher.increasePidfTuningStep()
            TuningMode.AUTO_AIM -> autoAimStepIndex = (autoAimStepIndex + 1).coerceAtMost(AUTO_AIM_TUNING_STEPS.lastIndex)
        }
    }

    private fun decreaseActiveStep() {
        when (tuningMode) {
            TuningMode.SPEED -> intakeLauncher.decreaseVelocityTuningStep()
            TuningMode.LAUNCHER_PIDF -> intakeLauncher.decreasePidfTuningStep()
            TuningMode.AUTO_AIM -> autoAimStepIndex = (autoAimStepIndex - 1).coerceAtLeast(0)
        }
    }

    private fun handleDpadHorizontal(forward: Boolean) {
        if (autoTuner.isRunning) return
        when (tuningMode) {
            TuningMode.SPEED -> {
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
        if (autoTuner.isRunning) return
        val delta = sign * activeStepValue()
        when (tuningMode) {
            TuningMode.SPEED -> {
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
        if (autoTuner.isRunning) return
        val nVel = robot.nectarLauncher?.velocity ?: 0.0
        val pVel = robot.pollenLauncher?.velocity ?: 0.0
        autoTuner.start(
            motorSelection = targetMotor,
            nowSec = runtime,
            currentNectarVel = nVel,
            currentPollenVel = pVel,
            desiredNectarTargetVel = IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
            desiredPollenTargetVel = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
        )
        tuningStatusMessage = autoTuner.statusMessage
        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = "AUTOTUNE_START",
                event = "PIDF_AUTOTUNE_START:${targetMotor.name}",
                nectarVelTicksPerSec = nVel,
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
                visionTagCount = aprilTag?.tagCount ?: 1,
                batteryVoltage = batteryVolts,
                allowDriver2AutoAim = false
            )
            pedroMecanum.drive(powers, true)

            if (autoTuner.isRunning) {
                val nVel = robot.nectarLauncher?.velocity ?: 0.0
                val pVel = robot.pollenLauncher?.velocity ?: 0.0
                val cmd = autoTuner.update(runtime, nVel, pVel)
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
                robot.nectarLauncher?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
            }
        }

        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = if (autoTuner.isRunning) "AUTOTUNE_${autoTuner.phase.name}" else tuningMode.name,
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
            val tagLabel = if (aprilTag.id >= 0) "#${aprilTag.id}" else "Cluster"
            String.format(
                Locale.US,
                "3D: %.1f in | Horiz: %.1f in | %s [%s, %d tag(s)] | tx: %+.1f°",
                aprilTag.distanceInches,
                targetDist ?: aprilTag.horizontalDistanceInches,
                tagLabel,
                aprilTag.hiveState.name,
                aprilTag.tagCount,
                aprilTag.txDegrees
            )
        } else if (targetDist != null && targetDist > 0.0) {
            String.format(Locale.US, "3D: -- (Tag occluded) | Filtered Horiz: %.1f in", targetDist)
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
                "Adjust %s by ±%.0f ticks/s (D-Pad U/D: +/- | D-Pad L/R or X: Motor | Y/B: Step)",
                targetMotor.label,
                step
            )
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
        if (autoTuner.isRunning) {
            val cmd = autoTuner.abort("OpMode stopped")
            autoTuner.applyToHardware(robot, intakeLauncher, cmd)
        }
        flightLogger?.close()
        flightLogger = null
    }
}
