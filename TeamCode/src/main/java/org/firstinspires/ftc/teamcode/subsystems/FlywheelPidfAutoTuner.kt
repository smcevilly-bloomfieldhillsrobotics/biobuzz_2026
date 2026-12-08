package org.firstinspires.ftc.teamcode.subsystems

import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import java.util.Locale
import kotlin.math.abs
import kotlin.math.ln
import kotlin.math.max
import kotlin.math.roundToLong
import kotlin.math.sqrt

/**
 * Safe, non-blocking closed-loop Flywheel Velocity PIDF Auto-Tuner for REV Control/Expansion Hub
 * (`DcMotor.RunMode.RUN_USING_ENCODER`, 32767 full-scale PWM velocity control).
 *
 * Supports tuning [MotorSelection.BOTH], [MotorSelection.NECTAR] (Right), or [MotorSelection.POLLEN] (Left):
 * 1. [Phase.COAST_DOWN]: Coasts down (<250 ticks/s, up to 0.75s) if flywheels were already spinning.
 * 2. [Phase.OPEN_LOOP_MAX] (2.20s @ 100% open-loop duty): Measures loaded `V_max` plateau and
 *    15%->63.2% mechanical time constant `tauSec`, computing `F_0 = 32767.0 / V_max` and
 *    `P_0 = (F_0 * (tauSec / 0.022)).coerceIn(100.0, 360.0)`, `I = 0.0`, `D = 0.0`.
 * 3. [Phase.CLOSED_LOOP_PRE_STEP] (0.65s..1.15s): Settles closed-loop at `0.75 * targetVel`.
 * 4. [Phase.CLOSED_LOOP_STEP_EVAL] (1.25s): Steps closed-loop from `0.75 * targetVel` -> `1.00 * targetVel`,
 *    measuring overshoot, 90% step rise time, steady-state droop, and RMS ripple; trims `F_1` from
 *    exact steady-state PWM ratio `(F_0 * target + P_0 * e_ss) / V_ss` and refines `P_1` / `D_1`.
 * 5. [Phase.FINAL_VERIFY] (0.75s): Verifies refined `(P_1, 0.0, D_1, F_1)` at `targetVel`, then stops cleanly.
 *
 * Safety invariants while running:
 * - Feeder servos are strictly locked closed (`RIGHT_SERVO_REST_POSITION = 0.50`, `LEFT_SERVO_REST_POSITION = 0.15`).
 * - Both intake motors are strictly forced to `0.0`.
 * - Aborts immediately if a selected motor reports `V_max < 600` ticks/s (e.g. unplugged encoder/power)
 *   or when [abort] is called, always restoring `RUN_USING_ENCODER` and `0.0` command.
 */
class FlywheelPidfAutoTuner {

    enum class MotorSelection(val label: String) {
        BOTH("BOTH (Nectar R + Pollen L)"),
        NECTAR("NECTAR (Right)"),
        POLLEN("POLLEN (Left)");

        val includesNectar: Boolean get() = this == BOTH || this == NECTAR
        val includesPollen: Boolean get() = this == BOTH || this == POLLEN

        fun next(): MotorSelection = when (this) {
            BOTH -> NECTAR
            NECTAR -> POLLEN
            POLLEN -> BOTH
        }
    }

    enum class Phase {
        IDLE,
        COAST_DOWN,
        OPEN_LOOP_MAX,
        CLOSED_LOOP_PRE_STEP,
        CLOSED_LOOP_STEP_EVAL,
        FINAL_VERIFY,
        COMPLETED,
        ABORTED
    }

    enum class DriveControlMode {
        OPEN_LOOP_POWER,
        CLOSED_LOOP_VELOCITY
    }

    data class SolvedGains(
        val p: Double,
        val i: Double,
        val d: Double,
        val f: Double,
        val vMaxTicksPerSec: Double,
        val tauSec: Double,
        val evalTargetVel: Double,
        val stepOvershootTicks: Double,
        val stepRise90Sec: Double,
        val finalSteadyErrorTicks: Double,
        val finalRippleRmsTicks: Double
    )

    data class ActuatorCommand(
        val phase: Phase,
        val isActive: Boolean,
        val controlMode: DriveControlMode,
        val nectarOpenLoopPower: Double = 0.0,
        val pollenOpenLoopPower: Double = 0.0,
        val nectarTargetVelocity: Double = 0.0,
        val pollenTargetVelocity: Double = 0.0,
        val nectarPidfToApply: SolvedGains? = null,
        val pollenPidfToApply: SolvedGains? = null,
        val rightServoPos: Double = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION,
        val leftServoPos: Double = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION,
        val intakePower: Double = 0.0,
        val statusMessage: String = ""
    )

    companion object {
        const val REV_HUB_FULL_SCALE_PWM = 32767.0
        const val MIN_VALID_VMAX_TICKS_PER_SEC = 600.0
        const val COAST_START_THRESHOLD_TICKS_PER_SEC = 300.0
        const val COAST_DONE_THRESHOLD_TICKS_PER_SEC = 240.0

        const val MAX_COAST_DURATION_SEC = 0.75
        const val OPEN_LOOP_DURATION_SEC = 2.20
        const val OPEN_LOOP_PLATEAU_WINDOW_SEC = 0.65
        const val MIN_PRE_STEP_DURATION_SEC = 0.65
        const val MAX_PRE_STEP_DURATION_SEC = 1.15
        const val PRE_STEP_SETTLE_BAND_TICKS = 45.0
        const val STEP_EVAL_DURATION_SEC = 1.25
        const val STEP_STEADY_WINDOW_SEC = 0.55
        const val FINAL_VERIFY_DURATION_SEC = 0.75
        const val FINAL_VERIFY_WINDOW_SEC = 0.45

        private val TAU_SPAN_FACTOR = 1.0 - (-ln(0.85)) // 1.0 - 0.1625189 = 0.8374811

        private fun round2(value: Double): Double = (value * 100.0).roundToLong() / 100.0
    }

    private data class TimeVelSample(val tSec: Double, val vel: Double)

    private class MotorChannelTracker {
        val samples = ArrayList<TimeVelSample>(256)
        var startVel = 0.0
        var vMax = 0.0
        var tauSec = 0.35
        var evalTargetVel = 1450.0
        var p0 = 300.0
        var f0 = 13.54
        var p1 = 300.0
        var d1 = 0.0
        var f1 = 13.54
        var stepOvershoot = 0.0
        var stepRise90Sec = 0.0
        var finalSteadyError = 0.0
        var finalRippleRms = 0.0

        fun clearSamples(initialVel: Double) {
            samples.clear()
            startVel = initialVel
        }

        fun toInitialGains(): SolvedGains = SolvedGains(
            p = round2(p0),
            i = 0.0,
            d = 0.0,
            f = round2(f0),
            vMaxTicksPerSec = vMax,
            tauSec = tauSec,
            evalTargetVel = evalTargetVel,
            stepOvershootTicks = 0.0,
            stepRise90Sec = 0.0,
            finalSteadyErrorTicks = 0.0,
            finalRippleRmsTicks = 0.0
        )

        fun toRefinedGains(): SolvedGains = SolvedGains(
            p = round2(p1),
            i = 0.0,
            d = round2(d1),
            f = round2(f1),
            vMaxTicksPerSec = vMax,
            tauSec = tauSec,
            evalTargetVel = evalTargetVel,
            stepOvershootTicks = stepOvershoot,
            stepRise90Sec = stepRise90Sec,
            finalSteadyErrorTicks = finalSteadyError,
            finalRippleRmsTicks = finalRippleRms
        )
    }

    var phase: Phase = Phase.IDLE
        private set

    var selection: MotorSelection = MotorSelection.BOTH
        private set

    var statusMessage: String = "Idle"
        private set

    var solvedNectarGains: SolvedGains? = null
        private set

    var solvedPollenGains: SolvedGains? = null
        private set

    val isRunning: Boolean
        get() = phase == Phase.COAST_DOWN ||
            phase == Phase.OPEN_LOOP_MAX ||
            phase == Phase.CLOSED_LOOP_PRE_STEP ||
            phase == Phase.CLOSED_LOOP_STEP_EVAL ||
            phase == Phase.FINAL_VERIFY

    private var phaseStartSec = 0.0
    private var requestedNectarTargetVel = 1450.0
    private var requestedPollenTargetVel = 1450.0
    private val nectarTracker = MotorChannelTracker()
    private val pollenTracker = MotorChannelTracker()
    private var pendingNectarPidfApply: SolvedGains? = null
    private var pendingPollenPidfApply: SolvedGains? = null
    private var lastAppliedHwMode: DcMotor.RunMode? = null

    fun start(
        motorSelection: MotorSelection,
        nowSec: Double,
        currentNectarVel: Double,
        currentPollenVel: Double,
        desiredNectarTargetVel: Double = IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
        desiredPollenTargetVel: Double = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
    ) {
        selection = motorSelection
        requestedNectarTargetVel = desiredNectarTargetVel.coerceIn(900.0, 2200.0)
        requestedPollenTargetVel = desiredPollenTargetVel.coerceIn(900.0, 2200.0)
        solvedNectarGains = null
        solvedPollenGains = null
        pendingNectarPidfApply = null
        pendingPollenPidfApply = null
        lastAppliedHwMode = null

        val needsCoast = (selection.includesNectar && abs(currentNectarVel) > COAST_START_THRESHOLD_TICKS_PER_SEC) ||
            (selection.includesPollen && abs(currentPollenVel) > COAST_START_THRESHOLD_TICKS_PER_SEC)

        phaseStartSec = nowSec
        if (needsCoast) {
            phase = Phase.COAST_DOWN
            statusMessage = "Auto-Tune [${selection.label}]: Coasting down..."
        } else {
            enterOpenLoopMax(nowSec, currentNectarVel, currentPollenVel)
        }
    }

    fun abort(reason: String = "Aborted by driver"): ActuatorCommand {
        phase = Phase.ABORTED
        statusMessage = "Auto-Tune ABORTED: $reason"
        pendingNectarPidfApply = null
        pendingPollenPidfApply = null
        return ActuatorCommand(
            phase = phase,
            isActive = false,
            controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
            statusMessage = statusMessage
        )
    }

    fun update(
        nowSec: Double,
        measuredNectarVel: Double,
        measuredPollenVel: Double
    ): ActuatorCommand {
        if (!isRunning) {
            return ActuatorCommand(
                phase = phase,
                isActive = false,
                controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
                statusMessage = statusMessage
            )
        }

        val elapsed = (nowSec - phaseStartSec).coerceAtLeast(0.0)
        pendingNectarPidfApply = null
        pendingPollenPidfApply = null

        when (phase) {
            Phase.COAST_DOWN -> {
                val nectarSlow = !selection.includesNectar || abs(measuredNectarVel) <= COAST_DONE_THRESHOLD_TICKS_PER_SEC
                val pollenSlow = !selection.includesPollen || abs(measuredPollenVel) <= COAST_DONE_THRESHOLD_TICKS_PER_SEC
                if ((nectarSlow && pollenSlow) || elapsed >= MAX_COAST_DURATION_SEC) {
                    enterOpenLoopMax(nowSec, measuredNectarVel, measuredPollenVel)
                    return buildOpenLoopMaxCommand(0.0)
                }
                statusMessage = String.format(
                    Locale.US,
                    "Auto-Tune [1/4 Coast]: %.1fs",
                    MAX_COAST_DURATION_SEC - elapsed
                )
                return ActuatorCommand(
                    phase = phase,
                    isActive = true,
                    controlMode = DriveControlMode.OPEN_LOOP_POWER,
                    nectarOpenLoopPower = 0.0,
                    pollenOpenLoopPower = 0.0,
                    statusMessage = statusMessage
                )
            }

            Phase.OPEN_LOOP_MAX -> {
                if (selection.includesNectar) {
                    nectarTracker.samples.add(TimeVelSample(elapsed, measuredNectarVel))
                }
                if (selection.includesPollen) {
                    pollenTracker.samples.add(TimeVelSample(elapsed, measuredPollenVel))
                }

                if (elapsed < OPEN_LOOP_DURATION_SEC) {
                    return buildOpenLoopMaxCommand(elapsed)
                }

                // Analyze V_max & tauSec for selected motor(s)
                if (selection.includesNectar) {
                    val err = analyzeOpenLoopResponse(nectarTracker, requestedNectarTargetVel, "Nectar (Right)")
                    if (err != null) return abort(err)
                }
                if (selection.includesPollen) {
                    val err = analyzeOpenLoopResponse(pollenTracker, requestedPollenTargetVel, "Pollen (Left)")
                    if (err != null) return abort(err)
                }

                // Transition to CLOSED_LOOP_PRE_STEP at 0.75 * evalTargetVel
                phase = Phase.CLOSED_LOOP_PRE_STEP
                phaseStartSec = nowSec
                pendingNectarPidfApply = if (selection.includesNectar) nectarTracker.toInitialGains() else null
                pendingPollenPidfApply = if (selection.includesPollen) pollenTracker.toInitialGains() else null
                statusMessage = "Auto-Tune [2/4 Pre-Step]: Settling @ 75% target..."
                return ActuatorCommand(
                    phase = phase,
                    isActive = true,
                    controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
                    nectarTargetVelocity = if (selection.includesNectar) nectarTracker.evalTargetVel * 0.75 else 0.0,
                    pollenTargetVelocity = if (selection.includesPollen) pollenTracker.evalTargetVel * 0.75 else 0.0,
                    nectarPidfToApply = pendingNectarPidfApply,
                    pollenPidfToApply = pendingPollenPidfApply,
                    statusMessage = statusMessage
                )
            }

            Phase.CLOSED_LOOP_PRE_STEP -> {
                val nTarget = nectarTracker.evalTargetVel * 0.75
                val pTarget = pollenTracker.evalTargetVel * 0.75
                val nSettled = !selection.includesNectar || abs(measuredNectarVel - nTarget) <= PRE_STEP_SETTLE_BAND_TICKS
                val pSettled = !selection.includesPollen || abs(measuredPollenVel - pTarget) <= PRE_STEP_SETTLE_BAND_TICKS

                if ((elapsed >= MIN_PRE_STEP_DURATION_SEC && nSettled && pSettled) || elapsed >= MAX_PRE_STEP_DURATION_SEC) {
                    phase = Phase.CLOSED_LOOP_STEP_EVAL
                    phaseStartSec = nowSec
                    if (selection.includesNectar) nectarTracker.clearSamples(measuredNectarVel)
                    if (selection.includesPollen) pollenTracker.clearSamples(measuredPollenVel)
                    statusMessage = "Auto-Tune [3/4 Step Eval]: Stepping 75% -> 100%..."
                    return ActuatorCommand(
                        phase = phase,
                        isActive = true,
                        controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
                        nectarTargetVelocity = if (selection.includesNectar) nectarTracker.evalTargetVel else 0.0,
                        pollenTargetVelocity = if (selection.includesPollen) pollenTracker.evalTargetVel else 0.0,
                        statusMessage = statusMessage
                    )
                }

                statusMessage = String.format(Locale.US, "Auto-Tune [2/4 Pre-Step]: %.2fs", elapsed)
                return ActuatorCommand(
                    phase = phase,
                    isActive = true,
                    controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
                    nectarTargetVelocity = if (selection.includesNectar) nTarget else 0.0,
                    pollenTargetVelocity = if (selection.includesPollen) pTarget else 0.0,
                    statusMessage = statusMessage
                )
            }

            Phase.CLOSED_LOOP_STEP_EVAL -> {
                if (selection.includesNectar) {
                    nectarTracker.samples.add(TimeVelSample(elapsed, measuredNectarVel))
                }
                if (selection.includesPollen) {
                    pollenTracker.samples.add(TimeVelSample(elapsed, measuredPollenVel))
                }

                if (elapsed < STEP_EVAL_DURATION_SEC) {
                    statusMessage = String.format(
                        Locale.US,
                        "Auto-Tune [3/4 Step Eval]: %.2fs / %.2fs",
                        elapsed,
                        STEP_EVAL_DURATION_SEC
                    )
                    return ActuatorCommand(
                        phase = phase,
                        isActive = true,
                        controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
                        nectarTargetVelocity = if (selection.includesNectar) nectarTracker.evalTargetVel else 0.0,
                        pollenTargetVelocity = if (selection.includesPollen) pollenTracker.evalTargetVel else 0.0,
                        statusMessage = statusMessage
                    )
                }

                // Refine closed-loop gains from step response & steady-state droop
                if (selection.includesNectar) refineClosedLoopGains(nectarTracker)
                if (selection.includesPollen) refineClosedLoopGains(pollenTracker)

                phase = Phase.FINAL_VERIFY
                phaseStartSec = nowSec
                if (selection.includesNectar) nectarTracker.clearSamples(measuredNectarVel)
                if (selection.includesPollen) pollenTracker.clearSamples(measuredPollenVel)
                pendingNectarPidfApply = if (selection.includesNectar) nectarTracker.toRefinedGains() else null
                pendingPollenPidfApply = if (selection.includesPollen) pollenTracker.toRefinedGains() else null
                statusMessage = "Auto-Tune [4/4 Verify]: Verifying refined PIDF..."
                return ActuatorCommand(
                    phase = phase,
                    isActive = true,
                    controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
                    nectarTargetVelocity = if (selection.includesNectar) nectarTracker.evalTargetVel else 0.0,
                    pollenTargetVelocity = if (selection.includesPollen) pollenTracker.evalTargetVel else 0.0,
                    nectarPidfToApply = pendingNectarPidfApply,
                    pollenPidfToApply = pendingPollenPidfApply,
                    statusMessage = statusMessage
                )
            }

            Phase.FINAL_VERIFY -> {
                if (selection.includesNectar) {
                    nectarTracker.samples.add(TimeVelSample(elapsed, measuredNectarVel))
                }
                if (selection.includesPollen) {
                    pollenTracker.samples.add(TimeVelSample(elapsed, measuredPollenVel))
                }

                if (elapsed < FINAL_VERIFY_DURATION_SEC) {
                    statusMessage = String.format(
                        Locale.US,
                        "Auto-Tune [4/4 Verify]: %.2fs / %.2fs",
                        elapsed,
                        FINAL_VERIFY_DURATION_SEC
                    )
                    return ActuatorCommand(
                        phase = phase,
                        isActive = true,
                        controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
                        nectarTargetVelocity = if (selection.includesNectar) nectarTracker.evalTargetVel else 0.0,
                        pollenTargetVelocity = if (selection.includesPollen) pollenTracker.evalTargetVel else 0.0,
                        statusMessage = statusMessage
                    )
                }

                if (selection.includesNectar) {
                    computeFinalSteadyMetrics(nectarTracker)
                    solvedNectarGains = nectarTracker.toRefinedGains()
                }
                if (selection.includesPollen) {
                    computeFinalSteadyMetrics(pollenTracker)
                    solvedPollenGains = pollenTracker.toRefinedGains()
                }

                phase = Phase.COMPLETED
                statusMessage = buildCompletionSummary()
                return ActuatorCommand(
                    phase = phase,
                    isActive = false,
                    controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
                    nectarTargetVelocity = 0.0,
                    pollenTargetVelocity = 0.0,
                    nectarPidfToApply = solvedNectarGains,
                    pollenPidfToApply = solvedPollenGains,
                    statusMessage = statusMessage
                )
            }

            else -> return ActuatorCommand(
                phase = phase,
                isActive = false,
                controlMode = DriveControlMode.CLOSED_LOOP_VELOCITY,
                statusMessage = statusMessage
            )
        }
    }

    /**
     * Applies [cmd] safely to physical [RobotHardware] and [IntakeLauncherSubsystem],
     * switching `DcMotor.RunMode` only when the mode actually changes to minimize RS-485 bus traffic.
     */
    fun applyToHardware(
        robot: RobotHardware,
        intakeLauncher: IntakeLauncherSubsystem,
        cmd: ActuatorCommand
    ) {
        // Strictly lock feeder servos closed & intake off
        robot.nectarLauncherServo?.position = cmd.rightServoPos
        robot.pollenLauncherServo?.position = cmd.leftServoPos
        robot.intake?.power = 0.0
        robot.intake2?.power = 0.0

        // Apply updated PIDF coefficients whenever solved/updated
        if (cmd.nectarPidfToApply != null) {
            val g = cmd.nectarPidfToApply
            intakeLauncher.setNectarPIDF(g.p, g.i, g.d, g.f)
        }
        if (cmd.pollenPidfToApply != null) {
            val g = cmd.pollenPidfToApply
            intakeLauncher.setPollenPIDF(g.p, g.i, g.d, g.f)
        }

        val desiredMode = when (cmd.controlMode) {
            DriveControlMode.OPEN_LOOP_POWER -> DcMotor.RunMode.RUN_WITHOUT_ENCODER
            DriveControlMode.CLOSED_LOOP_VELOCITY -> DcMotor.RunMode.RUN_USING_ENCODER
        }

        if (lastAppliedHwMode != desiredMode) {
            if (selection.includesNectar || desiredMode == DcMotor.RunMode.RUN_USING_ENCODER) {
                robot.nectarLauncher?.mode = desiredMode
            }
            if (selection.includesPollen || desiredMode == DcMotor.RunMode.RUN_USING_ENCODER) {
                robot.pollenLauncher?.mode = desiredMode
            }
            if (desiredMode == DcMotor.RunMode.RUN_USING_ENCODER) {
                // Re-affirm PIDF coefficients after switching back to RUN_USING_ENCODER
                val nPidf = PIDFCoefficients(
                    IntakeLauncherSubsystem.NECTAR_P,
                    IntakeLauncherSubsystem.NECTAR_I,
                    IntakeLauncherSubsystem.NECTAR_D,
                    IntakeLauncherSubsystem.NECTAR_F
                )
                val pPidf = PIDFCoefficients(
                    IntakeLauncherSubsystem.POLLEN_P,
                    IntakeLauncherSubsystem.POLLEN_I,
                    IntakeLauncherSubsystem.POLLEN_D,
                    IntakeLauncherSubsystem.POLLEN_F
                )
                robot.nectarLauncher?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, nPidf)
                robot.pollenLauncher?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pPidf)
            }
            lastAppliedHwMode = desiredMode
        }

        if (desiredMode == DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            robot.nectarLauncher?.power = cmd.nectarOpenLoopPower
            robot.pollenLauncher?.power = cmd.pollenOpenLoopPower
            intakeLauncher.recordExternalActuatorState(0.0, 0.0, 0.0)
        } else {
            robot.nectarLauncher?.velocity = cmd.nectarTargetVelocity
            robot.pollenLauncher?.velocity = cmd.pollenTargetVelocity
            intakeLauncher.recordExternalActuatorState(
                cmd.nectarTargetVelocity,
                0.0,
                cmd.pollenTargetVelocity
            )
        }
        intakeLauncher.invalidateCommandCache()
    }

    private fun enterOpenLoopMax(nowSec: Double, nectarVel: Double, pollenVel: Double) {
        phase = Phase.OPEN_LOOP_MAX
        phaseStartSec = nowSec
        nectarTracker.clearSamples(nectarVel)
        pollenTracker.clearSamples(pollenVel)
    }

    private fun buildOpenLoopMaxCommand(elapsed: Double): ActuatorCommand {
        statusMessage = String.format(
            Locale.US,
            "Auto-Tune [1/4 Open-Loop Vmax]: %.2fs / %.2fs",
            elapsed,
            OPEN_LOOP_DURATION_SEC
        )
        return ActuatorCommand(
            phase = phase,
            isActive = true,
            controlMode = DriveControlMode.OPEN_LOOP_POWER,
            nectarOpenLoopPower = if (selection.includesNectar) 1.0 else 0.0,
            pollenOpenLoopPower = if (selection.includesPollen) 1.0 else 0.0,
            statusMessage = statusMessage
        )
    }

    private fun analyzeOpenLoopResponse(
        tracker: MotorChannelTracker,
        requestedTargetVel: Double,
        motorName: String
    ): String? {
        val samples = tracker.samples
        if (samples.size < 5) {
            return "$motorName insufficient encoder samples (${samples.size})"
        }

        val plateauStartSec = OPEN_LOOP_DURATION_SEC - OPEN_LOOP_PLATEAU_WINDOW_SEC
        val plateau = samples.filter { it.tSec >= plateauStartSec }
        val plateauList = if (plateau.isNotEmpty()) plateau else samples.takeLast(max(1, samples.size / 3))
        val vMax = plateauList.sumOf { it.vel } / plateauList.size.toDouble()
        if (!vMax.isFinite() || vMax < MIN_VALID_VMAX_TICKS_PER_SEC) {
            return String.format(
                Locale.US,
                "%s V_max=%.0f < %.0f ticks/s (check motor/encoder)",
                motorName,
                vMax,
                MIN_VALID_VMAX_TICKS_PER_SEC
            )
        }

        val v0 = tracker.startVel.coerceAtLeast(0.0)
        val span = (vMax - v0).coerceAtLeast(100.0)
        val v15 = v0 + 0.15 * span
        val v63 = v0 + 0.63212056 * span

        val t15 = findCrossingTimeSec(samples, v15) ?: 0.05
        val t63 = findCrossingTimeSec(samples, v63) ?: 0.35
        val tauSec = if (t63 > t15) {
            ((t63 - t15) / TAU_SPAN_FACTOR).coerceIn(0.08, 1.50)
        } else {
            0.35
        }

        val f0 = REV_HUB_FULL_SCALE_PWM / vMax
        val p0 = (f0 * (tauSec / 0.022)).coerceIn(100.0, 360.0)

        tracker.vMax = vMax
        tracker.tauSec = tauSec
        tracker.f0 = f0
        tracker.p0 = p0
        tracker.evalTargetVel = requestedTargetVel.coerceIn(900.0, (vMax * 0.88).coerceAtLeast(950.0))
        return null
    }

    private fun refineClosedLoopGains(tracker: MotorChannelTracker) {
        val samples = tracker.samples
        val target = tracker.evalTargetVel
        val startVel = tracker.startVel
        val stepSpan = (target - startVel).coerceAtLeast(50.0)

        var peakVel = target
        for (s in samples) {
            if (s.tSec >= 0.05 && s.vel > peakVel) {
                peakVel = s.vel
            }
        }
        val overshoot = (peakVel - target).coerceAtLeast(0.0)
        val rise90Target = startVel + 0.90 * stepSpan
        val rise90Sec = findCrossingTimeSec(samples, rise90Target) ?: STEP_EVAL_DURATION_SEC

        val steadyStart = STEP_EVAL_DURATION_SEC - STEP_STEADY_WINDOW_SEC
        val steadySamples = samples.filter { it.tSec >= steadyStart }.ifEmpty {
            samples.takeLast(max(1, samples.size / 3))
        }
        val steadyMean = steadySamples.sumOf { it.vel } / steadySamples.size.toDouble()
        val steadyErr = target - steadyMean
        val rippleVar = steadySamples.sumOf { val d = it.vel - steadyMean; d * d } / steadySamples.size.toDouble()
        val rippleRms = sqrt(rippleVar)

        // Exact steady-state PWM ratio at V_ss eliminates non-linear friction droop without integral windup
        val fRefined = if (steadyMean > 300.0) {
            val uSteadyPwm = tracker.f0 * target + tracker.p0 * steadyErr
            (uSteadyPwm / steadyMean).coerceIn(tracker.f0 * 0.82, tracker.f0 * 1.18)
        } else {
            (tracker.f0 + (tracker.p0 * steadyErr) / target).coerceIn(tracker.f0 * 0.82, tracker.f0 * 1.18)
        }

        val pRefined: Double
        val dRefined: Double
        if (overshoot > 35.0 || rippleRms > 22.0) {
            pRefined = (tracker.p0 * 0.78).coerceIn(80.0, 380.0)
            dRefined = (pRefined * 0.015).coerceIn(0.0, 6.0)
        } else if (overshoot < 8.0 && rippleRms < 10.0 && rise90Sec > 0.30) {
            pRefined = (tracker.p0 * 1.18).coerceIn(80.0, 380.0)
            dRefined = 0.0
        } else {
            pRefined = tracker.p0
            dRefined = 0.0
        }

        tracker.stepOvershoot = overshoot
        tracker.stepRise90Sec = rise90Sec
        tracker.f1 = round2(fRefined)
        tracker.p1 = round2(pRefined)
        tracker.d1 = round2(dRefined)
    }

    private fun computeFinalSteadyMetrics(tracker: MotorChannelTracker) {
        val samples = tracker.samples
        if (samples.isEmpty()) return
        val steadyStart = FINAL_VERIFY_DURATION_SEC - FINAL_VERIFY_WINDOW_SEC
        val window = samples.filter { it.tSec >= steadyStart }.ifEmpty { samples }
        val mean = window.sumOf { it.vel } / window.size.toDouble()
        val variance = window.sumOf { val d = it.vel - mean; d * d } / window.size.toDouble()
        tracker.finalSteadyError = tracker.evalTargetVel - mean
        tracker.finalRippleRms = sqrt(variance)
    }

    private fun findCrossingTimeSec(samples: List<TimeVelSample>, thresholdVel: Double): Double? {
        for (i in samples.indices) {
            val curr = samples[i]
            if (curr.vel >= thresholdVel) {
                if (i == 0) return curr.tSec
                val prev = samples[i - 1]
                val dv = curr.vel - prev.vel
                return if (abs(dv) > 1e-6) {
                    val frac = ((thresholdVel - prev.vel) / dv).coerceIn(0.0, 1.0)
                    prev.tSec + frac * (curr.tSec - prev.tSec)
                } else {
                    curr.tSec
                }
            }
        }
        return null
    }

    private fun buildCompletionSummary(): String {
        val parts = ArrayList<String>(2)
        solvedNectarGains?.let { g ->
            parts.add(
                String.format(
                    Locale.US,
                    "N(P=%.1f D=%.2f F=%.2f Vmax=%.0f err=%+.1f)",
                    g.p, g.d, g.f, g.vMaxTicksPerSec, g.finalSteadyErrorTicks
                )
            )
        }
        solvedPollenGains?.let { g ->
            parts.add(
                String.format(
                    Locale.US,
                    "P(P=%.1f D=%.2f F=%.2f Vmax=%.0f err=%+.1f)",
                    g.p, g.d, g.f, g.vMaxTicksPerSec, g.finalSteadyErrorTicks
                )
            )
        }
        return "DONE & SAVED: " + parts.joinToString(" | ")
    }
}
