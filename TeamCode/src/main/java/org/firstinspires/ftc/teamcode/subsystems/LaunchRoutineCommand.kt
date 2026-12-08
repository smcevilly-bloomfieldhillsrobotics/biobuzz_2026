package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import org.firstinspires.ftc.teamcode.nextftc.NextCommand
import java.util.Locale
import kotlin.math.abs
import kotlin.math.sign

/**
 * Closed-loop Autonomous Flywheel Spin-Up, AprilTag Lock, and Ball Feed Command.
 *
 * Phase 0 (Spin-Up & Tag Lock):
 *   Spins both Nectar & Pollen flywheels toward [launcherTargetVelocity] while monitoring
 *   [tagValidator]. Once flywheels reach [launcherMinVelocity], [minSpinupMs] has elapsed,
 *   and [tagValidator] succeeds (or is null for blind fire), transitions immediately to Phase 1.
 *   - If [maxTagWaitMs] == Long.MAX_VALUE (`WAIT_IN_PLACE`): holds stationary with flywheels hot,
 *     feeder servos closed, and intake rollers paused after [intakeHoldSettleMs] until [tagValidator]
 *     confirms an upright alliance AprilTag!
 *   - If [maxTagWaitMs] expires first:
 *     - If [tagValidator] == null: launches blind anyway.
 *     - If [tagValidator] != null (`REROUTE`): aborts immediately ([abortedNoTag] = true)
 *       without wasting extra seconds sitting idle, allowing immediate opposite-side recovery!
 *
 * Phase 1 (Servo Open & Ball Feed):
 *   Latches both feeder servos open and runs dual intakes for [feedDurationMs] so all queued
 *   Pollen/Nectar balls feed cleanly into the spinning flywheels, then finishes crisply.
 */
class LaunchRoutineCommand(
    private val robot: RobotHardware? = null,
    private val durationMs: Long = 4500L,
    private val targetVelocity: Double? = null,
    private val minVelocity: Double? = null,
    private val velocitySupplier: (() -> Double)? = null,
    private val pollenTargetVelocity: Double? = null,
    private val pollenMinVelocity: Double? = null,
    private val pollenVelocitySupplier: (() -> Double)? = null,
    private val tagValidator: (() -> Boolean)? = null,
    private val onStatusUpdate: ((String) -> Unit)? = null,
    private val maxTagWaitMs: Long = 1000L,
    private val minSpinupMs: Long = 250L,
    private val feedDurationMs: Long = 2000L,
    private val requireLiveTagAtLaunch: Boolean = false,
    private val intakeHoldSettleMs: Long = Long.MAX_VALUE,
    private val clockMs: () -> Long = System::currentTimeMillis,
    private val measuredVelocitySupplier: (() -> Double)? = null,
    private val measuredPollenVelocitySupplier: (() -> Double)? = null,
    private val onActuatorState: ((targetVel: Double, intakeOn: Boolean, servosOpen: Boolean) -> Unit)? = null,
    private val aimErrorSupplier: (() -> Double?)? = null,
    private val angularVelocityDegPerSecSupplier: (() -> Double)? = null,
    private val maxAimSettleWaitMs: Long = AUTO_AIM_MAX_SETTLE_WAIT_MS,
    private val onAimTurnPower: ((Double) -> Unit)? = null,
    private val shootingIntakePowerSupplier: () -> Double = { IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER },
    private val enableEarlyBallCountExit: Boolean = false,
    private val expectedBallCount: Int = 4,
    private val ballDipThresholdTicks: Double = BALL_EXIT_DIP_THRESHOLD_TICKS,
    private val postAllBallsSteadyMs: Long = POST_ALL_BALLS_STEADY_MS,
    private val onStart: () -> Unit
) : NextCommand {

    companion object {
        const val AUTO_AIM_LOCK_TOLERANCE_DEG = 0.85
        const val AUTO_AIM_UNLOCK_TOLERANCE_DEG = 1.60
        const val AUTO_AIM_TRIM_TOLERANCE_DEG = AUTO_AIM_LOCK_TOLERANCE_DEG
        const val AUTO_AIM_LAUNCH_TOLERANCE_DEG = 1.75
        const val AUTO_AIM_MAX_SETTLE_WAIT_MS = 550L
        const val AUTO_AIM_MAX_ERROR_CLAMP_DEG = 18.0
        const val AUTO_AIM_MAX_TURN_POWER = 0.42
        const val BALL_EXIT_DIP_THRESHOLD_TICKS = 35.0
        const val POST_ALL_BALLS_STEADY_MS = 220L
        const val MIN_EARLY_EXIT_FEED_MS = 650L
    }

    private var startTimeMs = 0L
    private var phase1StartTimeMs = 0L
    private var aimSettleStartMs = -1L
    private var isAimLocked = false

    // Independent per-side ball-exit RPM dip detectors (Right = Nectar, Left = Pollen)
    private var nectarRollingPeakVel = 0.0
    private var inNectarExitDip = false
    private var pollenRollingPeakVel = 0.0
    private var inPollenExitDip = false
    private var steadyAfterAllBallsSinceMs = -1L

    var detectedBallExitsCount = 0
        private set
    private var phase = 0 // 0 = Spin-up & Tag Wait, 1 = Feeding/Launching, 2 = Aborted (No Tag)
    private var tagSeenInSpinup = false
    private var lastHoldStatusBucket = -1L

    var isLaunching = false
        private set

    /** True once the Right (Nectar) servo has hit speed & latched open for this launch. */
    var isNectarServoOpen = false
        private set

    /** True once the Left (Pollen) servo has hit speed & latched open for this launch. */
    var isPollenServoOpen = false
        private set

    var abortedNoTag = false
        private set

    private val nectarTargetVelocityResolved: Double
        get() = velocitySupplier?.invoke() ?: targetVelocity ?: IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY

    private val pollenTargetVelocityResolved: Double
        get() = pollenVelocitySupplier?.invoke()
            ?: pollenTargetVelocity
            ?: velocitySupplier?.invoke()
            ?: targetVelocity
            ?: IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY

    private val nectarMinVelocityResolved: Double
        get() = minVelocity ?: (nectarTargetVelocityResolved - IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS)

    private val pollenMinVelocityResolved: Double
        get() = pollenMinVelocity
            ?: if (pollenVelocitySupplier != null || pollenTargetVelocity != null) {
                pollenTargetVelocityResolved - IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS
            } else {
                nectarMinVelocityResolved
            }

    private val hasDistinctPollenSensor: Boolean
        get() = measuredPollenVelocitySupplier != null || robot?.pollenLauncher != null

    private val hasNectarSensor: Boolean
        get() = measuredVelocitySupplier != null || robot?.nectarLauncher != null

    private fun readMeasuredNectarVelocity(): Double {
        if (measuredVelocitySupplier != null) return measuredVelocitySupplier.invoke()
        return robot?.nectarLauncher?.velocity ?: 0.0
    }

    private fun readMeasuredPollenVelocity(fallbackNectarVel: Double): Double {
        if (measuredPollenVelocitySupplier != null) return measuredPollenVelocitySupplier.invoke()
        val hwPollen = robot?.pollenLauncher
        if (hwPollen != null) return hwPollen.velocity
        return fallbackNectarVel
    }

    override fun start() {
        startTimeMs = clockMs()
        phase1StartTimeMs = 0L
        aimSettleStartMs = -1L
        isAimLocked = false
        nectarRollingPeakVel = 0.0
        inNectarExitDip = false
        pollenRollingPeakVel = 0.0
        inPollenExitDip = false
        steadyAfterAllBallsSinceMs = -1L
        detectedBallExitsCount = 0
        phase = 0
        isLaunching = false
        isNectarServoOpen = false
        isPollenServoOpen = false
        abortedNoTag = false
        lastHoldStatusBucket = -1L
        tagSeenInSpinup = (tagValidator == null)
        onStart()

        val nectarVel = nectarTargetVelocityResolved
        val pollenVel = pollenTargetVelocityResolved
        val feedPowerMag = shootingIntakePowerSupplier().coerceIn(0.1, 1.0)
        robot?.nectarLauncher?.velocity = nectarVel
        robot?.pollenLauncher?.velocity = pollenVel
        robot?.intake?.power = -feedPowerMag
        robot?.intake2?.power = feedPowerMag
        onActuatorState?.invoke(nectarVel, true, false)
    }

    override fun execute() {
        val now = clockMs()
        val elapsed = now - startTimeMs
        val nectarTargetVel = nectarTargetVelocityResolved
        val pollenTargetVel = pollenTargetVelocityResolved

        val measuredNectarVel = readMeasuredNectarVelocity()
        val measuredPollenVel = readMeasuredPollenVelocity(measuredNectarVel)
        val nectarMinVel = nectarMinVelocityResolved
        val pollenMinVel = pollenMinVelocityResolved

        val nectarAtSpeed = !hasNectarSensor || measuredNectarVel >= nectarMinVel
        val pollenAtSpeed = !hasDistinctPollenSensor || measuredPollenVel >= pollenMinVel

        val tagVisibleNow = tagValidator?.invoke() ?: true
        if (tagVisibleNow) {
            tagSeenInSpinup = true
        }
        val liveAimErr = aimErrorSupplier?.invoke()
        if (liveAimErr != null) {
            val absErr = abs(liveAimErr)
            if (isAimLocked) {
                if (absErr > AUTO_AIM_UNLOCK_TOLERANCE_DEG) {
                    isAimLocked = false
                }
            } else if (absErr <= AUTO_AIM_LOCK_TOLERANCE_DEG) {
                isAimLocked = true
            }
        }

        val tagConfirmed = if (requireLiveTagAtLaunch) tagVisibleNow else tagSeenInSpinup

        if (phase == 0) {
            val eitherAtSpeed = (hasNectarSensor && nectarAtSpeed) || (hasDistinctPollenSensor && pollenAtSpeed) || (!hasNectarSensor && !hasDistinctPollenSensor)
            if (tagConfirmed && eitherAtSpeed && elapsed >= minSpinupMs) {
                if (aimSettleStartMs < 0L) {
                    aimSettleStartMs = now
                }
                val settleElapsed = now - aimSettleStartMs
                val aimSettled = liveAimErr == null ||
                    isAimLocked ||
                    (settleElapsed >= 180L && abs(liveAimErr) <= AUTO_AIM_LAUNCH_TOLERANCE_DEG) ||
                    maxAimSettleWaitMs <= 0L ||
                    settleElapsed >= maxAimSettleWaitMs
                if (aimSettled) {
                    // Latch open each side ONLY once its own motor reaches target speed
                    if (nectarAtSpeed) isNectarServoOpen = true
                    if (pollenAtSpeed) isPollenServoOpen = true

                    if (isNectarServoOpen && isPollenServoOpen) {
                        phase = 1
                        phase1StartTimeMs = now
                        isLaunching = true
                        onStatusUpdate?.invoke(
                            String.format(
                                Locale.US,
                                "Launchers @ N:%.0f / P:%.0f & AprilTag locked! Launching elements.",
                                nectarTargetVel,
                                pollenTargetVel
                            )
                        )
                    }
                }
            } else if (maxTagWaitMs < Long.MAX_VALUE && elapsed >= maxTagWaitMs) {
                if (tagValidator == null) {
                    // Blind-fire mode (AprilTagMode.OFF): latch sides that hit speed (or force after spin-up grace)
                    if (nectarAtSpeed) isNectarServoOpen = true
                    if (pollenAtSpeed) isPollenServoOpen = true
                    val graceExpired = elapsed >= maxTagWaitMs + maxAimSettleWaitMs.coerceAtLeast(250L)
                    if ((isNectarServoOpen && isPollenServoOpen) || graceExpired) {
                        if (graceExpired) {
                            if (nectarAtSpeed || !hasNectarSensor) isNectarServoOpen = true
                            if (pollenAtSpeed || !hasDistinctPollenSensor) isPollenServoOpen = true
                        }
                        phase = 1
                        phase1StartTimeMs = now
                        isLaunching = true
                        onStatusUpdate?.invoke(
                            String.format(Locale.US, "Blind-launching @ N:%.0f / P:%.0f!", nectarTargetVel, pollenTargetVel)
                        )
                    }
                } else if (tagConfirmed) {
                    if (nectarAtSpeed) isNectarServoOpen = true
                    if (pollenAtSpeed) isPollenServoOpen = true
                    // Tag WAS seen, still finishing spin-up or aim settle: grant up to maxAimSettleWaitMs grace
                    if (elapsed >= maxTagWaitMs + maxAimSettleWaitMs.coerceAtLeast(250L)) {
                        phase = 1
                        phase1StartTimeMs = now
                        isLaunching = true
                        onStatusUpdate?.invoke(
                            String.format(Locale.US, "Launching elements @ N:%.0f / P:%.0f!", nectarTargetVel, pollenTargetVel)
                        )
                    }
                } else {
                    // Strict AprilTag required and missing: abort immediately for fast recovery!
                    phase = 2
                    isLaunching = false
                    isNectarServoOpen = false
                    isPollenServoOpen = false
                    abortedNoTag = true
                    onStatusUpdate?.invoke("AprilTag NOT found after ${maxTagWaitMs}ms! Aborting launch.")
                }
            } else if (tagValidator != null && !tagConfirmed && elapsed >= 1_000L) {
                val bucket = elapsed / 500L
                if (bucket != lastHoldStatusBucket) {
                    lastHoldStatusBucket = bucket
                    onStatusUpdate?.invoke(
                        String.format(Locale.US, "Waiting in place for upright AprilTag (%.1fs)...", elapsed / 1000.0)
                    )
                }
            }
        }

        // In Phase 1, if one side hadn't yet finished spinning up before grace timeout, still latch it open once it hits speed!
        if (phase == 1) {
            if (!isNectarServoOpen && nectarAtSpeed) isNectarServoOpen = true
            if (!isPollenServoOpen && pollenAtSpeed) isPollenServoOpen = true
        }

        if (phase == 1 && enableEarlyBallCountExit) {
            // Monitor Right (Nectar) barrel RPM dips
            if (measuredNectarVel > nectarRollingPeakVel) {
                nectarRollingPeakVel = measuredNectarVel
            }
            val nectarRecoveryVel = nectarMinVel - 10.0
            if (!inNectarExitDip) {
                if (nectarRollingPeakVel >= nectarRecoveryVel &&
                    (nectarRollingPeakVel - measuredNectarVel) >= ballDipThresholdTicks
                ) {
                    inNectarExitDip = true
                    detectedBallExitsCount++
                    steadyAfterAllBallsSinceMs = -1L
                }
            } else if (measuredNectarVel >= nectarRecoveryVel) {
                inNectarExitDip = false
                nectarRollingPeakVel = measuredNectarVel
            }

            // Monitor Left (Pollen) barrel RPM dips independently when a separate Pollen motor is present
            val pollenRecoveryVel = pollenMinVel - 10.0
            if (hasDistinctPollenSensor) {
                if (measuredPollenVel > pollenRollingPeakVel) {
                    pollenRollingPeakVel = measuredPollenVel
                }
                if (!inPollenExitDip) {
                    if (pollenRollingPeakVel >= pollenRecoveryVel &&
                        (pollenRollingPeakVel - measuredPollenVel) >= ballDipThresholdTicks
                    ) {
                        inPollenExitDip = true
                        detectedBallExitsCount++
                        steadyAfterAllBallsSinceMs = -1L
                    }
                } else if (measuredPollenVel >= pollenRecoveryVel) {
                    inPollenExitDip = false
                    pollenRollingPeakVel = measuredPollenVel
                }
            }

            val bothSteady = !inNectarExitDip && measuredNectarVel >= nectarRecoveryVel &&
                (!hasDistinctPollenSensor || (!inPollenExitDip && measuredPollenVel >= pollenRecoveryVel))

            if (bothSteady && detectedBallExitsCount >= expectedBallCount) {
                if (steadyAfterAllBallsSinceMs < 0L) {
                    steadyAfterAllBallsSinceMs = now
                }
            } else {
                steadyAfterAllBallsSinceMs = -1L
            }
        }

        val anyServoOpen = (phase != 2) && (isNectarServoOpen || isPollenServoOpen)
        val runIntake = when (phase) {
            1 -> true
            0 -> anyServoOpen || elapsed < intakeHoldSettleMs
            else -> false
        }

        val feedPowerMag = shootingIntakePowerSupplier().coerceIn(0.1, 1.0)
        val cmdIntakePower = if (runIntake) -feedPowerMag else 0.0
        robot?.nectarLauncher?.velocity = nectarTargetVel
        robot?.pollenLauncher?.velocity = pollenTargetVel
        robot?.intake?.power = cmdIntakePower
        robot?.intake2?.power = -cmdIntakePower

        robot?.nectarLauncherServo?.position = if (phase != 2 && isNectarServoOpen) {
            IntakeLauncherSubsystem.RIGHT_SERVO_LAUNCH_POSITION
        } else {
            IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
        }
        robot?.pollenLauncherServo?.position = if (phase != 2 && isPollenServoOpen) {
            IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION
        } else {
            IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
        }

        if (aimErrorSupplier != null && onAimTurnPower != null) {
            val angVelDegPerSec = angularVelocityDegPerSecSupplier?.invoke() ?: 0.0
            val turnPower = if (liveAimErr != null && !isAimLocked) {
                val clamped = liveAimErr.coerceIn(-AUTO_AIM_MAX_ERROR_CLAMP_DEG, AUTO_AIM_MAX_ERROR_CLAMP_DEG)
                val pTerm = -clamped * DriverControls.KP
                val dTerm = -angVelDegPerSec * DriverControls.KD
                val fTerm = -sign(clamped) * (DriverControls.KF * 0.85)
                (pTerm + dTerm + fTerm).coerceIn(-AUTO_AIM_MAX_TURN_POWER, AUTO_AIM_MAX_TURN_POWER)
            } else {
                0.0
            }
            onAimTurnPower.invoke(turnPower)
        }
        onActuatorState?.invoke(nectarTargetVel, runIntake, anyServoOpen)
    }

    override fun isFinished(): Boolean {
        if (phase == 2) return true // Aborted due to missing AprilTag: exit immediately!
        val now = clockMs()
        if (phase == 1) {
            val phase1Elapsed = now - phase1StartTimeMs
            if (phase1Elapsed >= feedDurationMs) return true
            if (enableEarlyBallCountExit &&
                phase1Elapsed >= MIN_EARLY_EXIT_FEED_MS &&
                detectedBallExitsCount >= expectedBallCount &&
                steadyAfterAllBallsSinceMs >= 0L &&
                (now - steadyAfterAllBallsSinceMs) >= postAllBallsSteadyMs
            ) {
                return true
            }
            return false
        }
        if (durationMs <= 0L || durationMs == Long.MAX_VALUE) return false
        return (now - startTimeMs) >= durationMs
    }

    override fun end(interrupted: Boolean) {
        isLaunching = false
        isNectarServoOpen = false
        isPollenServoOpen = false
        robot?.nectarLauncher?.velocity = 0.0
        robot?.pollenLauncher?.velocity = 0.0
        robot?.intake?.power = 0.0
        robot?.intake2?.power = 0.0
        robot?.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
        robot?.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
        onAimTurnPower?.invoke(0.0)
        onActuatorState?.invoke(0.0, false, false)
    }
}
