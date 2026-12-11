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
    private val loweredTagDetectedSupplier: (() -> Boolean)? = null,
    private val confirmedLoweredAbortMs: Long = CONFIRMED_LOWERED_TAG_ABORT_MS,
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
        const val CONFIRMED_LOWERED_TAG_ABORT_MS = 220L
    }

    private var startTimeMs = 0L
    private var phase1StartTimeMs = 0L
    private var aimSettleStartMs = -1L
    private var isAimLocked = false

    private var nectarRollingPeakVel = 0.0
    private var inNectarExitDip = false
    private var pollenRollingPeakVel = 0.0
    private var inPollenExitDip = false
    private var steadyAfterAllBallsSinceMs = -1L

    private val sharedFlywheelController = IntakeLauncherSubsystem.SharedFlywheelController()

    var detectedBallExitsCount = 0
        private set
    private var phase = 0 // 0 = Spin-up & Tag Wait, 1 = Feeding/Launching, 2 = Aborted (No Tag)
    private var tagSeenInSpinup = false
    private var loweredTagSeenSinceMs = -1L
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

    private val sharedTargetVelocityResolved: Double
        get() = pollenVelocitySupplier?.invoke()
            ?: velocitySupplier?.invoke()
            ?: pollenTargetVelocity
            ?: targetVelocity
            ?: IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY

    private val sharedMinVelocityResolved: Double
        get() = pollenMinVelocity
            ?: minVelocity
            ?: (sharedTargetVelocityResolved - IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS)

    private val hasPollenSensor: Boolean
        get() = measuredPollenVelocitySupplier != null || measuredVelocitySupplier != null || robot?.pollenLauncher != null

    private fun readMeasuredPollenVelocity(): Double {
        if (measuredPollenVelocitySupplier != null) return measuredPollenVelocitySupplier.invoke()
        if (measuredVelocitySupplier != null) return measuredVelocitySupplier.invoke()
        return robot?.pollenLauncher?.velocity ?: 0.0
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
        loweredTagSeenSinceMs = -1L
        lastHoldStatusBucket = -1L
        tagSeenInSpinup = (tagValidator == null)
        sharedFlywheelController.reset()
        onStart()

        val targetVel = sharedTargetVelocityResolved
        val measuredVel = readMeasuredPollenVelocity()
        val feedPowerMag = shootingIntakePowerSupplier().coerceIn(0.1, 1.0)
        sharedFlywheelController.applyVelocity(
            robot = robot,
            targetVelocity = targetVel,
            measuredVelOverride = measuredVel
        )
        robot?.intake?.power = -feedPowerMag
        robot?.intake2?.power = feedPowerMag
        onActuatorState?.invoke(targetVel, true, false)
    }

    override fun execute() {
        val now = clockMs()
        val elapsed = now - startTimeMs
        val targetVel = sharedTargetVelocityResolved
        val measuredPollenVel = readMeasuredPollenVelocity()
        val minVel = sharedMinVelocityResolved

        val flywheelAtSpeed = !hasPollenSensor || measuredPollenVel >= minVel

        val tagVisibleNow = tagValidator?.invoke() ?: true
        if (tagVisibleNow) {
            tagSeenInSpinup = true
            loweredTagSeenSinceMs = -1L
        } else if (loweredTagDetectedSupplier?.invoke() == true) {
            if (loweredTagSeenSinceMs < 0L) {
                loweredTagSeenSinceMs = now
            }
        } else {
            loweredTagSeenSinceMs = -1L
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
            if (tagConfirmed && flywheelAtSpeed && elapsed >= minSpinupMs) {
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
                    isNectarServoOpen = true
                    isPollenServoOpen = true
                    phase = 1
                    phase1StartTimeMs = now
                    isLaunching = true
                    onStatusUpdate?.invoke(
                        String.format(
                            Locale.US,
                            "Flywheel @ %.0f (Pollen enc) & AprilTag locked! Launching elements.",
                            targetVel
                        )
                    )
                }
            } else if (maxTagWaitMs < Long.MAX_VALUE && elapsed >= maxTagWaitMs) {
                if (tagValidator == null) {
                    val graceExpired = elapsed >= maxTagWaitMs + maxAimSettleWaitMs.coerceAtLeast(250L)
                    if (flywheelAtSpeed || graceExpired) {
                        isNectarServoOpen = true
                        isPollenServoOpen = true
                        phase = 1
                        phase1StartTimeMs = now
                        isLaunching = true
                        onStatusUpdate?.invoke(
                            String.format(Locale.US, "Blind-launching @ %.0f (Pollen enc)!", targetVel)
                        )
                    }
                } else if (tagConfirmed) {
                    if (flywheelAtSpeed || elapsed >= maxTagWaitMs + maxAimSettleWaitMs.coerceAtLeast(250L)) {
                        isNectarServoOpen = true
                        isPollenServoOpen = true
                        phase = 1
                        phase1StartTimeMs = now
                        isLaunching = true
                        onStatusUpdate?.invoke(
                            String.format(Locale.US, "Launching elements @ %.0f (Pollen enc)!", targetVel)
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
            } else if (tagValidator != null &&
                !tagConfirmed &&
                maxTagWaitMs < Long.MAX_VALUE &&
                confirmedLoweredAbortMs > 0L &&
                loweredTagSeenSinceMs >= 0L &&
                (now - loweredTagSeenSinceMs) >= confirmedLoweredAbortMs
            ) {
                // Camera positively confirmed the alliance Hive face is TIPPED_DOWN (not occluded): reroute immediately!
                phase = 2
                isLaunching = false
                isNectarServoOpen = false
                isPollenServoOpen = false
                abortedNoTag = true
                onStatusUpdate?.invoke("Hive face confirmed TIPPED_DOWN (${now - loweredTagSeenSinceMs}ms)! Fast-rerouting.")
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

        if (phase == 1 && enableEarlyBallCountExit) {
            // Monitor shared flywheel RPM dips strictly from the single Pollen encoder
            val recoveryVel = minVel - 10.0
            if (measuredPollenVel > pollenRollingPeakVel) {
                pollenRollingPeakVel = measuredPollenVel
            }
            if (!inPollenExitDip) {
                if (pollenRollingPeakVel >= recoveryVel &&
                    (pollenRollingPeakVel - measuredPollenVel) >= ballDipThresholdTicks
                ) {
                    inPollenExitDip = true
                    detectedBallExitsCount++
                    steadyAfterAllBallsSinceMs = -1L
                }
            } else if (measuredPollenVel >= recoveryVel) {
                inPollenExitDip = false
                pollenRollingPeakVel = measuredPollenVel
            }

            val steady = !inPollenExitDip && measuredPollenVel >= recoveryVel
            if (steady && detectedBallExitsCount >= expectedBallCount) {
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
        sharedFlywheelController.applyVelocity(
            robot = robot,
            targetVelocity = targetVel,
            measuredVelOverride = measuredPollenVel
        )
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
        onActuatorState?.invoke(targetVel, runIntake, anyServoOpen)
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
        sharedFlywheelController.stop(robot)
        robot?.intake?.power = 0.0
        robot?.intake2?.power = 0.0
        robot?.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
        robot?.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
        onAimTurnPower?.invoke(0.0)
        onActuatorState?.invoke(0.0, false, false)
    }
}
