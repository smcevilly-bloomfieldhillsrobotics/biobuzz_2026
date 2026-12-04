package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.teamcode.nextftc.NextCommand

/**
 * Closed-loop Autonomous Flywheel Spin-Up, AprilTag Lock, and Ball Feed Command.
 *
 * Phase 0 (Spin-Up & Tag Lock):
 *   Spins both Nectar & Pollen flywheels toward [launcherTargetVelocity] while monitoring
 *   [tagValidator]. Once flywheels reach [launcherMinVelocity], [minSpinupMs] has elapsed,
 *   and [tagValidator] succeeds (or is null for blind fire), transitions immediately to Phase 1.
 *   If [maxTagWaitMs] expires first:
 *   - If [tagValidator] == null: launches blind anyway.
 *   - If [tagValidator] != null (Strict AprilTag Mode): aborts immediately ([abortedNoTag] = true)
 *     without wasting extra seconds sitting idle, allowing immediate opposite-side recovery!
 *
 * Phase 1 (Servo Open & Ball Feed):
 *   Latches both feeder servos open for [feedDurationMs] so all queued Pollen/Nectar balls
 *   feed cleanly through the dual intakes into the spinning flywheels, then finishes crisply.
 */
class LaunchRoutineCommand(
    private val robot: RobotHardware? = null,
    private val durationMs: Long = 3500L,
    private val targetVelocity: Double? = null,
    private val minVelocity: Double? = null,
    private val velocitySupplier: (() -> Double)? = null,
    private val tagValidator: (() -> Boolean)? = null,
    private val onStatusUpdate: ((String) -> Unit)? = null,
    private val maxTagWaitMs: Long = 2000L,
    private val minSpinupMs: Long = 700L,
    private val feedDurationMs: Long = 1500L,
    private val clockMs: () -> Long = System::currentTimeMillis,
    private val measuredVelocitySupplier: (() -> Double)? = null,
    private val onActuatorState: ((targetVel: Double, intakeOn: Boolean, servosOpen: Boolean) -> Unit)? = null,
    private val onStart: () -> Unit
) : NextCommand {

    private var startTimeMs = 0L
    private var phase1StartTimeMs = 0L
    private var phase = 0 // 0 = Spin-up & Tag Wait, 1 = Feeding/Launching, 2 = Aborted (No Tag)
    private var tagSeenInSpinup = false

    var isLaunching = false
        private set

    var abortedNoTag = false
        private set

    private val launcherTargetVelocity: Double
        get() = velocitySupplier?.invoke() ?: targetVelocity ?: IntakeLauncherSubsystem.TARGET_VELOCITY

    private val launcherMinVelocity: Double
        get() = minVelocity ?: (launcherTargetVelocity - IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS)

    private fun readMeasuredVelocity(): Double {
        if (measuredVelocitySupplier != null) return measuredVelocitySupplier.invoke()
        return robot?.launcherMotor?.velocity ?: 0.0
    }

    override fun start() {
        startTimeMs = clockMs()
        phase1StartTimeMs = 0L
        phase = 0
        isLaunching = false
        abortedNoTag = false
        tagSeenInSpinup = (tagValidator == null)
        onStart()

        val targetVel = launcherTargetVelocity
        robot?.launcherMotor?.velocity = targetVel
        robot?.pollenLauncher?.velocity = targetVel
        robot?.intake?.power = -1.0
        robot?.intake2?.power = 1.0
        onActuatorState?.invoke(targetVel, true, false)
    }

    override fun execute() {
        val now = clockMs()
        val elapsed = now - startTimeMs
        val targetVel = launcherTargetVelocity

        robot?.launcherMotor?.velocity = targetVel
        robot?.pollenLauncher?.velocity = targetVel
        robot?.intake?.power = -1.0
        robot?.intake2?.power = 1.0

        if (tagValidator != null && tagValidator.invoke()) {
            tagSeenInSpinup = true
        }

        if (phase == 0) {
            val launcherAtSpeed = readMeasuredVelocity() >= launcherMinVelocity

            if (tagSeenInSpinup && launcherAtSpeed && elapsed >= minSpinupMs) {
                phase = 1
                phase1StartTimeMs = now
                isLaunching = true
                onStatusUpdate?.invoke("Flywheel ready & AprilTag confirmed! Launching elements.")
            } else if (elapsed >= maxTagWaitMs) {
                if (tagValidator == null || tagSeenInSpinup) {
                    // Either blind-fire mode, or tag was seen while flywheel finished spinning up
                    phase = 1
                    phase1StartTimeMs = now
                    isLaunching = true
                    onStatusUpdate?.invoke("Launching elements!")
                } else {
                    // Strict AprilTag required and missing: abort immediately for fast recovery!
                    phase = 2
                    isLaunching = false
                    abortedNoTag = true
                    onStatusUpdate?.invoke("AprilTag NOT found after ${maxTagWaitMs}ms! Aborting launch.")
                }
            }
        }

        val servosOpen = (phase == 1 && isLaunching)
        if (servosOpen) {
            robot?.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_LAUNCH_POSITION
            robot?.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION
        } else {
            robot?.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
            robot?.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
        }
        onActuatorState?.invoke(targetVel, true, servosOpen)
    }

    override fun isFinished(): Boolean {
        if (phase == 2) return true // Aborted due to missing AprilTag: exit immediately!
        if (durationMs <= 0L || durationMs == Long.MAX_VALUE) return false

        val now = clockMs()
        if (phase == 1) {
            return (now - phase1StartTimeMs) >= feedDurationMs
        }
        return (now - startTimeMs) >= durationMs
    }

    override fun end(interrupted: Boolean) {
        isLaunching = false
        robot?.launcherMotor?.velocity = 0.0
        robot?.pollenLauncher?.velocity = 0.0
        robot?.intake?.power = 0.0
        robot?.intake2?.power = 0.0
        robot?.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
        robot?.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
        onActuatorState?.invoke(0.0, false, false)
    }
}
