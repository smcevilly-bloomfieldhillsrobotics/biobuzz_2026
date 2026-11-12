package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.teamcode.nextftc.NextCommand

class LaunchRoutineCommand(
    private val robot: RobotHardware,
    private val durationMs: Long,
    private val targetVelocity: Double? = null,
    private val minVelocity: Double? = null,
    private val velocitySupplier: (() -> Double)? = null,
    private val tagValidator: (() -> Boolean)? = null,
    private val onStatusUpdate: ((String) -> Unit)? = null,
    private val onStart: () -> Unit
) : NextCommand {

    private var startTimeMs = 0L
    private var phase1StartTimeMs = 0L
    private var phase = 0
    private var tagSeenInSpinup = false

    var isLaunching = false
        private set

    private val nectarTargetVelocity: Double
        get() = velocitySupplier?.invoke() ?: targetVelocity ?: IntakeLauncherSubsystem.AUTO_NECTAR_TARGET_VELOCITY

    private val pollenTargetVelocity: Double
        get() = velocitySupplier?.invoke()?.minus(30.0) ?: targetVelocity ?: IntakeLauncherSubsystem.AUTO_POLLEN_TARGET_VELOCITY

    private val nectarMinVelocity: Double
        get() = minVelocity ?: (nectarTargetVelocity - 15.0)

    private val pollenMinVelocity: Double
        get() = minVelocity ?: (pollenTargetVelocity - 15.0)

    companion object {
        const val LAUNCH_PULSE_MS = 200L // Hold launch position for 0.20 seconds
        const val REST_PULSE_MS = 100L   // Hold rest position for 0.10 seconds between shots
        const val CYCLE_MS = LAUNCH_PULSE_MS + REST_PULSE_MS // 300ms total per ball stroke
        const val TOTAL_SHOTS = 5        // Fire 5 ball strokes for good measure
    }

    override fun start() {
        startTimeMs = System.currentTimeMillis()
        phase1StartTimeMs = 0L
        phase = 0
        tagSeenInSpinup = (tagValidator == null)
        onStart()
        
        robot.nectarLauncher?.velocity = nectarTargetVelocity
        robot.pollenLauncher?.velocity = pollenTargetVelocity
        robot.intake?.power = 1.0
    }

    override fun execute() {
        val elapsed = System.currentTimeMillis() - startTimeMs

        // Continuously enforce target launcher motor velocities (Nectar = 1450, Pollen = 1420 RPM in Auto)
        robot.nectarLauncher?.velocity = nectarTargetVelocity
        robot.pollenLauncher?.velocity = pollenTargetVelocity

        // Continuously run intake the whole time the launch sequence is active
        robot.intake?.power = 1.0

        // Check if tag is seen within the window before servo activation
        if (tagValidator != null && tagValidator.invoke()) {
            tagSeenInSpinup = true
        }
        
        // Phase 0: Spin-up window (0 to 1000ms)
        if (phase == 0) {
            if (elapsed >= 1000L) {
                val nectarAtSpeed = (robot.nectarLauncher?.velocity ?: 0.0) >= nectarMinVelocity
                val pollenAtSpeed = (robot.pollenLauncher?.velocity ?: 0.0) >= pollenMinVelocity

                if (tagSeenInSpinup && nectarAtSpeed && pollenAtSpeed) {
                    phase = 1
                    phase1StartTimeMs = System.currentTimeMillis()
                    isLaunching = true
                    onStatusUpdate?.invoke("Flywheels ready & AprilTag confirmed! Launching 5 balls.")
                } else if (!tagSeenInSpinup) {
                    phase = 1
                    isLaunching = false
                    onStatusUpdate?.invoke("AprilTag NOT found! Aborting launch.")
                }
            }
        }

        // Phase 1: Pulsing Launch Window (0.20s Launch, 0.10s Rest per cycle)
        if (phase == 1) {
            val nectarAtSpeed = (robot.nectarLauncher?.velocity ?: 0.0) >= nectarMinVelocity
            val pollenAtSpeed = (robot.pollenLauncher?.velocity ?: 0.0) >= pollenMinVelocity

            if (isLaunching && phase1StartTimeMs > 0L) {
                val launchElapsed = System.currentTimeMillis() - phase1StartTimeMs
                val cycleTime = launchElapsed % CYCLE_MS

                // Servo moves to LAUNCH position for 0.20s (200ms), then REST position for 0.10s (100ms)
                // Continuously pulses as long as the launch command is active
                val isPushing = (cycleTime < LAUNCH_PULSE_MS)

                robot.leftLauncherServo?.position = if (isPushing && pollenAtSpeed) {
                    IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION
                } else {
                    IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
                }

                robot.rightLauncherServo?.position = if (isPushing && nectarAtSpeed) {
                    IntakeLauncherSubsystem.RIGHT_SERVO_LAUNCH_POSITION
                } else {
                    IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
                }
            } else {
                robot.leftLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
                robot.rightLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
            }
        }
    }

    override fun isFinished(): Boolean {
        // If durationMs is <= 0 or Long.MAX_VALUE, run continuously for the remainder of autonomous
        if (durationMs <= 0 || durationMs == Long.MAX_VALUE) {
            return false
        }
        val elapsed = System.currentTimeMillis() - startTimeMs
        return elapsed >= durationMs
    }

    override fun end(interrupted: Boolean) {
        isLaunching = false
        robot.nectarLauncher?.velocity = 0.0
        robot.pollenLauncher?.velocity = 0.0
        robot.intake?.power = 0.0
        robot.leftLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
        robot.rightLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
    }
}
