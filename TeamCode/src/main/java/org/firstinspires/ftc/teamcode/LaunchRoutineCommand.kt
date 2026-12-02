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

    // Unified single launcher target velocity
    private val launcherTargetVelocity: Double
        get() = velocitySupplier?.invoke() ?: targetVelocity ?: IntakeLauncherSubsystem.TARGET_VELOCITY

    private val launcherMinVelocity: Double
        get() = minVelocity ?: (launcherTargetVelocity - IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS)

    override fun start() {
        startTimeMs = System.currentTimeMillis()
        phase1StartTimeMs = 0L
        phase = 0
        tagSeenInSpinup = (tagValidator == null)
        onStart()
        
        robot.launcherMotor?.velocity = launcherTargetVelocity
        robot.pollenLauncher?.velocity = launcherTargetVelocity
        robot.intake?.power = -1.0
        robot.intake2?.power = 1.0
    }

    override fun execute() {
        val elapsed = System.currentTimeMillis() - startTimeMs

        // Continuously enforce target launcher motor velocity on BOTH launcher motors
        robot.launcherMotor?.velocity = launcherTargetVelocity
        robot.pollenLauncher?.velocity = launcherTargetVelocity

        // Continuously run dual intakes the whole time the launch sequence is active (feeding forward into launcher)
        robot.intake?.power = -1.0
        robot.intake2?.power = 1.0

        // Check if tag is seen within the window before servo activation
        if (tagValidator != null && tagValidator.invoke()) {
            tagSeenInSpinup = true
        }
        
        // Phase 0: Spin-up window & wait for Tag
        if (phase == 0) {
            val launcherAtSpeed = (robot.launcherMotor?.velocity ?: 0.0) >= launcherMinVelocity
            
            // Wait up to (durationMs - 4000ms) for the tag to appear, minimum 1000ms
            val maxWaitTimeMs = (durationMs - 4000L).coerceAtLeast(1000L)
            
            if (tagSeenInSpinup && launcherAtSpeed && elapsed >= 1000L) {
                phase = 1
                phase1StartTimeMs = System.currentTimeMillis()
                isLaunching = true
                onStatusUpdate?.invoke("Flywheel ready & AprilTag confirmed! Launching elements.")
            } else if (elapsed >= maxWaitTimeMs) {
                // Time's up! Either shoot blind or abort based on the strictness of the caller
                phase = 1
                phase1StartTimeMs = System.currentTimeMillis()
                
                if (tagValidator == null) {
                    isLaunching = true // If no tag requirement, shoot blind anyway
                    onStatusUpdate?.invoke("Max wait time reached. Launching blind!")
                } else {
                    isLaunching = false // Abort if a tag is strictly required but still missing
                    onStatusUpdate?.invoke("AprilTag NOT found after wait timeout! Aborting launch.")
                }
            }
        }

        // Phase 1: Open servos at all times while launching in autonomous
        if (phase == 1) {
            // Latch the servos open once isLaunching is true. This mimics the TeleOp logic 
            // and prevents the servos from "fluttering" back and forth or being delayed 
            // when the flywheel speed naturally dips upon contact with a game element.
            if (isLaunching) {
                robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.SERVO_LAUNCH_POSITION
                robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION
            } else {
                robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.SERVO_REST_POSITION
                robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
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
        robot.launcherMotor?.velocity = 0.0
        robot.pollenLauncher?.velocity = 0.0
        robot.intake?.power = 0.0
        robot.intake2?.power = 0.0
        robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.SERVO_REST_POSITION
        robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
    }
}
