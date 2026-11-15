/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.PIDFCoefficients

import org.firstinspires.ftc.teamcode.nextftc.NextSubsystem

@Config
class IntakeLauncherSubsystem(private val robot: RobotHardware) : NextSubsystem() {

    companion object {
        /**
         * The SINGLE master target velocity for the launcher flywheel at base distance (24").
         * Tunable live via FTC Dashboard (http://192.168.43.1:8080/dash) or Gamepad D-Pad.
         * Default: 1350.0 ticks/sec (yields exactly 1650 ticks/sec at 60").
         */
        @JvmField var TARGET_VELOCITY = 1350.0
        const val MIN_VELOCITY_TOLERANCE_TICKS = 15.0

        val MIN_VELOCITY: Double get() = TARGET_VELOCITY - MIN_VELOCITY_TOLERANCE_TICKS

        // Reference distance for distance-based velocity scaling (Base 24")
        @JvmField var BASE_DISTANCE_INCHES = 24.0
        // Velocity scales exactly +200 ticks/sec for every 24 inches of distance (8.333 ticks/in)
        @JvmField var VELOCITY_STEP_TICKS = 200.0
        @JvmField var DISTANCE_SCALE_STEP_INCHES = 24.0

        /**
         * Calculates scaled launcher target velocity based on distance from AprilTag.
         * Linear curve: 1350 at 24", 1450 at 36", 1650 at 60" (+200 ticks/sec per 24" / ~8.333 ticks/in).
         */
        @JvmStatic
        fun getDistanceScaledVelocity(baseVelocity: Double = TARGET_VELOCITY, distanceInches: Double): Double {
            if (distanceInches <= 0.0) return baseVelocity
            val slope = VELOCITY_STEP_TICKS / DISTANCE_SCALE_STEP_INCHES
            val vel = baseVelocity + (distanceInches - BASE_DISTANCE_INCHES) * slope
            return vel.coerceIn(1000.0, 2400.0)
        }

        // Launcher Velocity Closed-Loop PIDF Coefficients (tunable live via Dashboard)
        @JvmField var LAUNCHER_P = 80.0
        @JvmField var LAUNCHER_I = 0.0
        @JvmField var LAUNCHER_D = 0.0
        @JvmField var LAUNCHER_F = 12.5

        @JvmField var SERVO_PULSE_DURATION_MS = 200L
        
        // Feeder Servo Positions: Rest at 0.5, Launch / Open at 0.15
        @JvmField var SERVO_REST_POSITION = 0.5
        @JvmField var SERVO_LAUNCH_POSITION = 0.15

        val RIGHT_SERVO_REST_POSITION: Double get() = SERVO_REST_POSITION
        val RIGHT_SERVO_LAUNCH_POSITION: Double get() = SERVO_LAUNCH_POSITION
        val LEFT_SERVO_REST_POSITION: Double get() = 0.15
        val LEFT_SERVO_LAUNCH_POSITION: Double get() = 0.5
    }

    var intakePower: Double = 0.0
        private set

    init {
        robot.launcherServo?.position = SERVO_REST_POSITION
        applyPIDFCoefficients()
    }

    fun applyPIDFCoefficients() {
        val pidf = PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F)
        robot.launcherMotor?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf)
        robot.pollenLauncher?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf)
    }

    fun adjustVelocity(delta: Double) {
        TARGET_VELOCITY = (TARGET_VELOCITY + delta).coerceIn(800.0, 2200.0)
    }

    fun adjustNectarLauncherVelocity(delta: Double) = adjustVelocity(delta)
    fun adjustPollenLauncherVelocity(delta: Double) = adjustVelocity(delta)
    fun adjustLauncher1Velocity(delta: Double) = adjustVelocity(delta)
    fun adjustLauncher2Velocity(delta: Double) = adjustVelocity(delta)

    fun adjustPulseDuration(deltaMs: Long) {
        SERVO_PULSE_DURATION_MS = (SERVO_PULSE_DURATION_MS + deltaMs).coerceAtLeast(5L)
    }

    fun adjustLaunchPosition(delta: Double) {
        SERVO_LAUNCH_POSITION = (SERVO_LAUNCH_POSITION + delta).coerceIn(0.0, 1.0)
    }

    private var lastP = LAUNCHER_P
    private var lastI = LAUNCHER_I
    private var lastD = LAUNCHER_D
    private var lastF = LAUNCHER_F

    /**
     * Updates intake and launcher controls:
     * - [spinUpLaunchers] (Button A): Spins Nectar & Pollen launchers up to target velocity
     * - [nectarTrigger] (Right Trigger): Fires Nectar launcher (Right Launcher) servo for 200ms upon trigger press
     * - [pollenTrigger] (Left Trigger): Fires Pollen launcher (Left Launcher) servo for 200ms upon trigger press
     * - [rightBumper]: Intake forward
     * - [leftBumper]: Reverse intake and launcher feed servos (unjam)
     */
    fun update(
        spinUpLaunchers: Boolean,
        nectarTrigger: Float,
        pollenTrigger: Float,
        rightBumper: Boolean,
        leftBumper: Boolean
    ) {
        // Sync live PIDF changes made via FTC Dashboard
        if (LAUNCHER_P != lastP || LAUNCHER_I != lastI || LAUNCHER_D != lastD || LAUNCHER_F != lastF) {
            applyPIDFCoefficients()
            lastP = LAUNCHER_P
            lastI = LAUNCHER_I
            lastD = LAUNCHER_D
            lastF = LAUNCHER_F
        }

        // 1. Single Launcher Spin Up via Button A
        val currentTarget = if (spinUpLaunchers) TARGET_VELOCITY else 0.0
        robot.launcherMotor?.velocity = currentTarget
        robot.pollenLauncher?.velocity = currentTarget

        // 2. Dual Intake Motor Control (Intake 2 runs at opposite power of Intake 1)
        intakePower = when {
            rightBumper -> 1.0
            leftBumper -> -1.0
            else -> 0.0
        }
        robot.intake?.power = intakePower
        robot.intake2?.power = -intakePower

        // 3. Single Feeder Servo Control (Either trigger pressed -> Open/Launch position)
        val triggerPressed = nectarTrigger > 0.1f || pollenTrigger > 0.1f
        val servoPos = if (triggerPressed) SERVO_LAUNCH_POSITION else SERVO_REST_POSITION

        robot.launcherServo?.position = servoPos
        robot.pollenLauncherServo?.position = if (triggerPressed) 0.50 else 0.15
    }

    override fun stop() {
        intakePower = 0.0
        robot.intake?.power = 0.0
        robot.intake2?.power = 0.0
        robot.launcherServo?.position = SERVO_REST_POSITION
        robot.launcherMotor?.velocity = 0.0
        robot.pollenLauncher?.velocity = 0.0
    }
}
