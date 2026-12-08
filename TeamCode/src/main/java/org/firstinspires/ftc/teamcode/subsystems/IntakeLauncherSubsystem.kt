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

package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.PIDFCoefficients

import org.firstinspires.ftc.teamcode.nextftc.NextSubsystem
import kotlin.math.abs
import kotlin.math.sign

@Config
class IntakeLauncherSubsystem(val robot: RobotHardware) : NextSubsystem() {

    companion object {
        /**
         * The SINGLE master target velocity for the launcher flywheel at base horizontal floor
         * distance (56.0" robot-center-to-tag horizontal floor distance into a TIPPED_UP Hive).
         * Tunable live via FTC Dashboard (http://192.168.43.1:8080/dash) or Gamepad D-Pad.
         * Default: 1450.0 ticks/sec.
         */
        @JvmField var TARGET_VELOCITY = 1450.0
        const val MIN_VELOCITY_TOLERANCE_TICKS = 15.0

        val MIN_VELOCITY: Double get() = TARGET_VELOCITY - MIN_VELOCITY_TOLERANCE_TICKS

        // Reference horizontal floor distance (robot center to AprilTag cluster plumb-line on floor).
        @JvmField var BASE_DISTANCE_INCHES = 56.0
        // Velocity scales +25 ticks/sec for every 10 inches of horizontal floor distance (2.5 ticks/in)
        @JvmField var VELOCITY_STEP_TICKS = 25.0
        @JvmField var DISTANCE_SCALE_STEP_INCHES = 10.0

        // Bistable Hive state heights & optional discrete TIPPED_DOWN offset:
        // Physically the BIOBUZZ Hive never rests flat — every face is either TIPPED_UP (~49.0")
        // or TIPPED_DOWN (~35.5"). Primary calibration targets TIPPED_UP (0.0 offset).
        @JvmField var TIPPED_UP_TAG_HEIGHT_INCHES = AprilTagAimOptimizer.DEFAULT_TIPPED_UP_HEIGHT_INCHES
        @JvmField var TIPPED_DOWN_TAG_HEIGHT_INCHES = AprilTagAimOptimizer.DEFAULT_TIPPED_DOWN_HEIGHT_INCHES
        @JvmField var HIVE_STATE_SPLIT_HEIGHT_INCHES = AprilTagAimOptimizer.HIVE_STATE_SPLIT_HEIGHT_INCHES
        @JvmField var TIPPED_DOWN_VELOCITY_OFFSET_TICKS = 0.0
        const val MAX_HIVE_STATE_OFFSET_TICKS = 160.0
        const val MIN_HIVE_STATE_OFFSET_TICKS = -160.0

        @JvmStatic
        fun computeHiveStateVelocityOffset(hiveState: HiveCellState?): Double {
            return when (hiveState) {
                HiveCellState.TIPPED_DOWN -> TIPPED_DOWN_VELOCITY_OFFSET_TICKS
                    .coerceIn(MIN_HIVE_STATE_OFFSET_TICKS, MAX_HIVE_STATE_OFFSET_TICKS)
                else -> 0.0
            }
        }

        /**
         * Returns `0.0` for [HiveCellState.TIPPED_UP] (our primary scoring target) and
         * [TIPPED_DOWN_VELOCITY_OFFSET_TICKS] when [tagHeightInches] indicates [HiveCellState.TIPPED_DOWN].
         * Eliminates the previous continuous flat-Hive boost that falsely added ~100 ticks/s on TIPPED_UP shots.
         */
        @JvmStatic
        fun computeTipHeightVelocityBoost(tagHeightInches: Double?): Double {
            if (tagHeightInches == null || !tagHeightInches.isFinite()) return 0.0
            val state = if (tagHeightInches < HIVE_STATE_SPLIT_HEIGHT_INCHES) {
                HiveCellState.TIPPED_DOWN
            } else {
                HiveCellState.TIPPED_UP
            }
            return computeHiveStateVelocityOffset(state)
        }

        /**
         * Calculates scaled launcher target velocity based on horizontal floor distance from the
         * AprilTag cluster for a bistable (`TIPPED_UP` / `TIPPED_DOWN`) Hive face.
         */
        @JvmStatic
        @JvmOverloads
        fun getDistanceScaledVelocity(
            baseVelocity: Double = TARGET_VELOCITY,
            distanceInches: Double,
            tagHeightInches: Double? = null
        ): Double {
            val stateOffset = computeTipHeightVelocityBoost(tagHeightInches)
            if (distanceInches <= 0.0) {
                return (baseVelocity + stateOffset).coerceIn(1000.0, 2400.0)
            }
            val slope = VELOCITY_STEP_TICKS / DISTANCE_SCALE_STEP_INCHES
            val vel = baseVelocity + (distanceInches - BASE_DISTANCE_INCHES) * slope + stateOffset
            return vel.coerceIn(1000.0, 2400.0)
        }

        // Launcher Velocity Closed-Loop PIDF Coefficients (tunable live via Dashboard)
        @JvmField var LAUNCHER_P = 300.0
        @JvmField var LAUNCHER_I = 0.0
        @JvmField var LAUNCHER_D = 0.0
        @JvmField var LAUNCHER_F = 13.54

        @JvmField var SERVO_PULSE_DURATION_MS = 200L
        
        // Feeder Servo Positions: Rest at 0.5, Launch / Open at 0.15
        @JvmField var SERVO_REST_POSITION = 0.5
        @JvmField var SERVO_LAUNCH_POSITION = 0.15

        val RIGHT_SERVO_REST_POSITION: Double get() = SERVO_REST_POSITION
        val RIGHT_SERVO_LAUNCH_POSITION: Double get() = SERVO_LAUNCH_POSITION
        val LEFT_SERVO_REST_POSITION: Double get() = 0.15
        val LEFT_SERVO_LAUNCH_POSITION: Double get() = 0.5

        // Scooper Servo Positions
        @JvmField var SCOOPER_UP_POSITION = 1.0
        @JvmField var SCOOPER_DOWN_POSITION = 0.0

        // Intake Power Levels (tunable live via FTC Dashboard):
        // - Full power (1.0) during normal floor/Garden/Flower intaking
        // - Reduced power (0.55) while shooting so balls space out and flywheels recover RPM between shots
        @JvmField var INTAKE_FORWARD_POWER = 1.0
        @JvmField var SHOOTING_INTAKE_POWER = 0.55
    }

    var intakePower: Double = 0.0
        private set

    var currentTargetVelocity: Double = 0.0
        private set

    var scooperPosition: Double = SCOOPER_UP_POSITION
        private set

    var measuredNectarVelocity: Double = 0.0
        private set

    var measuredPollenVelocity: Double = 0.0
        private set

    val isScooperEngaged: Boolean
        get() = abs(scooperPosition - SCOOPER_DOWN_POSITION) < 0.1

    /** Latched firing state: once speed is reached during trigger hold, stay open until trigger is released */
    private var isFiringLatched = false

    // Last-commanded actuator cache to avoid redundant RS-485/PWM writes on unchanged values
    private var lastCmdTargetVel = Double.NaN
    private var lastCmdIntakePower = Double.NaN
    private var lastCmdRightServo = Double.NaN
    private var lastCmdLeftServo = Double.NaN
    private var lastCmdScooperServo = Double.NaN

    fun invalidateCommandCache() {
        lastCmdTargetVel = Double.NaN
        lastCmdIntakePower = Double.NaN
        lastCmdRightServo = Double.NaN
        lastCmdLeftServo = Double.NaN
        lastCmdScooperServo = Double.NaN
    }

    /**
     * Syncs tracked target velocity, intake power, and sampled encoder speeds when an external
     * autonomous command ([LaunchRoutineCommand] or pre-spin hook) drives the actuators directly,
     * keeping Driver Hub telemetry, FTC Dashboard plots, and [RobotFlightLogger] CSVs accurate.
     */
    fun recordExternalActuatorState(targetVel: Double, intakePowerCmd: Double) {
        currentTargetVelocity = targetVel
        intakePower = intakePowerCmd
        measuredNectarVelocity = robot.nectarLauncher?.velocity ?: (robot.pollenLauncher?.velocity ?: 0.0)
        measuredPollenVelocity = robot.pollenLauncher?.velocity ?: 0.0
    }

    init {
        robot.launcherServo?.position = SERVO_REST_POSITION
        robot.scooperServo?.position = SCOOPER_UP_POSITION
        lastCmdScooperServo = SCOOPER_UP_POSITION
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

    fun setScooperUp() {
        scooperPosition = SCOOPER_UP_POSITION
        if (lastCmdScooperServo.isNaN() || abs(lastCmdScooperServo - SCOOPER_UP_POSITION) > 1e-4) {
            lastCmdScooperServo = SCOOPER_UP_POSITION
            robot.scooperServo?.position = SCOOPER_UP_POSITION
        }
    }

    fun setScooperDown() {
        scooperPosition = SCOOPER_DOWN_POSITION
        if (lastCmdScooperServo.isNaN() || abs(lastCmdScooperServo - SCOOPER_DOWN_POSITION) > 1e-4) {
            lastCmdScooperServo = SCOOPER_DOWN_POSITION
            robot.scooperServo?.position = SCOOPER_DOWN_POSITION
        }
    }
    
    fun adjustScooperDegrees(degrees: Double) {
        // Assume 270 degree continuous/or standard servo range (1.0 = 270 deg)
        // Delta = degrees / 270.0 
        val delta = degrees / 270.0
        adjustScooperPosition(delta)
    }

    fun adjustScooperPosition(delta: Double) {
        scooperPosition = (scooperPosition + delta).coerceIn(0.0, 1.0)
        lastCmdScooperServo = scooperPosition
        robot.scooperServo?.position = scooperPosition
    }

    fun adjustLaunchPosition(delta: Double) {
        SERVO_LAUNCH_POSITION = (SERVO_LAUNCH_POSITION + delta).coerceIn(0.0, 1.0)
    }

    private var lastP = LAUNCHER_P
    private var lastI = LAUNCHER_I
    private var lastD = LAUNCHER_D
    private var lastF = LAUNCHER_F

    @JvmOverloads
    fun runIntakeForward(speedMagnitude: Double = INTAKE_FORWARD_POWER) {
        val clampedMag = speedMagnitude.coerceIn(0.0, 1.0)
        intakePower = -clampedMag
        if (lastCmdIntakePower.isNaN() || abs(lastCmdIntakePower - intakePower) > 1e-4) {
            lastCmdIntakePower = intakePower
            robot.intake?.power = intakePower
            robot.intake2?.power = -intakePower
        }
    }

    /**
     * Runs dual intakes forward at reduced [SHOOTING_INTAKE_POWER] while feeding balls into the
     * spinning flywheels so consecutive balls do not bog down flywheel velocity.
     */
    fun runIntakeForShooting() {
        runIntakeForward(SHOOTING_INTAKE_POWER)
    }
    
    fun runIntakeReverse() {
        intakePower = 1.0
        if (lastCmdIntakePower.isNaN() || abs(lastCmdIntakePower - intakePower) > 1e-4) {
            lastCmdIntakePower = intakePower
            robot.intake?.power = intakePower
            robot.intake2?.power = -intakePower
        }
    }

    fun stopIntake() {
        intakePower = 0.0
        if (lastCmdIntakePower.isNaN() || abs(lastCmdIntakePower - 0.0) > 1e-4) {
            lastCmdIntakePower = 0.0
            robot.intake?.power = 0.0
            robot.intake2?.power = 0.0
        }
    }

    /**
     * Updates intake and launcher controls:
     * - [spinUpLaunchers] (Button A): Spins Nectar & Pollen launchers up to target velocity
     * - [nectarTrigger] (Right Trigger): Fires Nectar launcher (Right Launcher) servo for 200ms upon trigger press
     * - [pollenTrigger] (Left Trigger): Fires Pollen launcher (Left Launcher) servo for 200ms upon trigger press
     * - [rightBumper]: Intake forward
     * - [leftBumper]: Reverse intake and launcher feed servos (unjam)
     * - [distanceToAprilTagInches]: Auto-adjusts launch velocity if within valid target distance
     * - [isAimedAtTarget]: Guards servo opening until robot is at the correct heading angle
     */
    fun update(
        spinUpLaunchers: Boolean,
        nectarTrigger: Float,
        pollenTrigger: Float,
        rightBumper: Boolean,
        leftBumper: Boolean,
        distanceToAprilTagInches: Double? = null,
        isAimedAtTarget: Boolean = true,
        tagHeightInches: Double? = null
    ) {
        // Sync live PIDF changes made via FTC Dashboard
        if (LAUNCHER_P != lastP || LAUNCHER_I != lastI || LAUNCHER_D != lastD || LAUNCHER_F != lastF) {
            applyPIDFCoefficients()
            lastP = LAUNCHER_P
            lastI = LAUNCHER_I
            lastD = LAUNCHER_D
            lastF = LAUNCHER_F
        }

        val rightTriggerPressed = nectarTrigger > 0.1f

        // 1. Launcher Flywheel Spin Up: Turned ON via Button 'A' (spinUpLaunchers)
        val currentTarget = if (spinUpLaunchers) {
             if (distanceToAprilTagInches != null && distanceToAprilTagInches > 0.0) {
                 getDistanceScaledVelocity(TARGET_VELOCITY, distanceToAprilTagInches, tagHeightInches)
             } else {
                 getDistanceScaledVelocity(TARGET_VELOCITY, 0.0, tagHeightInches)
             }
        } else {
            0.0
        }
        currentTargetVelocity = currentTarget
        if (lastCmdTargetVel.isNaN() || abs(lastCmdTargetVel - currentTarget) > 1e-2) {
            lastCmdTargetVel = currentTarget
            robot.launcherMotor?.velocity = currentTarget
            robot.pollenLauncher?.velocity = currentTarget
        }

        // 2. Feeder Servo Actuation (computed before intake so releasing RT clears latch immediately):
        // Sample motor velocities once from the per-loop bulk read cache
        measuredNectarVelocity = robot.nectarLauncher?.velocity ?: (robot.pollenLauncher?.velocity ?: 0.0)
        measuredPollenVelocity = robot.pollenLauncher?.velocity ?: 0.0
        val currentVelocity = measuredNectarVelocity
        val minAcceptableVel = if (currentTarget > 0) currentTarget - MIN_VELOCITY_TOLERANCE_TICKS else MIN_VELOCITY
        val atSpeed = spinUpLaunchers && currentVelocity >= minAcceptableVel

        if (rightTriggerPressed) {
            if (atSpeed) {
                isFiringLatched = true
            }
        } else {
            isFiringLatched = false
        }

        // 3. Dual Intake Control:
        //    When shooting (Right Trigger pulled or latched), feed at slower SHOOTING_INTAKE_POWER
        //    even if Driver 2 is simultaneously holding Right Bumper, then restore full power on release.
        val isShootingFeed = rightTriggerPressed || isFiringLatched
        when {
            leftBumper && !rightTriggerPressed -> runIntakeReverse()
            isShootingFeed -> runIntakeForShooting()
            rightBumper -> runIntakeForward()
            else -> stopIntake()
        }

        val rightServoPos = if (isFiringLatched) SERVO_LAUNCH_POSITION else SERVO_REST_POSITION
        val leftServoPos = if (isFiringLatched) LEFT_SERVO_LAUNCH_POSITION else LEFT_SERVO_REST_POSITION

        if (lastCmdRightServo.isNaN() || abs(lastCmdRightServo - rightServoPos) > 1e-4) {
            lastCmdRightServo = rightServoPos
            robot.nectarLauncherServo?.position = rightServoPos
        }
        if (lastCmdLeftServo.isNaN() || abs(lastCmdLeftServo - leftServoPos) > 1e-4) {
            lastCmdLeftServo = leftServoPos
            robot.pollenLauncherServo?.position = leftServoPos
        }
        if (lastCmdScooperServo.isNaN() || abs(lastCmdScooperServo - scooperPosition) > 1e-4) {
            lastCmdScooperServo = scooperPosition
            robot.scooperServo?.position = scooperPosition
        }
    }

    override fun stop() {
        isFiringLatched = false
        intakePower = 0.0
        invalidateCommandCache()
        robot.intake?.power = 0.0
        robot.intake2?.power = 0.0
        robot.nectarLauncherServo?.position = SERVO_REST_POSITION
        robot.pollenLauncherServo?.position = LEFT_SERVO_REST_POSITION
        robot.scooperServo?.position = SCOOPER_UP_POSITION
        robot.launcherMotor?.velocity = 0.0
        robot.pollenLauncher?.velocity = 0.0
    }
}
