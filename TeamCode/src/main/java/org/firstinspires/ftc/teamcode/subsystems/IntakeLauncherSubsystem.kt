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
import java.io.File
import java.util.Locale

import org.firstinspires.ftc.teamcode.nextftc.NextSubsystem
import kotlin.math.abs
import kotlin.math.sign

@Config
class IntakeLauncherSubsystem(val robot: RobotHardware) : NextSubsystem() {

    companion object {
        /**
         * Master baseline velocity @ 56.0" horizontal floor distance into a TIPPED_UP Hive.
         * Left motor = Pollen ([POLLEN_TARGET_VELOCITY]), Right motor = Nectar ([NECTAR_TARGET_VELOCITY]).
         * Both sides can be tuned independently via FTC Dashboard or Gamepad while sharing
         * single-button spin-up ('A') and single-button speed-gated latched shooting ('RT').
         */
        @JvmField var TARGET_VELOCITY = 1450.0
        @JvmField var NECTAR_TARGET_VELOCITY = 1450.0 // Right side motor (Nectar)
        @JvmField var POLLEN_TARGET_VELOCITY = 1450.0 // Left side motor (Pollen)
        const val MIN_VELOCITY_TOLERANCE_TICKS = 15.0

        val MIN_VELOCITY: Double get() = TARGET_VELOCITY - MIN_VELOCITY_TOLERANCE_TICKS
        val NECTAR_MIN_VELOCITY: Double get() = NECTAR_TARGET_VELOCITY - MIN_VELOCITY_TOLERANCE_TICKS
        val POLLEN_MIN_VELOCITY: Double get() = POLLEN_TARGET_VELOCITY - MIN_VELOCITY_TOLERANCE_TICKS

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

        // Launcher Velocity Closed-Loop PIDF Coefficients (tunable live via Dashboard or Teleop Tuning)
        // Master / shared defaults:
        @JvmField var LAUNCHER_P = 300.0
        @JvmField var LAUNCHER_I = 0.0
        @JvmField var LAUNCHER_D = 0.0
        @JvmField var LAUNCHER_F = 13.54

        // Independent Right-side (Nectar) motor PIDF coefficients:
        @JvmField var NECTAR_P = 300.0
        @JvmField var NECTAR_I = 0.0
        @JvmField var NECTAR_D = 0.0
        @JvmField var NECTAR_F = 13.54

        // Independent Left-side (Pollen) motor PIDF coefficients:
        @JvmField var POLLEN_P = 300.0
        @JvmField var POLLEN_I = 0.0
        @JvmField var POLLEN_D = 0.0
        @JvmField var POLLEN_F = 13.54

        const val TUNING_JSON_PATH = "/sdcard/FIRST/biobuzz_launcher_tuning.json"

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

        // Live Gamepad Velocity & PIDF Tuning Step Sizes
        val VELOCITY_TUNING_STEPS = doubleArrayOf(1.0, 5.0, 10.0, 25.0, 50.0, 100.0, 200.0)
        const val DEFAULT_VELOCITY_STEP_INDEX = 4 // 50.0 ticks/sec default

        val PIDF_TUNING_STEPS = doubleArrayOf(0.01, 0.05, 0.1, 0.5, 1.0, 5.0, 10.0, 25.0)
        const val DEFAULT_PIDF_STEP_INDEX = 5 // 5.0 default

        private val JSON_NUM_FIELD_REGEX =
            Regex("\"([A-Za-z0-9_]+)\"\\s*:\\s*([-+]?[0-9]*\\.?[0-9]+(?:[eE][-+]?[0-9]+)?)")

        @JvmStatic
        @JvmOverloads
        fun saveTuningToJson(file: File = File(TUNING_JSON_PATH)): Boolean {
            return try {
                file.parentFile?.mkdirs()
                val json = String.format(
                    Locale.US,
                    """
                    {
                      "nectarTargetVelocity": %.2f,
                      "pollenTargetVelocity": %.2f,
                      "nectarP": %.4f,
                      "nectarI": %.4f,
                      "nectarD": %.4f,
                      "nectarF": %.4f,
                      "pollenP": %.4f,
                      "pollenI": %.4f,
                      "pollenD": %.4f,
                      "pollenF": %.4f
                    }
                    """.trimIndent(),
                    NECTAR_TARGET_VELOCITY,
                    POLLEN_TARGET_VELOCITY,
                    NECTAR_P,
                    NECTAR_I,
                    NECTAR_D,
                    NECTAR_F,
                    POLLEN_P,
                    POLLEN_I,
                    POLLEN_D,
                    POLLEN_F
                )
                file.writeText(json)
                true
            } catch (_: Throwable) {
                false
            }
        }

        @JvmStatic
        @JvmOverloads
        fun loadTuningFromJsonIfPresent(file: File = File(TUNING_JSON_PATH)): Boolean {
            return try {
                if (!file.isFile) return false
                val fields = HashMap<String, Double>()
                for (match in JSON_NUM_FIELD_REGEX.findAll(file.readText())) {
                    val key = match.groupValues[1]
                    val value = match.groupValues[2].toDoubleOrNull()
                    if (value != null && value.isFinite()) {
                        fields[key] = value
                    }
                }
                if (fields.isEmpty()) return false
                NECTAR_TARGET_VELOCITY = (fields["nectarTargetVelocity"] ?: NECTAR_TARGET_VELOCITY).coerceIn(800.0, 2400.0)
                POLLEN_TARGET_VELOCITY = (fields["pollenTargetVelocity"] ?: POLLEN_TARGET_VELOCITY).coerceIn(800.0, 2400.0)
                NECTAR_P = (fields["nectarP"] ?: NECTAR_P).coerceAtLeast(0.0)
                NECTAR_I = (fields["nectarI"] ?: NECTAR_I).coerceAtLeast(0.0)
                NECTAR_D = (fields["nectarD"] ?: NECTAR_D).coerceAtLeast(0.0)
                NECTAR_F = (fields["nectarF"] ?: NECTAR_F).coerceAtLeast(0.0)
                POLLEN_P = (fields["pollenP"] ?: POLLEN_P).coerceAtLeast(0.0)
                POLLEN_I = (fields["pollenI"] ?: POLLEN_I).coerceAtLeast(0.0)
                POLLEN_D = (fields["pollenD"] ?: POLLEN_D).coerceAtLeast(0.0)
                POLLEN_F = (fields["pollenF"] ?: POLLEN_F).coerceAtLeast(0.0)
                syncLauncherConfigMirror()
                true
            } catch (_: Throwable) {
                false
            }
        }

        @JvmStatic
        fun syncLauncherConfigMirror() {
            LauncherConfig.NECTAR_TARGET_VELOCITY = NECTAR_TARGET_VELOCITY
            LauncherConfig.POLLEN_TARGET_VELOCITY = POLLEN_TARGET_VELOCITY
            LauncherConfig.NECTAR_P = NECTAR_P
            LauncherConfig.NECTAR_I = NECTAR_I
            LauncherConfig.NECTAR_D = NECTAR_D
            LauncherConfig.NECTAR_F = NECTAR_F
            LauncherConfig.POLLEN_P = POLLEN_P
            LauncherConfig.POLLEN_I = POLLEN_I
            LauncherConfig.POLLEN_D = POLLEN_D
            LauncherConfig.POLLEN_F = POLLEN_F
        }

        // Intake Power Levels (tunable live via FTC Dashboard):
        // - Full power (1.0 = 100%) during both normal floor/Garden/Flower intaking and active shooting
        @JvmField var INTAKE_FORWARD_POWER = 1.0
        @JvmField var SHOOTING_INTAKE_POWER = 1.0
    }

    var intakePower: Double = 0.0
        private set

    var currentNectarTargetVelocity: Double = 0.0
        private set

    var currentPollenTargetVelocity: Double = 0.0
        private set

    private var velocityStepIndex: Int = DEFAULT_VELOCITY_STEP_INDEX
    val tuningVelocityStepTicks: Double
        get() = VELOCITY_TUNING_STEPS[velocityStepIndex]

    private var pidfStepIndex: Int = DEFAULT_PIDF_STEP_INDEX
    val tuningPidfStep: Double
        get() = PIDF_TUNING_STEPS[pidfStepIndex]

    fun increaseVelocityTuningStep(): Double {
        velocityStepIndex = (velocityStepIndex + 1).coerceAtMost(VELOCITY_TUNING_STEPS.lastIndex)
        return tuningVelocityStepTicks
    }

    fun decreaseVelocityTuningStep(): Double {
        velocityStepIndex = (velocityStepIndex - 1).coerceAtLeast(0)
        return tuningVelocityStepTicks
    }

    fun increasePidfTuningStep(): Double {
        pidfStepIndex = (pidfStepIndex + 1).coerceAtMost(PIDF_TUNING_STEPS.lastIndex)
        return tuningPidfStep
    }

    fun decreasePidfTuningStep(): Double {
        pidfStepIndex = (pidfStepIndex - 1).coerceAtLeast(0)
        return tuningPidfStep
    }

    val currentTargetVelocity: Double
        get() = if (currentNectarTargetVelocity > 0.0) currentNectarTargetVelocity else currentPollenTargetVelocity

    var scooperPosition: Double = SCOOPER_UP_POSITION
        private set

    var measuredNectarVelocity: Double = 0.0
        private set

    var measuredPollenVelocity: Double = 0.0
        private set

    val isScooperEngaged: Boolean
        get() = abs(scooperPosition - SCOOPER_DOWN_POSITION) < 0.1

    /**
     * Independent per-side latched firing states:
     * When the single shoot trigger (RT) is held, each side's feeder servo opens ONLY once its own
     * motor reaches its respective target speed, and then stays latched open until RT is released.
     */
    var isNectarFiringLatched: Boolean = false
        private set

    var isPollenFiringLatched: Boolean = false
        private set

    // Last-commanded actuator cache to avoid redundant RS-485/PWM writes on unchanged values
    private var lastSyncedMasterTargetVel = TARGET_VELOCITY
    private var lastCmdNectarTargetVel = Double.NaN
    private var lastCmdPollenTargetVel = Double.NaN
    private var lastCmdIntakePower = Double.NaN
    private var lastCmdRightServo = Double.NaN
    private var lastCmdLeftServo = Double.NaN
    private var lastCmdScooperServo = Double.NaN

    fun invalidateCommandCache() {
        lastCmdNectarTargetVel = Double.NaN
        lastCmdPollenTargetVel = Double.NaN
        lastCmdIntakePower = Double.NaN
        lastCmdRightServo = Double.NaN
        lastCmdLeftServo = Double.NaN
        lastCmdScooperServo = Double.NaN
    }

    /**
     * Syncs tracked target velocities, intake power, and sampled encoder speeds when an external
     * autonomous command ([LaunchRoutineCommand] or pre-spin hook) drives the actuators directly,
     * keeping Driver Hub telemetry, FTC Dashboard plots, and [RobotFlightLogger] CSVs accurate.
     */
    @JvmOverloads
    fun recordExternalActuatorState(
        nectarTargetVel: Double,
        intakePowerCmd: Double,
        pollenTargetVel: Double = nectarTargetVel
    ) {
        currentNectarTargetVelocity = nectarTargetVel
        currentPollenTargetVelocity = pollenTargetVel
        intakePower = intakePowerCmd
        measuredNectarVelocity = robot.nectarLauncher?.velocity ?: 0.0
        measuredPollenVelocity = robot.pollenLauncher?.velocity ?: 0.0
    }

    init {
        if (robot.nectarLauncher != null || robot.pollenLauncher != null) {
            loadTuningFromJsonIfPresent()
        }
        robot.nectarLauncherServo?.position = RIGHT_SERVO_REST_POSITION
        robot.pollenLauncherServo?.position = LEFT_SERVO_REST_POSITION
        robot.scooperServo?.position = SCOOPER_UP_POSITION
        lastCmdScooperServo = SCOOPER_UP_POSITION
        applyPIDFCoefficients()
    }

    fun applyPIDFCoefficients() {
        val nectarPidf = PIDFCoefficients(NECTAR_P, NECTAR_I, NECTAR_D, NECTAR_F)
        val pollenPidf = PIDFCoefficients(POLLEN_P, POLLEN_I, POLLEN_D, POLLEN_F)
        robot.nectarLauncher?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, nectarPidf)
        robot.pollenLauncher?.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pollenPidf)
        lastNectarP = NECTAR_P; lastNectarI = NECTAR_I; lastNectarD = NECTAR_D; lastNectarF = NECTAR_F
        lastPollenP = POLLEN_P; lastPollenI = POLLEN_I; lastPollenD = POLLEN_D; lastPollenF = POLLEN_F
        syncLauncherConfigMirror()
    }

    fun setNectarPIDF(p: Double, i: Double, d: Double, f: Double) {
        NECTAR_P = p.coerceAtLeast(0.0)
        NECTAR_I = i.coerceAtLeast(0.0)
        NECTAR_D = d.coerceAtLeast(0.0)
        NECTAR_F = f.coerceAtLeast(0.0)
        applyPIDFCoefficients()
    }

    fun setPollenPIDF(p: Double, i: Double, d: Double, f: Double) {
        POLLEN_P = p.coerceAtLeast(0.0)
        POLLEN_I = i.coerceAtLeast(0.0)
        POLLEN_D = d.coerceAtLeast(0.0)
        POLLEN_F = f.coerceAtLeast(0.0)
        applyPIDFCoefficients()
    }

    fun setBothPIDF(p: Double, i: Double, d: Double, f: Double) {
        LAUNCHER_P = p.coerceAtLeast(0.0)
        LAUNCHER_I = i.coerceAtLeast(0.0)
        LAUNCHER_D = d.coerceAtLeast(0.0)
        LAUNCHER_F = f.coerceAtLeast(0.0)
        lastMasterP = LAUNCHER_P; lastMasterI = LAUNCHER_I; lastMasterD = LAUNCHER_D; lastMasterF = LAUNCHER_F
        NECTAR_P = LAUNCHER_P; NECTAR_I = LAUNCHER_I; NECTAR_D = LAUNCHER_D; NECTAR_F = LAUNCHER_F
        POLLEN_P = LAUNCHER_P; POLLEN_I = LAUNCHER_I; POLLEN_D = LAUNCHER_D; POLLEN_F = LAUNCHER_F
        LauncherConfig.P = LAUNCHER_P; LauncherConfig.I = LAUNCHER_I; LauncherConfig.D = LAUNCHER_D; LauncherConfig.F = LAUNCHER_F
        applyPIDFCoefficients()
    }

    /** Adjusts both Nectar (Right) and Pollen (Left) target velocities together. */
    fun adjustVelocity(delta: Double) {
        NECTAR_TARGET_VELOCITY = (NECTAR_TARGET_VELOCITY + delta).coerceIn(800.0, 2200.0)
        POLLEN_TARGET_VELOCITY = (POLLEN_TARGET_VELOCITY + delta).coerceIn(800.0, 2200.0)
        TARGET_VELOCITY = NECTAR_TARGET_VELOCITY
        lastSyncedMasterTargetVel = TARGET_VELOCITY
        LauncherConfig.NECTAR_TARGET_VELOCITY = NECTAR_TARGET_VELOCITY
        LauncherConfig.POLLEN_TARGET_VELOCITY = POLLEN_TARGET_VELOCITY
        LauncherConfig.TARGET_VELOCITY = TARGET_VELOCITY
    }

    /** Adjusts only the Right-side Nectar launcher base target velocity. */
    fun adjustNectarLauncherVelocity(delta: Double) {
        NECTAR_TARGET_VELOCITY = (NECTAR_TARGET_VELOCITY + delta).coerceIn(800.0, 2200.0)
        LauncherConfig.NECTAR_TARGET_VELOCITY = NECTAR_TARGET_VELOCITY
    }

    /** Adjusts only the Left-side Pollen launcher base target velocity. */
    fun adjustPollenLauncherVelocity(delta: Double) {
        POLLEN_TARGET_VELOCITY = (POLLEN_TARGET_VELOCITY + delta).coerceIn(800.0, 2200.0)
        LauncherConfig.POLLEN_TARGET_VELOCITY = POLLEN_TARGET_VELOCITY
    }

    fun adjustLauncher1Velocity(delta: Double) = adjustNectarLauncherVelocity(delta)
    fun adjustLauncher2Velocity(delta: Double) = adjustPollenLauncherVelocity(delta)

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

    private var lastMasterP = LAUNCHER_P
    private var lastMasterI = LAUNCHER_I
    private var lastMasterD = LAUNCHER_D
    private var lastMasterF = LAUNCHER_F

    private var lastNectarP = NECTAR_P
    private var lastNectarI = NECTAR_I
    private var lastNectarD = NECTAR_D
    private var lastNectarF = NECTAR_F

    private var lastPollenP = POLLEN_P
    private var lastPollenI = POLLEN_I
    private var lastPollenD = POLLEN_D
    private var lastPollenF = POLLEN_F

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
     * Runs dual intakes forward at [SHOOTING_INTAKE_POWER] (100% default) while feeding balls into the flywheels.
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
    @JvmOverloads
    fun update(
        spinUpLaunchers: Boolean,
        nectarTrigger: Float,
        pollenTrigger: Float,
        rightBumper: Boolean,
        leftBumper: Boolean,
        distanceToAprilTagInches: Double? = null,
        isAimedAtTarget: Boolean = true,
        tagHeightInches: Double? = null,
        measuredNectarVelOverride: Double? = null,
        measuredPollenVelOverride: Double? = null
    ) {
        // Sync live PIDF changes made via FTC Dashboard (master LAUNCHER_* or per-side NECTAR_* / POLLEN_*)
        if (LAUNCHER_P != lastMasterP || LAUNCHER_I != lastMasterI || LAUNCHER_D != lastMasterD || LAUNCHER_F != lastMasterF) {
            NECTAR_P = LAUNCHER_P; NECTAR_I = LAUNCHER_I; NECTAR_D = LAUNCHER_D; NECTAR_F = LAUNCHER_F
            POLLEN_P = LAUNCHER_P; POLLEN_I = LAUNCHER_I; POLLEN_D = LAUNCHER_D; POLLEN_F = LAUNCHER_F
            lastMasterP = LAUNCHER_P; lastMasterI = LAUNCHER_I; lastMasterD = LAUNCHER_D; lastMasterF = LAUNCHER_F
            applyPIDFCoefficients()
        } else if (
            NECTAR_P != lastNectarP || NECTAR_I != lastNectarI || NECTAR_D != lastNectarD || NECTAR_F != lastNectarF ||
            POLLEN_P != lastPollenP || POLLEN_I != lastPollenI || POLLEN_D != lastPollenD || POLLEN_F != lastPollenF
        ) {
            applyPIDFCoefficients()
        }

        // If legacy master TARGET_VELOCITY was edited externally (e.g. calibrator or Dashboard), sync both sides
        if (TARGET_VELOCITY != lastSyncedMasterTargetVel) {
            NECTAR_TARGET_VELOCITY = TARGET_VELOCITY
            POLLEN_TARGET_VELOCITY = TARGET_VELOCITY
            lastSyncedMasterTargetVel = TARGET_VELOCITY
        }

        val shootTriggerPressed = nectarTrigger > 0.1f

        // 1. Dual Launcher Flywheel Spin Up: Single button ('A' / spinUpLaunchers) commands each
        //    motor (Right = Nectar, Left = Pollen) to its own independent distance-scaled velocity.
        val dist = if (distanceToAprilTagInches != null && distanceToAprilTagInches > 0.0) {
            distanceToAprilTagInches
        } else {
            0.0
        }
        val nectarTarget = if (spinUpLaunchers) {
            getDistanceScaledVelocity(NECTAR_TARGET_VELOCITY, dist, tagHeightInches)
        } else {
            0.0
        }
        val pollenTarget = if (spinUpLaunchers) {
            getDistanceScaledVelocity(POLLEN_TARGET_VELOCITY, dist, tagHeightInches)
        } else {
            0.0
        }

        currentNectarTargetVelocity = nectarTarget
        currentPollenTargetVelocity = pollenTarget

        if (lastCmdNectarTargetVel.isNaN() || abs(lastCmdNectarTargetVel - nectarTarget) > 1e-2) {
            lastCmdNectarTargetVel = nectarTarget
            robot.nectarLauncher?.velocity = nectarTarget
        }
        if (lastCmdPollenTargetVel.isNaN() || abs(lastCmdPollenTargetVel - pollenTarget) > 1e-2) {
            lastCmdPollenTargetVel = pollenTarget
            robot.pollenLauncher?.velocity = pollenTarget
        }

        // 2. Per-Side Feeder Servo Actuation:
        //    Single shoot trigger (RT) initiates shooting for both sides, but each side's servo
        //    opens ONLY once its respective motor hits its target velocity, and stays latched open
        //    until the shoot trigger is released.
        measuredNectarVelocity = measuredNectarVelOverride ?: (robot.nectarLauncher?.velocity ?: 0.0)
        measuredPollenVelocity = measuredPollenVelOverride ?: (robot.pollenLauncher?.velocity ?: 0.0)

        val minAcceptableNectarVel = if (nectarTarget > 0.0) nectarTarget - MIN_VELOCITY_TOLERANCE_TICKS else NECTAR_MIN_VELOCITY
        val minAcceptablePollenVel = if (pollenTarget > 0.0) pollenTarget - MIN_VELOCITY_TOLERANCE_TICKS else POLLEN_MIN_VELOCITY

        val hasNectarFeedback = measuredNectarVelOverride != null || robot.nectarLauncher != null
        val hasPollenFeedback = measuredPollenVelOverride != null || robot.pollenLauncher != null

        val nectarAtSpeed = spinUpLaunchers && nectarTarget > 0.0 &&
            hasNectarFeedback && measuredNectarVelocity >= minAcceptableNectarVel
        val pollenAtSpeed = spinUpLaunchers && pollenTarget > 0.0 &&
            hasPollenFeedback && measuredPollenVelocity >= minAcceptablePollenVel

        if (shootTriggerPressed && spinUpLaunchers) {
            if (nectarAtSpeed) {
                isNectarFiringLatched = true
            }
            if (pollenAtSpeed) {
                isPollenFiringLatched = true
            }
        } else {
            isNectarFiringLatched = false
            isPollenFiringLatched = false
        }

        // 3. Dual Intake Control:
        //    When shooting (Right Trigger pulled or either side latched), automatically feed at SHOOTING_INTAKE_POWER (1.0 = 100%).
        val isShootingFeed = shootTriggerPressed || isNectarFiringLatched || isPollenFiringLatched
        when {
            leftBumper && !shootTriggerPressed -> runIntakeReverse()
            isShootingFeed -> runIntakeForShooting()
            rightBumper -> runIntakeForward()
            else -> stopIntake()
        }

        val rightServoPos = if (isNectarFiringLatched) RIGHT_SERVO_LAUNCH_POSITION else RIGHT_SERVO_REST_POSITION
        val leftServoPos = if (isPollenFiringLatched) LEFT_SERVO_LAUNCH_POSITION else LEFT_SERVO_REST_POSITION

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
        isNectarFiringLatched = false
        isPollenFiringLatched = false
        currentNectarTargetVelocity = 0.0
        currentPollenTargetVelocity = 0.0
        intakePower = 0.0
        invalidateCommandCache()
        robot.intake?.power = 0.0
        robot.intake2?.power = 0.0
        robot.nectarLauncherServo?.position = RIGHT_SERVO_REST_POSITION
        robot.pollenLauncherServo?.position = LEFT_SERVO_REST_POSITION
        robot.scooperServo?.position = SCOOPER_UP_POSITION
        robot.nectarLauncher?.velocity = 0.0
        robot.pollenLauncher?.velocity = 0.0
    }
}
