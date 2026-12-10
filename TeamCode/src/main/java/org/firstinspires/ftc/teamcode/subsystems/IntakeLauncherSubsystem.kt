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
        @JvmField var TARGET_VELOCITY = 1462.26
        @JvmField var NECTAR_TARGET_VELOCITY = 1462.26 // Right side motor (Nectar)
        @JvmField var POLLEN_TARGET_VELOCITY = 1462.26 // Left side motor (Pollen)
        const val MIN_VELOCITY_TOLERANCE_TICKS = 15.0

        val MIN_VELOCITY: Double get() = TARGET_VELOCITY - MIN_VELOCITY_TOLERANCE_TICKS
        val NECTAR_MIN_VELOCITY: Double get() = NECTAR_TARGET_VELOCITY - MIN_VELOCITY_TOLERANCE_TICKS
        val POLLEN_MIN_VELOCITY: Double get() = POLLEN_TARGET_VELOCITY - MIN_VELOCITY_TOLERANCE_TICKS

        // Reference horizontal floor distance (robot center to AprilTag cluster plumb-line on floor).
        @JvmField var BASE_DISTANCE_INCHES = 56.0
        // Velocity scales +22.40 ticks/sec for every 10 inches of horizontal floor distance (2.24 ticks/in)
        @JvmField var VELOCITY_STEP_TICKS = 22.40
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
                      "pollenF": %.4f,
                      "velocityStepTicksPer10In": %.3f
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
                    POLLEN_F,
                    VELOCITY_STEP_TICKS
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
                VELOCITY_STEP_TICKS = (fields["velocityStepTicksPer10In"] ?: VELOCITY_STEP_TICKS).coerceIn(0.0, 150.0)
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

        const val REV_HUB_FULL_SCALE_PWM = 32767.0

        // Intake Power Levels (tunable live via FTC Dashboard):
        // - Full power (1.0 = 100%) during both normal floor/Garden/Flower intaking and active shooting
        @JvmField var INTAKE_FORWARD_POWER = 1.0
        @JvmField var SHOOTING_INTAKE_POWER = 1.0
    }

    /**
     * Single-encoder software velocity PIDF controller for a mechanically coupled dual-motor
     * flywheel shaft. Reads velocity ONLY from `pollenLauncher`'s encoder and outputs identical
     * open-loop power `[0.0, 1.0]` to both `pollenLauncher` and `nectarLauncher` in
     * `RUN_WITHOUT_ENCODER`, preventing two REV Hub PIDF loops from fighting on the same shaft.
     *
     * Uses the same 32767 full-scale PWM gain units as REV Hub `RUN_USING_ENCODER` &
     * [FlywheelPidfAutoTuner]:
     *   `rawPwm = F * targetVel + P * error + I * integral - D * d(measuredVel)/dt`
     *   `power  = (rawPwm / 32767.0).coerceIn(0.0, 1.0)`
     */
    class SharedFlywheelController {
        private var lastNanos: Long = 0L
        private var lastMeasuredVel: Double = Double.NaN
        private var filteredDerivVel: Double = 0.0
        private var integralTerm: Double = 0.0
        var lastAppliedPower: Double = 0.0
            private set

        fun reset() {
            lastNanos = 0L
            lastMeasuredVel = Double.NaN
            filteredDerivVel = 0.0
            integralTerm = 0.0
            lastAppliedPower = 0.0
        }

        fun computePower(
            targetVelocity: Double,
            measuredPollenVelocity: Double,
            p: Double = POLLEN_P,
            i: Double = POLLEN_I,
            d: Double = POLLEN_D,
            f: Double = POLLEN_F,
            nowNanos: Long = System.nanoTime()
        ): Double {
            if (!targetVelocity.isFinite() || targetVelocity <= 0.0) {
                reset()
                return 0.0
            }
            val measured = if (measuredPollenVelocity.isFinite()) measuredPollenVelocity else 0.0
            val error = targetVelocity - measured

            val dtSec = if (lastNanos > 0L && nowNanos > lastNanos) {
                ((nowNanos - lastNanos) / 1_000_000_000.0).coerceIn(0.001, 0.10)
            } else {
                0.0
            }

            if (dtSec > 0.0 && !lastMeasuredVel.isNaN()) {
                val rawDerivVel = (measured - lastMeasuredVel) / dtSec
                filteredDerivVel = 0.65 * filteredDerivVel + 0.35 * rawDerivVel
                if (i > 0.0) {
                    val maxIntegral = (REV_HUB_FULL_SCALE_PWM * 0.35) / i
                    integralTerm = (integralTerm + error * dtSec).coerceIn(-maxIntegral, maxIntegral)
                } else {
                    integralTerm = 0.0
                }
            } else if (i <= 0.0) {
                integralTerm = 0.0
            }

            lastNanos = nowNanos
            lastMeasuredVel = measured

            val rawPwm = f * targetVelocity + p * error + i * integralTerm - d * filteredDerivVel
            val power = (rawPwm / REV_HUB_FULL_SCALE_PWM).coerceIn(0.0, 1.0)
            lastAppliedPower = power
            return power
        }

        fun applyVelocity(
            robot: RobotHardware?,
            targetVelocity: Double,
            p: Double = POLLEN_P,
            i: Double = POLLEN_I,
            d: Double = POLLEN_D,
            f: Double = POLLEN_F,
            measuredVelOverride: Double? = null,
            nowNanos: Long = System.nanoTime()
        ): Pair<Double, Double> {
            val measured = measuredVelOverride ?: (robot?.pollenLauncher?.velocity ?: 0.0)
            val power = computePower(targetVelocity, measured, p, i, d, f, nowNanos)
            robot?.pollenLauncher?.let { m ->
                if (m.mode != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                    m.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
                }
                m.power = power
            }
            robot?.nectarLauncher?.let { m ->
                if (m.mode != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                    m.mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
                }
                m.power = power
            }
            return Pair(measured, power)
        }

        fun stop(robot: RobotHardware?) {
            reset()
            robot?.pollenLauncher?.power = 0.0
            robot?.nectarLauncher?.power = 0.0
        }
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

    val sharedFlywheelController = SharedFlywheelController()

    val currentTargetVelocity: Double
        get() = if (currentPollenTargetVelocity > 0.0) currentPollenTargetVelocity else currentNectarTargetVelocity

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

    fun readPollenVelocity(): Double = robot.pollenLauncher?.velocity ?: 0.0

    /**
     * Drives both mechanically coupled flywheel motors in `RUN_WITHOUT_ENCODER` using a single
     * software velocity PIDF loop fed exclusively by `pollenLauncher`'s encoder.
     * Returns the applied motor power `[0.0, 1.0]`.
     */
    @JvmOverloads
    fun driveSharedFlywheelVelocity(
        targetVel: Double,
        measuredVelOverride: Double? = null,
        nowNanos: Long = System.nanoTime()
    ): Double {
        syncLivePidfChanges()
        val (measured, power) = sharedFlywheelController.applyVelocity(
            robot = robot,
            targetVelocity = targetVel,
            p = POLLEN_P,
            i = POLLEN_I,
            d = POLLEN_D,
            f = POLLEN_F,
            measuredVelOverride = measuredVelOverride,
            nowNanos = nowNanos
        )
        currentPollenTargetVelocity = targetVel
        currentNectarTargetVelocity = targetVel
        measuredPollenVelocity = measured
        measuredNectarVelocity = measured
        return power
    }

    fun stopFlywheels() {
        currentPollenTargetVelocity = 0.0
        currentNectarTargetVelocity = 0.0
        sharedFlywheelController.stop(robot)
        lastCmdPollenTargetVel = 0.0
        lastCmdNectarTargetVel = 0.0
    }

    /**
     * Syncs tracked target velocities, intake power, and sampled Pollen encoder speed when an
     * external autonomous command ([LaunchRoutineCommand] or pre-spin hook) drives the actuators.
     */
    @JvmOverloads
    fun recordExternalActuatorState(
        nectarTargetVel: Double,
        intakePowerCmd: Double,
        pollenTargetVel: Double = nectarTargetVel
    ) {
        val sharedTarget = if (pollenTargetVel > 0.0) pollenTargetVel else nectarTargetVel
        currentNectarTargetVelocity = sharedTarget
        currentPollenTargetVelocity = sharedTarget
        intakePower = intakePowerCmd
        val pollenVel = readPollenVelocity()
        measuredPollenVelocity = pollenVel
        measuredNectarVelocity = pollenVel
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
        // Single-encoder shared-shaft software PIDF uses POLLEN_P/I/D/F as the authoritative gains.
        // Mirror to NECTAR_* and LAUNCHER_* so Dashboard, JSON, and legacy telemetry stay in sync.
        NECTAR_P = POLLEN_P; NECTAR_I = POLLEN_I; NECTAR_D = POLLEN_D; NECTAR_F = POLLEN_F
        LAUNCHER_P = POLLEN_P; LAUNCHER_I = POLLEN_I; LAUNCHER_D = POLLEN_D; LAUNCHER_F = POLLEN_F
        lastMasterP = LAUNCHER_P; lastMasterI = LAUNCHER_I; lastMasterD = LAUNCHER_D; lastMasterF = LAUNCHER_F
        lastNectarP = NECTAR_P; lastNectarI = NECTAR_I; lastNectarD = NECTAR_D; lastNectarF = NECTAR_F
        lastPollenP = POLLEN_P; lastPollenI = POLLEN_I; lastPollenD = POLLEN_D; lastPollenF = POLLEN_F
        LauncherConfig.P = POLLEN_P; LauncherConfig.I = POLLEN_I; LauncherConfig.D = POLLEN_D; LauncherConfig.F = POLLEN_F
        syncLauncherConfigMirror()
    }

    fun setNectarPIDF(p: Double, i: Double, d: Double, f: Double) = setPollenPIDF(p, i, d, f)

    fun setPollenPIDF(p: Double, i: Double, d: Double, f: Double) {
        POLLEN_P = p.coerceAtLeast(0.0)
        POLLEN_I = i.coerceAtLeast(0.0)
        POLLEN_D = d.coerceAtLeast(0.0)
        POLLEN_F = f.coerceAtLeast(0.0)
        applyPIDFCoefficients()
    }

    fun setBothPIDF(p: Double, i: Double, d: Double, f: Double) = setPollenPIDF(p, i, d, f)

    /** Adjusts the shared flywheel target velocity (canonical Pollen RPM). */
    fun adjustVelocity(delta: Double) {
        POLLEN_TARGET_VELOCITY = (POLLEN_TARGET_VELOCITY + delta).coerceIn(800.0, 2200.0)
        NECTAR_TARGET_VELOCITY = POLLEN_TARGET_VELOCITY
        TARGET_VELOCITY = POLLEN_TARGET_VELOCITY
        lastSyncedMasterTargetVel = TARGET_VELOCITY
        LauncherConfig.NECTAR_TARGET_VELOCITY = NECTAR_TARGET_VELOCITY
        LauncherConfig.POLLEN_TARGET_VELOCITY = POLLEN_TARGET_VELOCITY
        LauncherConfig.TARGET_VELOCITY = TARGET_VELOCITY
    }

    /** Adjusts shared flywheel base target velocity (aliased to Pollen encoder target). */
    fun adjustNectarLauncherVelocity(delta: Double) = adjustVelocity(delta)

    /** Adjusts shared flywheel base target velocity (canonical Pollen encoder target). */
    fun adjustPollenLauncherVelocity(delta: Double) = adjustVelocity(delta)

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
    private fun syncLivePidfChanges() {
        if (LAUNCHER_P != lastMasterP || LAUNCHER_I != lastMasterI || LAUNCHER_D != lastMasterD || LAUNCHER_F != lastMasterF) {
            POLLEN_P = LAUNCHER_P; POLLEN_I = LAUNCHER_I; POLLEN_D = LAUNCHER_D; POLLEN_F = LAUNCHER_F
            applyPIDFCoefficients()
        } else if (POLLEN_P != lastPollenP || POLLEN_I != lastPollenI || POLLEN_D != lastPollenD || POLLEN_F != lastPollenF) {
            applyPIDFCoefficients()
        } else if (NECTAR_P != lastNectarP || NECTAR_I != lastNectarI || NECTAR_D != lastNectarD || NECTAR_F != lastNectarF) {
            POLLEN_P = NECTAR_P; POLLEN_I = NECTAR_I; POLLEN_D = NECTAR_D; POLLEN_F = NECTAR_F
            applyPIDFCoefficients()
        }
    }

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
        // Sync live PIDF changes made via FTC Dashboard (canonical POLLEN_* or master LAUNCHER_*)
        syncLivePidfChanges()

        // If legacy master TARGET_VELOCITY was edited externally (e.g. calibrator or Dashboard), sync shared target
        if (TARGET_VELOCITY != lastSyncedMasterTargetVel) {
            POLLEN_TARGET_VELOCITY = TARGET_VELOCITY
            NECTAR_TARGET_VELOCITY = TARGET_VELOCITY
            lastSyncedMasterTargetVel = TARGET_VELOCITY
        }

        val shootTriggerPressed = nectarTrigger > 0.1f

        // 1. Shared-Shaft Flywheel Spin Up: Single button ('A' / spinUpLaunchers) runs ONE software
        //    velocity PIDF loop reading ONLY pollenLauncher's encoder and writes identical power
        //    to both pollenLauncher and nectarLauncher in RUN_WITHOUT_ENCODER.
        val dist = if (distanceToAprilTagInches != null && distanceToAprilTagInches > 0.0) {
            distanceToAprilTagInches
        } else {
            0.0
        }
        val sharedTarget = if (spinUpLaunchers) {
            getDistanceScaledVelocity(POLLEN_TARGET_VELOCITY, dist, tagHeightInches)
        } else {
            0.0
        }

        val pollenVelOverride = measuredPollenVelOverride ?: measuredNectarVelOverride
        driveSharedFlywheelVelocity(sharedTarget, measuredVelOverride = pollenVelOverride)
        lastCmdPollenTargetVel = sharedTarget
        lastCmdNectarTargetVel = sharedTarget

        // 2. Feeder Servo Actuation gated strictly by the single Pollen encoder velocity:
        val minAcceptablePollenVel = if (sharedTarget > 0.0) sharedTarget - MIN_VELOCITY_TOLERANCE_TICKS else POLLEN_MIN_VELOCITY
        val hasPollenFeedback = pollenVelOverride != null || robot.pollenLauncher != null

        val flywheelAtSpeed = spinUpLaunchers && sharedTarget > 0.0 &&
            hasPollenFeedback && measuredPollenVelocity >= minAcceptablePollenVel

        if (shootTriggerPressed && spinUpLaunchers) {
            if (flywheelAtSpeed) {
                isPollenFiringLatched = true
                isNectarFiringLatched = true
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
        sharedFlywheelController.stop(robot)
    }
}
