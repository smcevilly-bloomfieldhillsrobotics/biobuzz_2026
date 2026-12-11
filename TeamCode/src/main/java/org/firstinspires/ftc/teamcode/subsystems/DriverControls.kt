package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.config.Config
import com.pedropathing.drivetrain.DrivePowers
import org.firstinspires.ftc.teamcode.nextftc.NextGamepad
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.sign
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * DriverControls centralizes all input mapping for Driver 1 (Drivetrain)
 * and Driver 2 (Subsystems), utilizing NextFTC's NextGamepad.
 *
 * Dedicated controls:
 * - Driver 1: Drivetrain movement and odometry reset
 * - Driver 2: Launcher spin-up, triggers, intake, and launcher speed adjustments
 */
@Config
class DriverControls(private val driver1: NextGamepad, private val driver2: NextGamepad) {

    companion object {
        // Reference aim offset at AIM_REFERENCE_DISTANCE_INCHES (56.0"): 0.0° (camera +2.375" right parallax is already projected to robot center)
        @JvmField var STATIC_AIM_OFFSET_DEGREES = 0.0
        @JvmField var AIM_REFERENCE_DISTANCE_INCHES = 56.0
        @JvmField var AIM_ANGULAR_BIAS_DEGREES = 0.0
        @JvmField var USE_DISTANCE_PARALLAX_AIM_OFFSET = true

        // Per-barrel lateral offset from robot centerline (+ = RIGHT barrel -> positive aimOffset -> CCW robot rotation).
        // Pollen (Left) has an angled chute; Nectar (Right) sits +2.5" right of center so auto-aim applies a constant
        // distance-compensated CCW parallax offset (+atan2(2.5, D)) for Nectar while both barrels fire together.
        @JvmField var NECTAR_LATERAL_OFFSET_INCHES = 2.5

        // Auto Aim PIDF Parameters (Tunable via FTC Dashboard or AutoAimPIDTuner OpMode)
        @JvmField var KP = 0.011
        @JvmField var KD = 0.003
        @JvmField var KF = 0.09
        @JvmField var MAX_TURN_POWER = 1.0
        @JvmField var USE_GYRO_FUSED_AIM = true
        @JvmField var USE_STRAFE_LEAD_COMPENSATION = true
        @JvmField var ENABLE_BLIND_HEADING_PRETURN = true

        // Real-time Cascaded Velocity-Feedforward Auto-Aim Parameters (zero steady-state strafe lag)
        @JvmField var USE_RATE_FF_CONTROLLER = true
        @JvmField var AIM_KP_VEL = 5.5                // Desired closing angular rate (deg/s) per deg of error
        @JvmField var AIM_KV_TURN = 0.0052            // Turn power per (deg/s) (~(1.0 - KF) / 180 deg/s)
        @JvmField var AIM_KD_RATE = 0.0030            // Inner angular-rate feedback gain (power per deg/s rate error)
        @JvmField var AIM_MAX_SLEW_DEG_PER_SEC = 180.0
        @JvmField var AIM_MAX_DECEL_DEG_PER_SEC2 = 420.0
        @JvmField var AIM_KS_RAMP_DEG = 1.5           // Smooth static-friction ramp width (eliminates zero-crossing chatter)
        @JvmField var AIM_KS_MOVING_SCALE = 0.25      // Attenuates static friction feedforward while chassis is already rolling
        @JvmField var AIM_MOVING_SPEED_IN_PER_SEC = 6.0

        // Rotation-Priority Mecanum Mixing & Battery Voltage Compensation
        @JvmField var ENABLE_TURN_PRIORITY_MIXING = true
        @JvmField var TURN_PRIORITY_MAX_RESERVE = 0.75
        @JvmField var ENABLE_VOLTAGE_COMPENSATION = true
        @JvmField var NOMINAL_BATTERY_VOLTAGE = 12.5

        const val AUTO_AIM_TRIGGER_THRESHOLD = 0.1f

        @JvmStatic
        fun isLeftTriggerAutoAimPulled(driver1LeftTrigger: Float, driver2LeftTrigger: Float): Boolean =
            driver1LeftTrigger > AUTO_AIM_TRIGGER_THRESHOLD || driver2LeftTrigger > AUTO_AIM_TRIGGER_THRESHOLD

        /**
         * Computes battery-voltage-compensated turn motor power using a continuous cascaded
         * angular-velocity feedforward + inner rate loop (no deadband shutoff):
         * - Eliminates 15°–25° steady-state strafe lag by feeding `targetBearingVelDegPerSec`
         *   directly through [AIM_KV_TURN].
         * - Uses a kinematic braking ceiling `sqrt(2 * AIM_MAX_DECEL_DEG_PER_SEC2 * |err|)` so
         *   large 90°–180° blind pre-turns whip quickly and settle into the tag FOV without overshoot.
         * - Smoothly ramps static friction [KF] and attenuates it while translating (rolling wheels
         *   already overcome static breakaway friction).
         */
        @JvmStatic
        @JvmOverloads
        fun computeRateFeedforwardTurnPower(
            liveErrorDeg: Double,
            targetBearingVelDegPerSec: Double,
            measuredHeadingVelDegPerSec: Double,
            translationalSpeedInPerSec: Double = 0.0,
            batteryVoltage: Double? = null
        ): Double {
            val absErr = abs(liveErrorDeg)
            val linearClosingRate = absErr * AIM_KP_VEL
            val brakingCeiling = if (AIM_MAX_DECEL_DEG_PER_SEC2 > 1.0) {
                sqrt(2.0 * AIM_MAX_DECEL_DEG_PER_SEC2 * absErr)
            } else {
                AIM_MAX_SLEW_DEG_PER_SEC
            }
            val closingMag = min(linearClosingRate, min(brakingCeiling, AIM_MAX_SLEW_DEG_PER_SEC))
            // Positive liveErrorDeg = target is to the RIGHT -> command CW (negative angular velocity)
            val desiredClosingRate = -sign(liveErrorDeg) * closingMag
            val desiredOmegaDegPerSec = (targetBearingVelDegPerSec + desiredClosingRate)
                .coerceIn(-AIM_MAX_SLEW_DEG_PER_SEC, AIM_MAX_SLEW_DEG_PER_SEC)

            val ffVel = desiredOmegaDegPerSec * AIM_KV_TURN
            val rateFeedback = (desiredOmegaDegPerSec - measuredHeadingVelDegPerSec) * AIM_KD_RATE

            // Attenuate static breakaway friction smoothly as chassis begins rolling
            val speedFrac = if (AIM_MOVING_SPEED_IN_PER_SEC > 0.1) {
                (translationalSpeedInPerSec / AIM_MOVING_SPEED_IN_PER_SEC).coerceIn(0.0, 1.0)
            } else {
                0.0
            }
            val effectiveKs = KF * (1.0 - speedFrac * (1.0 - AIM_KS_MOVING_SCALE.coerceIn(0.0, 1.0)))
            val ksRateBand = (AIM_KP_VEL * AIM_KS_RAMP_DEG).coerceAtLeast(1.0)
            val ksRamp = (desiredOmegaDegPerSec / ksRateBand).coerceIn(-1.0, 1.0)
            val ksTerm = ksRamp * effectiveKs

            val voltScale = if (ENABLE_VOLTAGE_COMPENSATION &&
                batteryVoltage != null &&
                batteryVoltage.isFinite() &&
                batteryVoltage in 8.0..15.5
            ) {
                (NOMINAL_BATTERY_VOLTAGE / batteryVoltage).coerceIn(0.85, 1.25)
            } else {
                1.0
            }

            return ((ffVel + rateFeedback + ksTerm) * voltScale).coerceIn(-MAX_TURN_POWER, MAX_TURN_POWER)
        }

        /**
         * Rotation-priority mecanum desaturation: because `max(|FL|, |FR|, |BL|, |BR|) == |fwd| + |str| + |turn|`,
         * reserving headroom for [turn] (up to [TURN_PRIORITY_MAX_RESERVE]) and scaling `(fwd, str)`
         * proportionally ensures full-stick diagonal drives never crush auto-aim turn authority.
         */
        @JvmStatic
        fun applyTurnPriorityMixing(fwd: Double, str: Double, turn: Double): DrivePowers {
            if (!ENABLE_TURN_PRIORITY_MIXING) {
                return DrivePowers(fwd, str, turn)
            }
            val transSum = abs(fwd) + abs(str)
            val absTurn = abs(turn)
            if (transSum <= 1e-6 || transSum + absTurn <= 1.0) {
                return DrivePowers(fwd, str, turn)
            }
            val reservedTurn = min(absTurn, TURN_PRIORITY_MAX_RESERVE.coerceIn(0.0, 1.0))
            val transBudget = (1.0 - reservedTurn).coerceAtLeast(0.0)
            return if (transSum > transBudget) {
                val scale = transBudget / transSum
                DrivePowers(fwd * scale, str * scale, turn)
            } else {
                DrivePowers(fwd, str, turn)
            }
        }

        /**
         * Computes the distance-compensated lateral barrel parallax aim offset (degrees).
         * Combines [NECTAR_LATERAL_OFFSET_INCHES] (`+2.5"` right barrel -> CCW turn) with any
         * extra fine-tune [STATIC_AIM_OFFSET_DEGREES] (anchored at [AIM_REFERENCE_DISTANCE_INCHES]),
         * scaling via `atan2(totalLateralInches, distanceInches)` across 18"–100".
         */
        @JvmStatic
        @JvmOverloads
        fun computeAimOffsetDegrees(distanceInches: Double? = null): Double {
            val baseLateralInches =
                AIM_REFERENCE_DISTANCE_INCHES * tan(Math.toRadians(STATIC_AIM_OFFSET_DEGREES)) +
                    NECTAR_LATERAL_OFFSET_INCHES
            if (!USE_DISTANCE_PARALLAX_AIM_OFFSET ||
                distanceInches == null ||
                !distanceInches.isFinite() ||
                distanceInches <= 0.0
            ) {
                return Math.toDegrees(atan2(baseLateralInches, AIM_REFERENCE_DISTANCE_INCHES.coerceAtLeast(18.0))) +
                    AIM_ANGULAR_BIAS_DEGREES
            }
            val clampedDist = distanceInches.coerceAtLeast(18.0)
            return Math.toDegrees(atan2(baseLateralInches, clampedDist)) + AIM_ANGULAR_BIAS_DEGREES
        }
    }

    /** Helper for stick deadbands and exponential sensitivity scaling curves. */
    private fun getDeadbandStick(raw: Float, deadband: Float = 0.05f, exponent: Double = 1.0): Double {
        if (abs(raw) < deadband) return 0.0
        val s = sign(raw.toDouble())
        val scaled = ((abs(raw) - deadband) / (1.0 - deadband))
        return s * abs(scaled).pow(exponent)
    }

    // --- Driver 1 Controls (Continuous Drivetrain Polling) ---

    /** Normalized drive powers with stick deadband, correct signs, and inversions applied */
    val drivePowers: DrivePowers
        get() {
            val forward = -driver1.gamepad.left_stick_y.toDouble()
            val strafe = -driver1.gamepad.left_stick_x.toDouble()
            val rotate = -driver1.gamepad.right_stick_x.toDouble() // Inverted to correct rotation

            val fwd = if (abs(forward) > 0.05) forward else 0.0
            val str = if (abs(strafe) > 0.05) strafe else 0.0
            val rot = if (abs(rotate) > 0.05) rotate else 0.0

            return DrivePowers(fwd, str, rot)
        }

    private var lastErrorTx = 0.0
    private var lastTimeSec = 0.0
    private var lastVisionTimestampMs = Double.NaN
    private var lastVisionDerivative = 0.0
    private var lastAppliedAimOffsetDeg = Double.NaN
    private val gyroAimTracker = AprilTagAimOptimizer.GyroFusedAimTracker()

    /**
     * Auto-aim activates while Left Trigger (LT) is held on EITHER Gamepad 1 or Gamepad 2.
     * Releasing Left Trigger immediately restores manual rotation control.
     */
    val isAutoAimRequested: Boolean
        get() = isLeftTriggerAutoAimPulled(
            driver1LeftTrigger = driver1.gamepad.left_trigger,
            driver2LeftTrigger = driver2.gamepad.left_trigger
        )

    /**
     * Target angle offset relative to center:
     * Distance-aware Nectar barrel parallax ([NECTAR_LATERAL_OFFSET_INCHES] = `+2.5"` CCW) plus [STATIC_AIM_OFFSET_DEGREES].
     */
    fun getAimOffsetDegrees(distanceInches: Double? = null): Double {
        return computeAimOffsetDegrees(distanceInches)
    }

    /**
     * Backward-compatible property when distance is not provided.
     */
    val aimOffsetDegrees: Double
        get() = getAimOffsetDegrees(null)

    /** True ONLY when aimed within tolerance AND confirmed by a live vision tag (safe for green LED). */
    var isAimedAtTarget = false
        private set

    /** Latest live signed aiming error in degrees (gyro-fused or blind-pose backed when Pinpoint is available). */
    var lastAimErrorDegrees: Double? = null
        private set

    /** True when the last aim update used Pinpoint IMU fusion between vision frames. */
    var isUsingGyroFusion = false
        private set

    /** Active tracking source on the latest loop (`VISION_LIVE`, `FIELD_POSE_BLIND`, `LOCAL_ODOM_ANCHOR`, etc.). */
    var latestAimSource: AprilTagAimOptimizer.AimSource = AprilTagAimOptimizer.AimSource.NONE
        private set

    /** True when the latest aim solution is backed by a fresh vision frame (not blind pre-turn). */
    var isAimVisionConfirmed: Boolean = false
        private set

    /** Estimated horizontal target distance (in) from vision or 2D Pinpoint anchor/field pose. */
    var latestEstimatedDistanceInches: Double? = null
        private set

    /** Clears tracked heading & pose history (call after snapping/resetting Pinpoint coordinates). */
    fun resetAimTracker() {
        gyroAimTracker.reset()
        lastErrorTx = 0.0
        lastTimeSec = 0.0
        lastVisionTimestampMs = Double.NaN
        lastVisionDerivative = 0.0
        lastAppliedAimOffsetDeg = Double.NaN
        isAimedAtTarget = false
        lastAimErrorDegrees = null
        latestAimSource = AprilTagAimOptimizer.AimSource.NONE
        isAimVisionConfirmed = false
        latestEstimatedDistanceInches = null
    }

    /**
     * Returns drive powers with automated AprilTag centering + seamless 360° blind heading pre-turn
     * on the rotation axis, preserving full translation (forward/strafe) via Left Stick while turning.
     *
     * When [odomHeadingDeg] and [odomHeadingVelDegPerSec] are supplied from the goBILDA Pinpoint
     * IMU (and [USE_GYRO_FUSED_AIM] is enabled):
     * - Fresh Limelight frames anchor a latency-interpolated, complementary-filtered target heading
     *   and 2D Pinpoint target point.
     * - When no AprilTag is visible, seamlessly falls back to global field target ([fieldTargetXIn],
     *   [fieldTargetYIn]), local 2D Pinpoint target anchor, or [fallbackHeadingDeg] so the robot
     *   immediately starts turning along the shortest arc into the AprilTag FOV.
     * - Uses a continuous cascaded angular-velocity feedforward controller ([USE_RATE_FF_CONTROLLER])
     *   plus rotation-priority mecanum mixing ([ENABLE_TURN_PRIORITY_MIXING]) so heading stays locked
     *   in real time while driving with zero deadband ratcheting and zero strafe lag.
     */
    fun getDrivePowersWithAutoAim(
        targetTxDegrees: Double?,
        isTagValid: Boolean,
        targetDistanceInches: Double? = null,
        speedScale: Double = 1.0,
        odomHeadingDeg: Double? = null,
        odomHeadingVelDegPerSec: Double? = null,
        visionTimestampMs: Double? = null,
        visionLatencySec: Double = 0.0,
        forceAutoAim: Boolean = false,
        odomVelXInPerSec: Double = 0.0,
        odomVelYInPerSec: Double = 0.0,
        odomXIn: Double? = null,
        odomYIn: Double? = null,
        visionTagCount: Int = 1,
        fieldTargetXIn: Double? = null,
        fieldTargetYIn: Double? = null,
        fallbackHeadingDeg: Double? = null,
        batteryVoltage: Double? = null,
        allowDriver2AutoAim: Boolean = true
    ): DrivePowers {
        val forward = -driver1.gamepad.left_stick_y.toDouble() * speedScale
        val strafe = -driver1.gamepad.left_stick_x.toDouble() * speedScale
        val manualRotate = -driver1.gamepad.right_stick_x.toDouble() * speedScale // Inverted to correct rotation

        val fwd = if (abs(forward) > 0.05 * speedScale) forward else 0.0
        val str = if (abs(strafe) > 0.05 * speedScale) strafe else 0.0
        val manualRot = if (abs(manualRotate) > 0.05 * speedScale) manualRotate else 0.0

        val nowMs = System.currentTimeMillis()
        val aimOffset = getAimOffsetDegrees(targetDistanceInches)
        if (!lastAppliedAimOffsetDeg.isNaN() && abs(aimOffset - lastAppliedAimOffsetDeg) > 0.4) {
            isAimedAtTarget = false
        }
        lastAppliedAimOffsetDeg = aimOffset

        val useGyro = USE_GYRO_FUSED_AIM && odomHeadingDeg != null && odomHeadingVelDegPerSec != null
        isUsingGyroFusion = useGyro

        val liveError: Double? = if (useGyro) {
            gyroAimTracker.update(
                nowMs = nowMs,
                odomHeadingDeg = odomHeadingDeg,
                odomHeadingVelDegPerSec = odomHeadingVelDegPerSec,
                visionTxDeg = targetTxDegrees,
                visionValid = isTagValid,
                aimOffsetDeg = aimOffset,
                visionTimestampMs = visionTimestampMs,
                visionLatencySec = visionLatencySec,
                odomVelXInPerSec = odomVelXInPerSec,
                odomVelYInPerSec = odomVelYInPerSec,
                targetDistanceInches = targetDistanceInches,
                enableStrafeLead = USE_STRAFE_LEAD_COMPENSATION,
                odomXIn = odomXIn,
                odomYIn = odomYIn,
                visionTagCount = visionTagCount,
                fieldTargetXIn = if (ENABLE_BLIND_HEADING_PRETURN) fieldTargetXIn else null,
                fieldTargetYIn = if (ENABLE_BLIND_HEADING_PRETURN) fieldTargetYIn else null,
                fallbackHeadingDeg = if (ENABLE_BLIND_HEADING_PRETURN) fallbackHeadingDeg else null,
                aimOffsetForDistance = { dist -> getAimOffsetDegrees(dist) }
            )
        } else {
            gyroAimTracker.reset()
            if (isTagValid && targetTxDegrees != null) targetTxDegrees - aimOffset else null
        }

        val visionConfirmed = if (useGyro) gyroAimTracker.isVisionConfirmed else isTagValid
        latestAimSource = if (useGyro) {
            gyroAimTracker.latestAimSource
        } else if (isTagValid && targetTxDegrees != null) {
            AprilTagAimOptimizer.AimSource.VISION_LIVE
        } else {
            AprilTagAimOptimizer.AimSource.NONE
        }
        isAimVisionConfirmed = visionConfirmed
        latestEstimatedDistanceInches = if (useGyro) gyroAimTracker.latestEstimatedDistanceInches else targetDistanceInches
        lastAimErrorDegrees = liveError

        // 1. Update visual/shoot-ready aim-lock hysteresis flag (STRICTLY vision-confirmed, DECOUPLED from motor output!)
        if (visionConfirmed && liveError != null) {
            val absError = abs(liveError)
            if (isAimedAtTarget) {
                if (absError > 1.5) isAimedAtTarget = false
            } else {
                if (absError <= 0.75) isAimedAtTarget = true
            }
        } else {
            isAimedAtTarget = false
        }

        val requestedAutoAim = if (allowDriver2AutoAim) {
            isAutoAimRequested
        } else {
            driver1.gamepad.left_trigger > AUTO_AIM_TRIGGER_THRESHOLD
        }
        val autoAimActive = forceAutoAim || requestedAutoAim
        val isAutoControllingTurn = autoAimActive && liveError != null && abs(manualRot) < 0.05

        val rot = if (isAutoControllingTurn) {
            val err = liveError
            if (useGyro && USE_RATE_FF_CONTROLLER) {
                // Continuous cascaded angular-velocity feedforward + inner rate loop (zero deadband shutoff!)
                computeRateFeedforwardTurnPower(
                    liveErrorDeg = err,
                    targetBearingVelDegPerSec = gyroAimTracker.latestTargetBearingVelDegPerSec,
                    measuredHeadingVelDegPerSec = odomHeadingVelDegPerSec,
                    translationalSpeedInPerSec = hypot(odomVelXInPerSec, odomVelYInPerSec),
                    batteryVoltage = batteryVoltage
                )
            } else {
                // Legacy / vision-only fallback PDF controller
                val derivative = if (useGyro) {
                    odomHeadingVelDegPerSec - gyroAimTracker.latestTargetBearingVelDegPerSec
                } else {
                    val currentTimeSec = nowMs / 1000.0
                    val isNewVisionFrame = visionTimestampMs == null ||
                        lastVisionTimestampMs.isNaN() ||
                        visionTimestampMs != lastVisionTimestampMs
                    if (isNewVisionFrame) {
                        val dt = if (lastTimeSec > 0.0) (currentTimeSec - lastTimeSec).coerceIn(0.010, 0.15) else 0.02
                        lastVisionDerivative = if (lastTimeSec > 0.0) (err - lastErrorTx) / dt else 0.0
                        lastErrorTx = err
                        lastTimeSec = currentTimeSec
                        if (visionTimestampMs != null) {
                            lastVisionTimestampMs = visionTimestampMs
                        }
                    } else {
                        lastVisionDerivative *= 0.7
                    }
                    lastVisionDerivative
                }

                val pTerm = -err * KP
                val dTerm = -derivative * KD
                val ksRamp = (-err / AIM_KS_RAMP_DEG.coerceAtLeast(0.25)).coerceIn(-1.0, 1.0)
                val fTerm = ksRamp * KF
                (pTerm + dTerm + fTerm).coerceIn(-MAX_TURN_POWER, MAX_TURN_POWER)
            }
        } else {
            lastTimeSec = 0.0
            lastVisionTimestampMs = Double.NaN
            lastVisionDerivative = 0.0
            manualRot
        }

        return if (isAutoControllingTurn) {
            applyTurnPriorityMixing(fwd, str, rot)
        } else {
            DrivePowers(fwd, str, rot)
        }
    }

    // --- Driver 2 Controls (Continuous Mechanism Polling) ---

    // Launcher flywheels turned ON via Button 'A' (Driver 2 'A', or Driver 1 'A' in solo/fallback)
    val spinUpLaunchers: Boolean
        get() = driver2.gamepad.a || driver1.gamepad.a

    val nectarLauncherTrigger: Float
        get() = driver2.gamepad.right_trigger

    val pollenLauncherTrigger: Float
        get() = driver2.gamepad.left_trigger

    val intakeForward: Boolean
        get() = driver2.gamepad.right_bumper

    val intakeReverse: Boolean
        get() = driver2.gamepad.left_bumper

    // --- Discrete Event Bindings ---

    /**
     * Binds one-shot events using NextGamepad's onPress.
     * Driver 1 controls odometry reset.
     * Driver 2 D-Pad Up/Down controls the scooper servo.
     * Driver 2 D-Pad Left/Right controls launcher tuning.
     */
    fun bind(
        onResetOdometry: (() -> Unit)? = null,
        onScooperUp: (() -> Unit)? = null,
        onScooperDown: (() -> Unit)? = null,
        onNectarVelocityUp: (() -> Unit)? = null,
        onNectarVelocityDown: (() -> Unit)? = null,
        onPollenVelocityUp: (() -> Unit)? = null,
        onPollenVelocityDown: (() -> Unit)? = null,
    ) {
        // Driver 1: Odometry reset
        onResetOdometry?.let { driver1.back.onPress(it) }

        // Driver 2 D-Pad Up/Down: Scooper servo control (or Nectar tuning fallback)
        onScooperUp?.let { driver2.dpadUp.onPress(it) } ?: onNectarVelocityUp?.let { driver2.dpadUp.onPress(it) }
        onScooperDown?.let { driver2.dpadDown.onPress(it) } ?: onNectarVelocityDown?.let { driver2.dpadDown.onPress(it) }

        // Driver 2 D-Pad Left/Right: Speed adjustments
        onPollenVelocityUp?.let { driver2.dpadRight.onPress(it) }
        onPollenVelocityDown?.let { driver2.dpadLeft.onPress(it) }
    }
}
