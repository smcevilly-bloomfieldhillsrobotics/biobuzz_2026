package org.firstinspires.ftc.teamcode.vision

import com.acmerobotics.dashboard.config.Config
import org.firstinspires.ftc.teamcode.subsystems.IntakeLauncherSubsystem
import java.util.Locale
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Closed-loop Ball-Apex Velocity Auto-Tuner using Limelight 3A dual-pipeline feedback:
 * 1. Locks onto the elevated (`TIPPED_UP`) Hive AprilTag face on `Pipeline 0` to measure exact
 *    horizontal distance `D_horiz`, 3D slant distance `D_3D`, and live tag `ty` (anchoring camera pitch
 *    so chassis tilt / carpet seams cancel out).
 * 2. Switches to `Pipeline 1` (Yellow Pollen) or `Pipeline 2` (Red Nectar), spins the flywheel to
 *    candidate velocity `V_k`, and records `>= 100 ms` of pre-shot static background blobs to ignore.
 * 3. Pulses a single ball (`220 ms` servo + intake pulse, then `430 ms` closed-servo tracking) and
 *    evaluates the ball's vertical entry height at the Hive plane against the physical `[54", 66"]`
 *    Hive entry opening (`60.0"` sweet spot):
 *    - Uses gravity-calibrated depth `d(t)` when a `LONG` shot sails past the `66"` back lip,
 *    - Detects front-wall / front-lip bounce-outs (`SHORT`),
 *    - Uses bracketed secant interpolation + proportional stepping to converge on the `60.0"` sweet spot,
 *      back-solving base velocity `@ 56.0"` and persisting to JSON while always restoring `Pipeline 0`.
 */
@Config
class BallApexAutoTuner {

    enum class BarrelChannel(val label: String) {
        POLLEN_LEFT("Pollen (Left / Pipe 1)"),
        NECTAR_RIGHT("Nectar (Right / Pipe 2)");

        fun pipelineIndex(): Int = when (this) {
            POLLEN_LEFT -> LimelightAimingSubsystem.POLLEN_BALL_PIPELINE_INDEX
            NECTAR_RIGHT -> LimelightAimingSubsystem.NECTAR_BALL_PIPELINE_INDEX
        }
    }

    enum class Phase {
        IDLE,
        LOCK_APRILTAG,
        SPINUP_AND_BASELINE,
        LAUNCH_AND_TRACK,
        AWAIT_LABEL,
        COMPLETED,
        PAUSED_NO_BALL,
        ABORTED
    }

    enum class HumanLabel { SHORT, MADE, LONG, NO_BALL }

    enum class ShotOutcome {
        SHORT,
        IN_RIM,
        LONG,
        NO_BALL
    }

    data class ColorBlobSample(
        val txDegrees: Double,
        val tyDegrees: Double,
        val areaPercent: Double
    )

    data class TrajectoryFrame(
        val tSec: Double,
        val txDegrees: Double,
        val tyDegrees: Double,
        val areaPercent: Double
    )

    data class HiveEntryWindow(
        val robotHorizDistInches: Double,
        val camHorizDistInches: Double,
        val effectiveCamPitchDeg: Double,
        val camHeightInches: Double,
        val lowEntryHeightInches: Double,
        val sweetSpotHeightInches: Double,
        val highEntryHeightInches: Double,
        val tyLowEntryDeg: Double,
        val tySweetSpotDeg: Double,
        val tyHighEntryDeg: Double,
        val tagTxDeg: Double
    )

    data class ShotEvaluation(
        val shotNumber: Int,
        val testedVelocityTicksPerSec: Double,
        val outcome: ShotOutcome,
        val isSweetSpot: Boolean,
        val estimatedEntryHeightInches: Double,
        val tyAtHiveDeg: Double,
        val heightErrorFromSweetSpotInches: Double,
        val lateralErrorDeg: Double,
        val bouncedOffFront: Boolean,
        val sailedPastHive: Boolean,
        val validFrameCount: Int,
        val rpmDropTicksPerSec: Double,
        val trajectoryAngularSpanDeg: Double = 0.0,
        val areaShrinkRatio: Double = 1.0,
        val rejectedAsStaticClutter: Boolean = false
    )

    data class StepCommand(
        val phase: Phase,
        val isActive: Boolean,
        val desiredPipelineIndex: Int,
        val flywheelTargetVelocity: Double,
        val openLeftPollenServo: Boolean,
        val openRightNectarServo: Boolean,
        val intakePowerMagnitude: Double,
        val requestAutoAimLock: Boolean,
        val convergedBaseVelocityAt56In: Double? = null,
        val convergedShotVelocity: Double? = null,
        val convergedHorizDistInches: Double? = null,
        val completedShotEvaluation: ShotEvaluation? = null,
        val statusMessage: String = ""
    )

    companion object {
        const val GRAVITY_IN_PER_SEC2 = 386.0886

        // Tunable trajectory & convergence parameters (FTC Dashboard @Config)
        @JvmField var NOMINAL_BALL_DIAMETER_INCHES = 3.5
        @JvmField var LIP_SAFETY_MARGIN_INCHES = 1.0          // Inner clean window: [55.0", 65.0"]
        @JvmField var SWEET_SPOT_CONVERGE_BAND_INCHES = 2.75  // Converge inside 60.0" ± 2.75" ([57.25", 62.75"])
        @JvmField var REQUIRED_CONSECUTIVE_SWEET_HITS = 2
        @JvmField var MAX_AUTOTUNE_SHOTS = 6
        // Driver-2-labeled mode: after each shot the tuner waits for GP2 D-Up=LONG / D-Down=SHORT / A=MADE
        @JvmField var USE_HUMAN_LABELS = true
        @JvmField var HUMAN_LABEL_STEP_TICKS = 40.0
        @JvmField var MAX_HUMAN_LABEL_SHOTS = 12

        @JvmField var VELOCITY_GAIN_TICKS_PER_INCH = 9.0
        @JvmField var MIN_VELOCITY_STEP_TICKS = 15.0
        @JvmField var MAX_VELOCITY_STEP_TICKS = 120.0
        @JvmField var MIN_ALLOWED_VELOCITY_TICKS = 950.0
        @JvmField var MAX_ALLOWED_VELOCITY_TICKS = 2200.0

        @JvmField var MAX_LOCK_WAIT_SEC = 1.60
        @JvmField var MIN_LOCK_SETTLE_SEC = 0.18
        @JvmField var AIM_LOCK_TOLERANCE_DEG = 2.4

        @JvmField var MAX_SPINUP_WAIT_SEC = 2.20
        @JvmField var MIN_BASELINE_CAPTURE_SEC = 0.30
        @JvmField var LAUNCH_PULSE_SEC = 0.22             // Minimum feed time
        @JvmField var MAX_FEED_SEC = 0.90                 // Keep feeding until a ball exit RPM dip is seen (or this cap)
        @JvmField var BALL_EXIT_DIP_TICKS = 45.0          // RPM drop that confirms a ball left the flywheel
        @JvmField var FLIGHT_CAPTURE_AFTER_EXIT_SEC = 0.60 // Track ball for this long after the exit dip
        @JvmField var FLIGHT_CAPTURE_TOTAL_SEC = 0.65     // Legacy fallback when no exit dip is seen

        @JvmField var STATIC_BLOB_REJECT_RADIUS_DEG = 2.0
        @JvmField var MIN_BALL_AREA_PERCENT = 0.07 // Matches Limelight area_min 0.08%; rejects few-pixel Hive/floor specks
        @JvmField var MAX_BALL_AREA_PERCENT = 14.0
        // Strict ballistic motion requirements so static/vibrating Hive panels can NEVER pass as a ball:
        // A real launched ball flying radially away from the camera either shrinks >= 2x in apparent area
        // (areaShrinkRatio <= 0.50 with >= 1.8° arc) OR sweeps >= 4.5° at >= 12°/s while shrinking.
        @JvmField var REQUIRE_BALL_MOTION = true
        @JvmField var MIN_MOTION_ANGULAR_SPAN_DEG = 4.5
        @JvmField var MIN_RADIAL_MOTION_SPAN_DEG = 1.8
        @JvmField var MIN_MOTION_SPEED_DEG_PER_SEC = 12.0
        @JvmField var MAX_RADIAL_SHRINK_AREA_RATIO = 0.50
        @JvmField var MAX_STATIC_AREA_RATIO = 0.78
        const val MIN_TRAJECTORY_FRAMES = 3

        // Solid-angle scale factor on Limelight 3A (~56° x 45° FOV): kappa = R * sqrt(ta%) ≈ 9.442 * D_ball(in)
        private const val LL3A_KAPPA_PER_BALL_DIAM_INCH = 9.442

        /**
         * Robust offline ball-trajectory extraction from ALL raw color blobs seen during a shot:
         * 1. Drops blobs matching the pre-shot baseline mask.
         * 2. Drops RECURRING blobs: anything seen again at (nearly) the same image spot more than
         *    [RECUR_MIN_GAP_SEC] apart. A flying ball never returns to the same pixel; flickering
         *    Hive/field clutter does.
         * 3. Keeps the longest time-ordered chain whose frame-to-frame jumps are physically plausible.
         */
        @JvmField var RECUR_RADIUS_DEG = 1.5
        @JvmField var RECUR_MIN_GAP_SEC = 0.12
        @JvmField var MAX_CHAIN_STEP_DEG = 9.0
        @JvmField var MAX_CHAIN_GAP_SEC = 0.16

        @JvmStatic
        fun extractBallTrajectory(
            rawFrames: List<Pair<Double, List<ColorBlobSample>>>,
            staticBackground: List<ColorBlobSample>
        ): List<TrajectoryFrame> {
            data class Cand(val t: Double, val b: ColorBlobSample)
            val cands = ArrayList<Cand>()
            for ((t, blobs) in rawFrames) {
                for (b in blobs) {
                    if (b.areaPercent !in MIN_BALL_AREA_PERCENT..MAX_BALL_AREA_PERCENT) continue
                    if (!b.txDegrees.isFinite() || !b.tyDegrees.isFinite()) continue
                    val masked = staticBackground.any { bg ->
                        hypot(b.txDegrees - bg.txDegrees, b.tyDegrees - bg.tyDegrees) <= STATIC_BLOB_REJECT_RADIUS_DEG &&
                            b.areaPercent in (bg.areaPercent * 0.55)..(bg.areaPercent * 1.85)
                    }
                    if (!masked) cands.add(Cand(t, b))
                }
            }
            if (cands.isEmpty()) return emptyList()

            val recurring = BooleanArray(cands.size)
            for (i in cands.indices) {
                for (j in i + 1 until cands.size) {
                    if (abs(cands[i].t - cands[j].t) < RECUR_MIN_GAP_SEC) continue
                    val d = hypot(cands[i].b.txDegrees - cands[j].b.txDegrees, cands[i].b.tyDegrees - cands[j].b.tyDegrees)
                    // A ball flying straight away can sit near the same pixel, but it SHRINKS; clutter keeps its size
                    val areaRatio = cands[j].b.areaPercent / cands[i].b.areaPercent.coerceAtLeast(1e-6)
                    if (d <= RECUR_RADIUS_DEG && areaRatio in 0.72..1.39) {
                        recurring[i] = true
                        recurring[j] = true
                    }
                }
            }
            val moving = cands.filterIndexed { idx, _ -> !recurring[idx] }.sortedBy { it.t }
            if (moving.isEmpty()) return emptyList()

            // Longest plausible chain (DP over time-ordered candidates, one point per frame time)
            val n = moving.size
            val best = IntArray(n) { 1 }
            val prev = IntArray(n) { -1 }
            for (i in 0 until n) {
                for (j in 0 until i) {
                    val dt = moving[i].t - moving[j].t
                    if (dt <= 1e-4 || dt > MAX_CHAIN_GAP_SEC) continue
                    val step = hypot(moving[i].b.txDegrees - moving[j].b.txDegrees, moving[i].b.tyDegrees - moving[j].b.tyDegrees)
                    if (step > MAX_CHAIN_STEP_DEG) continue
                    if (best[j] + 1 > best[i]) {
                        best[i] = best[j] + 1
                        prev[i] = j
                    }
                }
            }
            var end = 0
            for (i in 1 until n) if (best[i] > best[end]) end = i
            val chain = ArrayList<TrajectoryFrame>()
            var k = end
            while (k >= 0) {
                val c = moving[k]
                chain.add(TrajectoryFrame(c.t, c.b.txDegrees, c.b.tyDegrees, c.b.areaPercent))
                k = prev[k]
            }
            chain.reverse()
            return chain
        }

        /**
         * Builds the expected vertical screen-angle window `[tyLowEntryDeg, tyHighEntryDeg]` centered
         * on [sweetSpotHeightInches] (`60.0"` default), anchored to the live AprilTag `ty` when available
         * so camera mount flex or floor tilt cancels out automatically.
         */
        @JvmStatic
        @JvmOverloads
        fun computeHiveEntryWindow(
            robotHorizDistInches: Double,
            mount: AprilTagAimOptimizer.CameraMount = AprilTagAimOptimizer.CameraMount(),
            tagTy2dDeg: Double? = null,
            tagKnownHeightInches: Double = AprilTagAimOptimizer.DEFAULT_TIPPED_UP_HEIGHT_INCHES,
            lowEntryHeightInches: Double = AprilTagAimOptimizer.HIVE_TIPPED_UP_ENTRY_MIN_HEIGHT_INCHES,
            sweetSpotHeightInches: Double = AprilTagAimOptimizer.HIVE_TIPPED_UP_ENTRY_SWEET_SPOT_HEIGHT_INCHES,
            highEntryHeightInches: Double = AprilTagAimOptimizer.HIVE_TIPPED_UP_ENTRY_MAX_HEIGHT_INCHES,
            tagTxDeg: Double = 0.0
        ): HiveEntryWindow {
            val camHorizDist = (robotHorizDistInches - mount.offsetForwardInches).coerceAtLeast(12.0)
            val effectivePitchDeg = if (tagTy2dDeg != null && tagTy2dDeg.isFinite()) {
                val expectedTagElevDeg = Math.toDegrees(atan2(tagKnownHeightInches - mount.heightInches, camHorizDist))
                val solvedPitch = expectedTagElevDeg - tagTy2dDeg
                solvedPitch.coerceIn(mount.pitchUpDegrees - 8.0, mount.pitchUpDegrees + 8.0)
            } else {
                mount.pitchUpDegrees
            }

            fun heightToTy(heightIn: Double): Double {
                val elevDeg = Math.toDegrees(atan2(heightIn - mount.heightInches, camHorizDist))
                return elevDeg - effectivePitchDeg
            }

            return HiveEntryWindow(
                robotHorizDistInches = robotHorizDistInches,
                camHorizDistInches = camHorizDist,
                effectiveCamPitchDeg = effectivePitchDeg,
                camHeightInches = mount.heightInches,
                lowEntryHeightInches = lowEntryHeightInches,
                sweetSpotHeightInches = sweetSpotHeightInches,
                highEntryHeightInches = highEntryHeightInches,
                tyLowEntryDeg = heightToTy(lowEntryHeightInches),
                tySweetSpotDeg = heightToTy(sweetSpotHeightInches),
                tyHighEntryDeg = heightToTy(highEntryHeightInches),
                tagTxDeg = tagTxDeg
            )
        }

        /**
         * Selects the best moving ball blob from a frame's color detections while rejecting static
         * background blobs recorded during the pre-shot baseline.
         */
        @JvmStatic
        fun selectMovingBallBlob(
            candidates: List<ColorBlobSample>,
            staticBackground: List<ColorBlobSample>,
            previousBall: ColorBlobSample? = null
        ): ColorBlobSample? {
            if (candidates.isEmpty()) return null
            val moving = candidates.filter { c ->
                c.areaPercent in MIN_BALL_AREA_PERCENT..MAX_BALL_AREA_PERCENT &&
                    c.txDegrees.isFinite() && c.tyDegrees.isFinite() &&
                    staticBackground.none { bg ->
                        val angularDist = hypot(c.txDegrees - bg.txDegrees, c.tyDegrees - bg.tyDegrees)
                        val radius = if (previousBall != null) STATIC_BLOB_REJECT_RADIUS_DEG * 0.6 else STATIC_BLOB_REJECT_RADIUS_DEG
                        val minRatio = if (previousBall != null) 0.70 else 0.55
                        val maxRatio = if (previousBall != null) 1.45 else 1.85
                        val similarArea = c.areaPercent in (bg.areaPercent * minRatio)..(bg.areaPercent * maxRatio)
                        angularDist <= radius && similarArea
                    }
            }
            if (moving.isEmpty()) return null
            if (previousBall == null) {
                return moving.maxByOrNull { it.areaPercent }
            }
            return moving.minByOrNull { c ->
                val jumpDeg = hypot(c.txDegrees - previousBall.txDegrees, c.tyDegrees - previousBall.tyDegrees)
                jumpDeg - min(c.areaPercent, 2.0) * 0.5
            }
        }

        /**
         * Evaluates a captured single-ball trajectory against the `[54", 66"]` Hive entry opening (`60"` sweet spot).
         */
        @JvmStatic
        fun evaluateTrajectory(
            shotNumber: Int,
            testedVelocityTicksPerSec: Double,
            rawFrames: List<TrajectoryFrame>,
            window: HiveEntryWindow,
            rpmDropTicksPerSec: Double = 0.0
        ): ShotEvaluation {
            val valid = rawFrames
                .filter {
                    it.tSec.isFinite() &&
                        it.txDegrees.isFinite() &&
                        it.tyDegrees.isFinite() &&
                        it.areaPercent in MIN_BALL_AREA_PERCENT..MAX_BALL_AREA_PERCENT
                }
                .sortedBy { it.tSec }

            if (valid.size < MIN_TRAJECTORY_FRAMES) {
                return ShotEvaluation(
                    shotNumber = shotNumber,
                    testedVelocityTicksPerSec = testedVelocityTicksPerSec,
                    outcome = ShotOutcome.NO_BALL,
                    isSweetSpot = false,
                    estimatedEntryHeightInches = Double.NaN,
                    tyAtHiveDeg = Double.NaN,
                    heightErrorFromSweetSpotInches = 0.0,
                    lateralErrorDeg = 0.0,
                    bouncedOffFront = false,
                    sailedPastHive = false,
                    validFrameCount = valid.size,
                    rpmDropTicksPerSec = rpmDropTicksPerSec
                )
            }

            // Strip any frames belonging to a stationary Hive reflection/glare spot (a real ball under
            // gravity never sits within < 0.7° of the same pixel at constant area for >= 3 consecutive frames).
            val motionFiltered = if (REQUIRE_BALL_MOTION) {
                stripStationaryClutterFrames(valid)
            } else {
                valid
            }

            if (motionFiltered.size < MIN_TRAJECTORY_FRAMES) {
                val rawSpan = computeAngularSpanDeg(valid)
                return ShotEvaluation(
                    shotNumber = shotNumber,
                    testedVelocityTicksPerSec = testedVelocityTicksPerSec,
                    outcome = ShotOutcome.NO_BALL,
                    isSweetSpot = false,
                    estimatedEntryHeightInches = Double.NaN,
                    tyAtHiveDeg = Double.NaN,
                    heightErrorFromSweetSpotInches = 0.0,
                    lateralErrorDeg = 0.0,
                    bouncedOffFront = false,
                    sailedPastHive = false,
                    validFrameCount = motionFiltered.size,
                    rpmDropTicksPerSec = rpmDropTicksPerSec,
                    trajectoryAngularSpanDeg = rawSpan,
                    areaShrinkRatio = 1.0,
                    rejectedAsStaticClutter = valid.size >= MIN_TRAJECTORY_FRAMES
                )
            }

            // Interior 3-point median smoothing wipes 1-frame pixel contour spikes while preserving endpoints
            val smoothed = motionFiltered.mapIndexed { idx, f ->
                if (idx == 0 || idx == motionFiltered.lastIndex) {
                    f
                } else {
                    f.copy(
                        tyDegrees = median3(motionFiltered[idx - 1].tyDegrees, f.tyDegrees, motionFiltered[idx + 1].tyDegrees),
                        areaPercent = median3(motionFiltered[idx - 1].areaPercent, f.areaPercent, motionFiltered[idx + 1].areaPercent)
                    )
                }
            }

            val angularSpanDeg = computeAngularSpanDeg(smoothed)
            val totalTimeSec = (smoothed.last().tSec - smoothed.first().tSec).coerceAtLeast(1e-3)
            val avgSpeedDegPerSec = angularSpanDeg / totalTimeSec
            val maxArea = smoothed.maxOf { it.areaPercent }.coerceAtLeast(1e-6)
            val minArea = smoothed.minOf { it.areaPercent }
            val areaShrinkRatio = minArea / maxArea

            // Hard ballistic motion gate: reject static/vibrating Hive parts that neither shrink radially
            // away from the camera nor sweep across the image at projectile speed.
            if (REQUIRE_BALL_MOTION) {
                val hasRadialDepthMotion = areaShrinkRatio <= MAX_RADIAL_SHRINK_AREA_RATIO &&
                    angularSpanDeg >= MIN_RADIAL_MOTION_SPAN_DEG
                val hasAngularArcMotion = angularSpanDeg >= MIN_MOTION_ANGULAR_SPAN_DEG &&
                    avgSpeedDegPerSec >= MIN_MOTION_SPEED_DEG_PER_SEC &&
                    areaShrinkRatio <= MAX_STATIC_AREA_RATIO
                if (!hasRadialDepthMotion && !hasAngularArcMotion) {
                    return ShotEvaluation(
                        shotNumber = shotNumber,
                        testedVelocityTicksPerSec = testedVelocityTicksPerSec,
                        outcome = ShotOutcome.NO_BALL,
                        isSweetSpot = false,
                        estimatedEntryHeightInches = Double.NaN,
                        tyAtHiveDeg = Double.NaN,
                        heightErrorFromSweetSpotInches = 0.0,
                        lateralErrorDeg = 0.0,
                        bouncedOffFront = false,
                        sailedPastHive = false,
                        validFrameCount = smoothed.size,
                        rpmDropTicksPerSec = rpmDropTicksPerSec,
                        trajectoryAngularSpanDeg = angularSpanDeg,
                        areaShrinkRatio = areaShrinkRatio,
                        rejectedAsStaticClutter = true
                    )
                }
            }

            // Segment forward flight (ball moving away -> area shrinking) vs. front-wall impact rebound
            var farIdx = 0
            var minAreaSoFar = smoothed[0].areaPercent
            for (i in 1..smoothed.lastIndex) {
                val cur = smoothed[i]
                val prev = smoothed[i - 1]
                val sharpDownPlunge = (cur.tyDegrees - prev.tyDegrees) < -3.5 && cur.areaPercent >= minAreaSoFar * 1.12
                if (sharpDownPlunge) break
                if (cur.areaPercent <= minAreaSoFar * 1.12) {
                    farIdx = i
                    if (cur.areaPercent < minAreaSoFar) {
                        minAreaSoFar = cur.areaPercent
                    }
                }
            }

            // Detect post-impact front-wall / lip bounce: ball drops below the 54" low lip without shrinking behind Hive
            var postBounceFramesBelowLip = 0
            for (j in (farIdx + 1)..smoothed.lastIndex) {
                if (smoothed[j].tyDegrees < window.tyLowEntryDeg - 1.0 &&
                    smoothed[j].areaPercent >= minAreaSoFar * 0.85
                ) {
                    postBounceFramesBelowLip++
                }
            }
            val bouncedOffFront = postBounceFramesBelowLip >= 2 ||
                (farIdx < smoothed.lastIndex &&
                    smoothed.last().tyDegrees < window.tyLowEntryDeg - 2.0 &&
                    smoothed.last().areaPercent >= minAreaSoFar * 1.18)

            // Estimate 3D scale factor kappa = R * sqrt(ta%) from gravity d^2(y_tilde)/dt^2 = -g / (2 * kappa)
            // across the forward-flight segment [0..farIdx], falling back to nominal ball diameter if short.
            val forwardFrames = smoothed.subList(0, farIdx + 1)
            val kappa = estimateGravityKappa(forwardFrames, window.effectiveCamPitchDeg)
            val horizDists = forwardFrames.map { f ->
                val elevRad = Math.toRadians(window.effectiveCamPitchDeg + f.tyDegrees)
                kappa * cos(elevRad) / sqrt(f.areaPercent)
            }
            val maxForwardHorizDist = horizDists.maxOrNull() ?: 0.0
            val sailedPastHive = !bouncedOffFront &&
                forwardFrames.size >= 4 &&
                maxForwardHorizDist > window.camHorizDistInches * 1.18

            val (tyAtHiveDeg, txAtHiveDeg) = if (sailedPastHive) {
                interpolateAngleAtDistance(forwardFrames, horizDists, window.camHorizDistInches)
            } else {
                val endFrame = forwardFrames.last()
                if (forwardFrames.size >= 2) {
                    val prevFrame = forwardFrames[forwardFrames.lastIndex - 1]
                    // Blend 75% terminal + 25% pre-terminal to guard against partial bottom-clipping on occlusion
                    Pair(
                        0.75 * endFrame.tyDegrees + 0.25 * prevFrame.tyDegrees,
                        0.75 * endFrame.txDegrees + 0.25 * prevFrame.txDegrees
                    )
                } else {
                    Pair(endFrame.tyDegrees, endFrame.txDegrees)
                }
            }

            val rawHeightIn = window.camHeightInches +
                window.camHorizDistInches * tan(Math.toRadians(window.effectiveCamPitchDeg + tyAtHiveDeg))

            val effectiveHeightIn = when {
                bouncedOffFront -> min(rawHeightIn, window.lowEntryHeightInches - 0.5)
                sailedPastHive -> max(rawHeightIn, window.highEntryHeightInches + 0.5)
                else -> rawHeightIn
            }

            val cleanMinH = window.lowEntryHeightInches + LIP_SAFETY_MARGIN_INCHES
            val cleanMaxH = window.highEntryHeightInches - LIP_SAFETY_MARGIN_INCHES

            val outcome = when {
                bouncedOffFront || effectiveHeightIn < cleanMinH -> ShotOutcome.SHORT
                sailedPastHive || effectiveHeightIn > cleanMaxH -> ShotOutcome.LONG
                else -> ShotOutcome.IN_RIM
            }

            val heightErrorIn = window.sweetSpotHeightInches - effectiveHeightIn
            val isSweetSpot = outcome == ShotOutcome.IN_RIM &&
                abs(heightErrorIn) <= SWEET_SPOT_CONVERGE_BAND_INCHES

            return ShotEvaluation(
                shotNumber = shotNumber,
                testedVelocityTicksPerSec = testedVelocityTicksPerSec,
                outcome = outcome,
                isSweetSpot = isSweetSpot,
                estimatedEntryHeightInches = effectiveHeightIn,
                tyAtHiveDeg = tyAtHiveDeg,
                heightErrorFromSweetSpotInches = heightErrorIn,
                lateralErrorDeg = txAtHiveDeg - window.tagTxDeg,
                bouncedOffFront = bouncedOffFront,
                sailedPastHive = sailedPastHive,
                validFrameCount = smoothed.size,
                rpmDropTicksPerSec = rpmDropTicksPerSec,
                trajectoryAngularSpanDeg = angularSpanDeg,
                areaShrinkRatio = areaShrinkRatio,
                rejectedAsStaticClutter = false
            )
        }

        private fun computeAngularSpanDeg(frames: List<TrajectoryFrame>): Double {
            if (frames.size < 2) return 0.0
            val minTx = frames.minOf { it.txDegrees }
            val maxTx = frames.maxOf { it.txDegrees }
            val minTy = frames.minOf { it.tyDegrees }
            val maxTy = frames.maxOf { it.tyDegrees }
            return hypot(maxTx - minTx, maxTy - minTy)
        }

        /**
         * Removes consecutive runs of stationary blobs (`< 0.7°` motion AND `< 25%` area change across
         * 3+ consecutive frames), which can only come from a static Hive panel or wall banner—never a
         * projectile moving under gravity.
         */
        private fun stripStationaryClutterFrames(frames: List<TrajectoryFrame>): List<TrajectoryFrame> {
            if (frames.size < MIN_TRAJECTORY_FRAMES) return frames
            val isStatic = BooleanArray(frames.size)
            var runStart = 0
            while (runStart < frames.size) {
                var runEnd = runStart
                val anchor = frames[runStart]
                while (runEnd + 1 < frames.size) {
                    val nxt = frames[runEnd + 1]
                    val dist = hypot(nxt.txDegrees - anchor.txDegrees, nxt.tyDegrees - anchor.tyDegrees)
                    val areaRatio = nxt.areaPercent / anchor.areaPercent.coerceAtLeast(1e-6)
                    if (dist <= 0.75 && areaRatio in 0.75..1.33) {
                        runEnd++
                    } else {
                        break
                    }
                }
                if (runEnd - runStart + 1 >= 3) {
                    for (k in runStart..runEnd) isStatic[k] = true
                }
                runStart = runEnd + 1
            }
            return frames.filterIndexed { idx, _ -> !isStatic[idx] }
        }

        private fun median3(a: Double, b: Double, c: Double): Double =
            max(min(a, b), min(max(a, b), c))

        /**
         * Fits `y_tilde(t) = sin(pitch + ty) / sqrt(ta%) ≈ c0 + c1*t + c2*t^2` on forward-flight samples
         * to recover `kappa = -g / (2 * c2)` independent of launcher offset and ball size, clamped to
         * physical FTC ball diameters `[2.0", 6.0"]` (`kappa in [18.5, 57.0]`).
         */
        private fun estimateGravityKappa(
            forwardFrames: List<TrajectoryFrame>,
            effectiveCamPitchDeg: Double
        ): Double {
            val nominalKappa = (LL3A_KAPPA_PER_BALL_DIAM_INCH * NOMINAL_BALL_DIAMETER_INCHES)
                .coerceIn(18.5, 57.0)
            if (forwardFrames.size < 4) return nominalKappa
            val t0 = forwardFrames.first().tSec
            val spanSec = forwardFrames.last().tSec - t0
            if (spanSec < 0.12) return nominalKappa

            // Normal equations for 3x3 quadratic OLS: sum(t^k) and sum(t^k * y_tilde)
            var s0 = 0.0; var s1 = 0.0; var s2 = 0.0; var s3 = 0.0; var s4 = 0.0
            var sy0 = 0.0; var sy1 = 0.0; var sy2 = 0.0
            for (f in forwardFrames) {
                val t = f.tSec - t0
                val t2 = t * t
                val elevRad = Math.toRadians(effectiveCamPitchDeg + f.tyDegrees)
                val yTilde = sin(elevRad) / sqrt(f.areaPercent)
                s0 += 1.0
                s1 += t
                s2 += t2
                s3 += t2 * t
                s4 += t2 * t2
                sy0 += yTilde
                sy1 += t * yTilde
                sy2 += t2 * yTilde
            }
            val c2 = solveQuadraticC2(s0, s1, s2, s3, s4, sy0, sy1, sy2) ?: return nominalKappa
            if (!c2.isFinite() || c2 >= -1.5) return nominalKappa
            val gravKappa = -(0.5 * GRAVITY_IN_PER_SEC2) / c2
            return if (gravKappa in 18.5..57.0) gravKappa else nominalKappa
        }

        private fun solveQuadraticC2(
            s0: Double, s1: Double, s2: Double, s3: Double, s4: Double,
            sy0: Double, sy1: Double, sy2: Double
        ): Double? {
            val det = s0 * (s2 * s4 - s3 * s3) -
                s1 * (s1 * s4 - s2 * s3) +
                s2 * (s1 * s3 - s2 * s2)
            if (abs(det) < 1e-11) return null
            val detC2 = s0 * (s2 * sy2 - sy1 * s3) -
                s1 * (s1 * sy2 - sy1 * s2) +
                sy0 * (s1 * s3 - s2 * s2)
            return detC2 / det
        }

        private fun interpolateAngleAtDistance(
            frames: List<TrajectoryFrame>,
            horizDists: List<Double>,
            targetDistIn: Double
        ): Pair<Double, Double> {
            for (i in 1..horizDists.lastIndex) {
                val d0 = horizDists[i - 1]
                val d1 = horizDists[i]
                if ((d0 <= targetDistIn && d1 >= targetDistIn) || (d1 <= targetDistIn && d0 >= targetDistIn)) {
                    val denom = d1 - d0
                    val alpha = if (abs(denom) > 1e-6) ((targetDistIn - d0) / denom).coerceIn(0.0, 1.0) else 0.5
                    val ty = frames[i - 1].tyDegrees + alpha * (frames[i].tyDegrees - frames[i - 1].tyDegrees)
                    val tx = frames[i - 1].txDegrees + alpha * (frames[i].txDegrees - frames[i - 1].txDegrees)
                    return Pair(ty, tx)
                }
            }
            val closestIdx = horizDists.indices.minByOrNull { abs(horizDists[it] - targetDistIn) } ?: horizDists.lastIndex
            return Pair(frames[closestIdx].tyDegrees, frames[closestIdx].txDegrees)
        }
    }

    var phase: Phase = Phase.IDLE
        private set

    var barrelChannel: BarrelChannel = BarrelChannel.POLLEN_LEFT
        private set

    var candidateVelocityTicksPerSec: Double = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
        private set

    var lockedWindow: HiveEntryWindow? = null
        private set

    var lockedHiveState: HiveCellState = HiveCellState.TIPPED_UP
        private set

    var lockedTagHeightInches: Double? = null
        private set

    var shotsFired: Int = 0
        private set

    var consecutiveSweetSpotHits: Int = 0
        private set

    var lastShotEvaluation: ShotEvaluation? = null
        private set

    var statusMessage: String = "Idle"
        private set

    val isRunning: Boolean
        get() = phase == Phase.LOCK_APRILTAG ||
            phase == Phase.SPINUP_AND_BASELINE ||
            phase == Phase.LAUNCH_AND_TRACK ||
            phase == Phase.AWAIT_LABEL

    val isAwaitingLabel: Boolean
        get() = phase == Phase.AWAIT_LABEL

    private var pendingWindow: HiveEntryWindow? = null
    private var pendingShotNum: Int = 0
    private val madeVelocities = ArrayList<Double>()

    private var phaseStartSec: Double = 0.0
    private var aimSettledSinceSec: Double = Double.NaN
    private var baselineStartSec: Double = Double.NaN
    private var preShotVelocityTicksPerSec: Double = 0.0
    private var minVelocityDuringShotTicksPerSec: Double = 0.0

    private val staticBackgroundBlobs = ArrayList<ColorBlobSample>(16)
    private val trajectoryFrames = ArrayList<TrajectoryFrame>(64)
    private val shotRawFrames = ArrayList<Pair<Double, List<ColorBlobSample>>>(64)
    private var previousTrackedBall: ColorBlobSample? = null
    private var ballExitSec: Double = Double.NaN

    // Per-shot vision diagnostics (logged so we can see why a ball was/wasn't tracked)
    var shotRawBlobFrames: Int = 0
        private set
    var shotMaxRawBlobs: Int = 0
        private set
    var shotSelectedFrames: Int = 0
        private set
    val staticMaskCount: Int
        get() = staticBackgroundBlobs.size
    var lastFrameRawBlobs: List<ColorBlobSample> = emptyList()
        private set
    var lastFrameSelected: ColorBlobSample? = null
        private set

    // Highest-velocity shot below 60" (vel, heightIn) and lowest-velocity shot above 60" (vel, heightIn)
    private var lowBracket: Pair<Double, Double>? = null
    private var highBracket: Pair<Double, Double>? = null

    /**
     * Starts (or resumes after `PAUSED_NO_BALL`) a closed-loop Ball-Apex velocity auto-tune sequence.
     */
    fun start(
        channel: BarrelChannel,
        nowSec: Double,
        initialVelocityTicksPerSec: Double,
        preserveBracketsIfSameChannel: Boolean = true
    ) {
        val keepBrackets = preserveBracketsIfSameChannel &&
            phase == Phase.PAUSED_NO_BALL &&
            barrelChannel == channel
        barrelChannel = channel
        candidateVelocityTicksPerSec = initialVelocityTicksPerSec
            .coerceIn(MIN_ALLOWED_VELOCITY_TICKS, MAX_ALLOWED_VELOCITY_TICKS)
        if (!keepBrackets) {
            shotsFired = 0
            consecutiveSweetSpotHits = 0
            lowBracket = null
            highBracket = null
            lastShotEvaluation = null
            madeVelocities.clear()
        }
        enterLockAprilTag(nowSec, "Apex Tune [${channel.label}]: Locking Hive AprilTag on Pipe 0...")
    }

    fun abort(reason: String): StepCommand {
        phase = Phase.ABORTED
        statusMessage = "Apex Tune Aborted: $reason"
        return StepCommand(
            phase = Phase.ABORTED,
            isActive = false,
            desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
            flywheelTargetVelocity = 0.0,
            openLeftPollenServo = false,
            openRightNectarServo = false,
            intakePowerMagnitude = 0.0,
            requestAutoAimLock = false,
            statusMessage = statusMessage
        )
    }

    /**
     * Advances the Ball-Apex Auto-Tuner by one control-loop tick.
     */
    fun update(
        nowSec: Double,
        measuredFlywheelVelTicksPerSec: Double,
        aprilTag: LimelightAimingSubsystem.AprilTagTarget?,
        filteredHorizDistInches: Double?,
        aimErrorDeg: Double?,
        reportedPipelineIndex: Int?,
        colorBlobs: List<ColorBlobSample>,
        mount: AprilTagAimOptimizer.CameraMount = LimelightAimingSubsystem.currentCameraMount()
    ): StepCommand {
        return when (phase) {
            Phase.LOCK_APRILTAG -> updateLockAprilTag(
                nowSec = nowSec,
                aprilTag = aprilTag,
                filteredHorizDistInches = filteredHorizDistInches,
                aimErrorDeg = aimErrorDeg,
                mount = mount
            )
            Phase.SPINUP_AND_BASELINE -> updateSpinupAndBaseline(
                nowSec = nowSec,
                measuredVel = measuredFlywheelVelTicksPerSec,
                reportedPipelineIndex = reportedPipelineIndex,
                colorBlobs = colorBlobs
            )
            Phase.LAUNCH_AND_TRACK -> updateLaunchAndTrack(
                nowSec = nowSec,
                measuredVel = measuredFlywheelVelTicksPerSec,
                colorBlobs = colorBlobs
            )
            Phase.AWAIT_LABEL -> StepCommand(
                phase = Phase.AWAIT_LABEL,
                isActive = true,
                desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
                flywheelTargetVelocity = candidateVelocityTicksPerSec, // keep spinning for the next shot
                openLeftPollenServo = false,
                openRightNectarServo = false,
                intakePowerMagnitude = 0.0,
                requestAutoAimLock = true,
                statusMessage = statusMessage
            )
            else -> StepCommand(
                phase = phase,
                isActive = false,
                desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
                flywheelTargetVelocity = 0.0,
                openLeftPollenServo = false,
                openRightNectarServo = false,
                intakePowerMagnitude = 0.0,
                requestAutoAimLock = false,
                statusMessage = statusMessage
            )
        }
    }

    private fun enterLockAprilTag(nowSec: Double, msg: String) {
        phase = Phase.LOCK_APRILTAG
        phaseStartSec = nowSec
        aimSettledSinceSec = Double.NaN
        statusMessage = msg
    }

    private fun updateLockAprilTag(
        nowSec: Double,
        aprilTag: LimelightAimingSubsystem.AprilTagTarget?,
        filteredHorizDistInches: Double?,
        aimErrorDeg: Double?,
        mount: AprilTagAimOptimizer.CameraMount
    ): StepCommand {
        val elapsed = nowSec - phaseStartSec
        val validUpTag = aprilTag != null &&
            aprilTag.isValid &&
            aprilTag.hiveState == HiveCellState.TIPPED_UP &&
            aprilTag.horizontalDistanceInches > 16.0

        if (validUpTag && aprilTag != null) {
            val horizDist = filteredHorizDistInches?.takeIf { it > 16.0 } ?: aprilTag.horizontalDistanceInches
            val err = abs(aimErrorDeg ?: aprilTag.txDegrees)
            if (err <= AIM_LOCK_TOLERANCE_DEG) {
                if (aimSettledSinceSec.isNaN()) {
                    aimSettledSinceSec = nowSec
                }
                if (nowSec - aimSettledSinceSec >= MIN_LOCK_SETTLE_SEC) {
                    lockedHiveState = aprilTag.hiveState
                    lockedTagHeightInches = aprilTag.avgTagHeightInches
                    lockedWindow = computeHiveEntryWindow(
                        robotHorizDistInches = horizDist,
                        mount = mount,
                        tagTy2dDeg = aprilTag.avgTy2dDegrees,
                        tagKnownHeightInches = LimelightAimingSubsystem.TIPPED_UP_TAG_HEIGHT_INCHES,
                        lowEntryHeightInches = LimelightAimingSubsystem.TIPPED_UP_HIVE_ENTRY_MIN_HEIGHT_INCHES,
                        sweetSpotHeightInches = LimelightAimingSubsystem.TIPPED_UP_HIVE_TARGET_HEIGHT_INCHES,
                        highEntryHeightInches = LimelightAimingSubsystem.TIPPED_UP_HIVE_ENTRY_MAX_HEIGHT_INCHES,
                        tagTxDeg = aprilTag.txDegrees
                    )
                    phase = Phase.SPINUP_AND_BASELINE
                    phaseStartSec = nowSec
                    baselineStartSec = Double.NaN
                    staticBackgroundBlobs.clear()
                    statusMessage = String.format(
                        Locale.US,
                        "Apex #%d: Locked %.1f\" -> Pipe %d & Spin %.0f ticks/s",
                        shotsFired + 1,
                        horizDist,
                        barrelChannel.pipelineIndex(),
                        candidateVelocityTicksPerSec
                    )
                    return StepCommand(
                        phase = phase,
                        isActive = true,
                        desiredPipelineIndex = barrelChannel.pipelineIndex(),
                        flywheelTargetVelocity = candidateVelocityTicksPerSec,
                        openLeftPollenServo = false,
                        openRightNectarServo = false,
                        intakePowerMagnitude = 0.0,
                        requestAutoAimLock = false,
                        statusMessage = statusMessage
                    )
                }
            } else {
                aimSettledSinceSec = Double.NaN
            }
        } else {
            aimSettledSinceSec = Double.NaN
        }

        if (elapsed > MAX_LOCK_WAIT_SEC) {
            return abort("Could not lock elevated Hive AprilTag on Pipeline 0 within ${String.format(Locale.US, "%.1fs", MAX_LOCK_WAIT_SEC)}")
        }

        return StepCommand(
            phase = Phase.LOCK_APRILTAG,
            isActive = true,
            desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
            flywheelTargetVelocity = candidateVelocityTicksPerSec,
            openLeftPollenServo = false,
            openRightNectarServo = false,
            intakePowerMagnitude = 0.0,
            requestAutoAimLock = true,
            statusMessage = statusMessage
        )
    }

    private fun updateSpinupAndBaseline(
        nowSec: Double,
        measuredVel: Double,
        reportedPipelineIndex: Int?,
        colorBlobs: List<ColorBlobSample>
    ): StepCommand {
        val targetPipe = barrelChannel.pipelineIndex()
        val elapsed = nowSec - phaseStartSec
        val pipeConfirmed = reportedPipelineIndex == targetPipe

        if (pipeConfirmed) {
            if (baselineStartSec.isNaN()) {
                baselineStartSec = nowSec
            }
            for (blob in colorBlobs) {
                if (blob.areaPercent <= 0.0 || !blob.txDegrees.isFinite() || !blob.tyDegrees.isFinite()) continue
                val alreadyRecorded = staticBackgroundBlobs.any { bg ->
                    hypot(blob.txDegrees - bg.txDegrees, blob.tyDegrees - bg.tyDegrees) <= 1.5
                }
                if (!alreadyRecorded && staticBackgroundBlobs.size < 24) {
                    staticBackgroundBlobs.add(blob)
                }
            }
        }

        val baselineReady = !baselineStartSec.isNaN() && (nowSec - baselineStartSec) >= MIN_BASELINE_CAPTURE_SEC
        val velReady = abs(measuredVel - candidateVelocityTicksPerSec) <= IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS

        if ((baselineReady && velReady) || (baselineReady && elapsed >= MAX_SPINUP_WAIT_SEC)) {
            phase = Phase.LAUNCH_AND_TRACK
            phaseStartSec = nowSec
            preShotVelocityTicksPerSec = measuredVel
            minVelocityDuringShotTicksPerSec = measuredVel
            trajectoryFrames.clear()
            shotRawFrames.clear()
            previousTrackedBall = null
            ballExitSec = Double.NaN
            shotRawBlobFrames = 0
            shotMaxRawBlobs = 0
            shotSelectedFrames = 0
            statusMessage = String.format(
                Locale.US,
                "Apex #%d: Firing 1 ball @ %.0f ticks/s (Pipe %d)...",
                shotsFired + 1,
                candidateVelocityTicksPerSec,
                targetPipe
            )
            return buildLaunchTrackCommand(inPulseWindow = true)
        }

        if (!pipeConfirmed && elapsed >= MAX_SPINUP_WAIT_SEC) {
            return abort("Limelight did not switch to Color Pipeline $targetPipe")
        }

        return StepCommand(
            phase = Phase.SPINUP_AND_BASELINE,
            isActive = true,
            desiredPipelineIndex = targetPipe,
            flywheelTargetVelocity = candidateVelocityTicksPerSec,
            openLeftPollenServo = false,
            openRightNectarServo = false,
            intakePowerMagnitude = 0.0,
            requestAutoAimLock = false,
            statusMessage = statusMessage
        )
    }

    private fun updateLaunchAndTrack(
        nowSec: Double,
        measuredVel: Double,
        colorBlobs: List<ColorBlobSample>
    ): StepCommand {
        val elapsed = nowSec - phaseStartSec
        if (measuredVel.isFinite() && measuredVel < minVelocityDuringShotTicksPerSec) {
            minVelocityDuringShotTicksPerSec = measuredVel
        }

        // Detect the ball physically leaving the flywheel via the RPM dip
        if (ballExitSec.isNaN() && measuredVel.isFinite() &&
            preShotVelocityTicksPerSec - measuredVel >= BALL_EXIT_DIP_TICKS
        ) {
            ballExitSec = elapsed
        }

        lastFrameRawBlobs = colorBlobs
        if (colorBlobs.isNotEmpty() && (shotRawFrames.isEmpty() || shotRawFrames.last().second != colorBlobs)) {
            shotRawFrames.add(Pair(elapsed, colorBlobs))
        }
        if (colorBlobs.isNotEmpty()) {
            shotRawBlobFrames++
            if (colorBlobs.size > shotMaxRawBlobs) shotMaxRawBlobs = colorBlobs.size
        }

        val selected = selectMovingBallBlob(colorBlobs, staticBackgroundBlobs, previousTrackedBall)
        lastFrameSelected = selected
        // Skip exact duplicates (same Limelight frame re-read on consecutive control loops)
        val isDuplicateFrame = selected != null && previousTrackedBall != null &&
            selected.txDegrees == previousTrackedBall!!.txDegrees &&
            selected.tyDegrees == previousTrackedBall!!.tyDegrees &&
            selected.areaPercent == previousTrackedBall!!.areaPercent
        if (selected != null && !isDuplicateFrame) {
            previousTrackedBall = selected
            shotSelectedFrames++
            trajectoryFrames.add(
                TrajectoryFrame(
                    tSec = elapsed,
                    txDegrees = selected.txDegrees,
                    tyDegrees = selected.tyDegrees,
                    areaPercent = selected.areaPercent
                )
            )
        }

        // Feed until the ball exits (RPM dip) or the feed cap; then track for a fixed window after exit
        val exitSeen = !ballExitSec.isNaN()
        val feeding = elapsed < LAUNCH_PULSE_SEC ||
            (!exitSeen && elapsed < MAX_FEED_SEC) ||
            (exitSeen && elapsed < ballExitSec + 0.04 && elapsed < MAX_FEED_SEC)
        val captureEndSec = if (exitSeen) {
            ballExitSec + FLIGHT_CAPTURE_AFTER_EXIT_SEC
        } else {
            max(FLIGHT_CAPTURE_TOTAL_SEC, MAX_FEED_SEC + 0.15)
        }
        if (elapsed < captureEndSec) {
            return buildLaunchTrackCommand(inPulseWindow = feeding)
        }

        // Flight capture complete -> classify arc & immediately restore Pipeline 0
        val win = lockedWindow ?: return abort("Missing locked Hive entry window")
        val shotNum = shotsFired + 1
        val rpmDrop = (preShotVelocityTicksPerSec - minVelocityDuringShotTicksPerSec).coerceAtLeast(0.0)
        val eval = evaluateTrajectory(
            shotNumber = shotNum,
            testedVelocityTicksPerSec = candidateVelocityTicksPerSec,
            rawFrames = extractBallTrajectory(shotRawFrames, staticBackgroundBlobs),
            window = win,
            rpmDropTicksPerSec = rpmDrop
        )
        lastShotEvaluation = eval

        if (USE_HUMAN_LABELS) {
            // Vision result is only logged; Driver 2 decides what actually happened
            pendingWindow = win
            pendingShotNum = shotNum
            phase = Phase.AWAIT_LABEL
            statusMessage = String.format(
                Locale.US,
                "Shot #%d @ %.0f: LABEL IT -> GP2 D-Up=LONG | D-Down=SHORT | A=MADE | D-Left=no ball (retry)",
                shotNum,
                candidateVelocityTicksPerSec
            )
            return StepCommand(
                phase = Phase.AWAIT_LABEL,
                isActive = true,
                desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
                flywheelTargetVelocity = candidateVelocityTicksPerSec,
                openLeftPollenServo = false,
                openRightNectarServo = false,
                intakePowerMagnitude = 0.0,
                requestAutoAimLock = true,
                completedShotEvaluation = eval,
                statusMessage = statusMessage
            )
        }

        if (eval.outcome == ShotOutcome.NO_BALL) {
            phase = Phase.PAUSED_NO_BALL
            statusMessage = if (eval.rejectedAsStaticClutter) {
                String.format(
                    Locale.US,
                    "Apex #%d: Ignored static Hive blob (moved %.1f°, areaRatio=%.2f). Load ball & retry @ %.0f",
                    shotNum,
                    eval.trajectoryAngularSpanDeg,
                    eval.areaShrinkRatio,
                    candidateVelocityTicksPerSec
                )
            } else {
                String.format(
                    Locale.US,
                    "Apex #%d: No moving ball on Pipe %d (RPM dip=%.0f). Load ball & press GP2 Back+A/R3 to retry @ %.0f",
                    shotNum,
                    barrelChannel.pipelineIndex(),
                    rpmDrop,
                    candidateVelocityTicksPerSec
                )
            }
            return StepCommand(
                phase = Phase.PAUSED_NO_BALL,
                isActive = false,
                desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
                flywheelTargetVelocity = 0.0,
                openLeftPollenServo = false,
                openRightNectarServo = false,
                intakePowerMagnitude = 0.0,
                requestAutoAimLock = false,
                completedShotEvaluation = eval,
                statusMessage = statusMessage
            )
        }

        return finishShot(eval, win, shotNum, nowSec)
    }

    /**
     * Applies Driver 2's call for the last shot. Returns null if the tuner isn't waiting for a label.
     */
    fun applyHumanLabel(label: HumanLabel, nowSec: Double): StepCommand? {
        if (phase != Phase.AWAIT_LABEL) return null
        val win = pendingWindow ?: return abort("Missing locked Hive entry window")
        if (label == HumanLabel.NO_BALL) {
            enterLockAprilTag(nowSec, String.format(Locale.US, "No ball fired - retrying shot #%d @ %.0f", pendingShotNum, candidateVelocityTicksPerSec))
            return StepCommand(
                phase = Phase.LOCK_APRILTAG,
                isActive = true,
                desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
                flywheelTargetVelocity = candidateVelocityTicksPerSec,
                openLeftPollenServo = false,
                openRightNectarServo = false,
                intakePowerMagnitude = 0.0,
                requestAutoAimLock = true,
                statusMessage = statusMessage
            )
        }
        val sweet = win.sweetSpotHeightInches
        val dh = HUMAN_LABEL_STEP_TICKS / VELOCITY_GAIN_TICKS_PER_INCH.coerceAtLeast(1e-3)
        val (outcome, height) = when (label) {
            HumanLabel.SHORT -> Pair(ShotOutcome.SHORT, sweet - dh)
            HumanLabel.LONG -> Pair(ShotOutcome.LONG, sweet + dh)
            else -> Pair(ShotOutcome.IN_RIM, sweet)
        }
        if (label == HumanLabel.MADE) madeVelocities.add(candidateVelocityTicksPerSec)
        val vision = lastShotEvaluation
        val eval = ShotEvaluation(
            shotNumber = pendingShotNum,
            testedVelocityTicksPerSec = candidateVelocityTicksPerSec,
            outcome = outcome,
            isSweetSpot = label == HumanLabel.MADE,
            estimatedEntryHeightInches = height,
            tyAtHiveDeg = vision?.tyAtHiveDeg ?: Double.NaN,
            heightErrorFromSweetSpotInches = sweet - height,
            lateralErrorDeg = vision?.lateralErrorDeg ?: 0.0,
            bouncedOffFront = false,
            sailedPastHive = false,
            validFrameCount = vision?.validFrameCount ?: 0,
            rpmDropTicksPerSec = vision?.rpmDropTicksPerSec ?: 0.0
        )
        lastShotEvaluation = eval
        return finishShot(eval, win, pendingShotNum, nowSec)
    }

    private fun finishShot(eval: ShotEvaluation, win: HiveEntryWindow, shotNum: Int, nowSec: Double): StepCommand {
        shotsFired = shotNum
        updateVelocityBrackets(eval)

        if (eval.isSweetSpot) {
            consecutiveSweetSpotHits++
        } else {
            consecutiveSweetSpotHits = 0
        }

        if (consecutiveSweetSpotHits >= REQUIRED_CONSECUTIVE_SWEET_HITS) {
            phase = Phase.COMPLETED
            val baseVelAt56 = backSolveBaseVelocityAt56Inches(
                optimalShotVel = candidateVelocityTicksPerSec,
                horizDistInches = win.robotHorizDistInches,
                tagHeightInches = lockedTagHeightInches
            )
            statusMessage = String.format(
                Locale.US,
                "APEX CONVERGED in %d shots! Entry=%.1f\" (60\" sweet) -> Vel=%.0f (@%.1f\") | Base@56\"=%.0f",
                shotsFired,
                eval.estimatedEntryHeightInches,
                candidateVelocityTicksPerSec,
                win.robotHorizDistInches,
                baseVelAt56
            )
            return StepCommand(
                phase = Phase.COMPLETED,
                isActive = false,
                desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
                flywheelTargetVelocity = 0.0,
                openLeftPollenServo = false,
                openRightNectarServo = false,
                intakePowerMagnitude = 0.0,
                requestAutoAimLock = false,
                convergedBaseVelocityAt56In = baseVelAt56,
                convergedShotVelocity = candidateVelocityTicksPerSec,
                convergedHorizDistInches = win.robotHorizDistInches,
                completedShotEvaluation = eval,
                statusMessage = statusMessage
            )
        }

        val prevVel = candidateVelocityTicksPerSec
        candidateVelocityTicksPerSec = computeNextCandidateVelocity(eval)

        if (shotsFired >= (if (USE_HUMAN_LABELS) MAX_HUMAN_LABEL_SHOTS else MAX_AUTOTUNE_SHOTS)) {
            phase = Phase.COMPLETED
            val lo = lowBracket
            val hi = highBracket
            val bestShotVel = when {
                madeVelocities.isNotEmpty() -> madeVelocities.average()
                eval.outcome == ShotOutcome.IN_RIM -> prevVel
                // Bracketed between a SHORT and a LONG: sweet spot is between them
                lo != null && hi != null && hi.first >= lo.first -> 0.5 * (lo.first + hi.first)
                else -> prevVel
            }
            val baseVelAt56 = backSolveBaseVelocityAt56Inches(
                optimalShotVel = bestShotVel,
                horizDistInches = win.robotHorizDistInches,
                tagHeightInches = lockedTagHeightInches
            )
            statusMessage = String.format(
                Locale.US,
                "Apex Max %d shots (%s, %.1f\"): Best Vel=%.0f (@%.1f\") | Base@56\"=%.0f",
                shotsFired,
                eval.outcome.name,
                eval.estimatedEntryHeightInches,
                bestShotVel,
                win.robotHorizDistInches,
                baseVelAt56
            )
            return StepCommand(
                phase = Phase.COMPLETED,
                isActive = false,
                desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
                flywheelTargetVelocity = 0.0,
                openLeftPollenServo = false,
                openRightNectarServo = false,
                intakePowerMagnitude = 0.0,
                requestAutoAimLock = false,
                convergedBaseVelocityAt56In = baseVelAt56,
                convergedShotVelocity = bestShotVel,
                convergedHorizDistInches = win.robotHorizDistInches,
                completedShotEvaluation = eval,
                statusMessage = statusMessage
            )
        }

        val stepMsg = String.format(
            Locale.US,
            "Apex #%d %s (Est %.1f\" vs 60\" sweet%s): %.0f -> %.0f ticks/s",
            shotsFired,
            eval.outcome.name,
            eval.estimatedEntryHeightInches,
            if (eval.isSweetSpot) ", 1/${REQUIRED_CONSECUTIVE_SWEET_HITS}" else "",
            prevVel,
            candidateVelocityTicksPerSec
        )
        enterLockAprilTag(nowSec, stepMsg)
        return StepCommand(
            phase = Phase.LOCK_APRILTAG,
            isActive = true,
            desiredPipelineIndex = LimelightAimingSubsystem.PIPELINE_INDEX,
            flywheelTargetVelocity = candidateVelocityTicksPerSec,
            openLeftPollenServo = false,
            openRightNectarServo = false,
            intakePowerMagnitude = 0.0,
            requestAutoAimLock = true,
            completedShotEvaluation = eval,
            statusMessage = statusMessage
        )
    }

    private fun buildLaunchTrackCommand(inPulseWindow: Boolean): StepCommand {
        val openLeft = inPulseWindow && barrelChannel == BarrelChannel.POLLEN_LEFT
        val openRight = inPulseWindow && barrelChannel == BarrelChannel.NECTAR_RIGHT
        return StepCommand(
            phase = Phase.LAUNCH_AND_TRACK,
            isActive = true,
            desiredPipelineIndex = barrelChannel.pipelineIndex(),
            flywheelTargetVelocity = candidateVelocityTicksPerSec,
            openLeftPollenServo = openLeft,
            openRightNectarServo = openRight,
            intakePowerMagnitude = if (inPulseWindow) IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER else 0.0,
            requestAutoAimLock = false,
            statusMessage = statusMessage
        )
    }

    private fun updateVelocityBrackets(eval: ShotEvaluation) {
        val h = eval.estimatedEntryHeightInches
        if (!h.isFinite()) return
        val sweet = lockedWindow?.sweetSpotHeightInches
            ?: AprilTagAimOptimizer.HIVE_TIPPED_UP_ENTRY_SWEET_SPOT_HEIGHT_INCHES
        val v = eval.testedVelocityTicksPerSec
        if (h < sweet) {
            val curLow = lowBracket
            if (curLow == null || v >= curLow.first) {
                lowBracket = Pair(v, h)
            }
        } else if (h > sweet) {
            val curHigh = highBracket
            if (curHigh == null || v <= curHigh.first) {
                highBracket = Pair(v, h)
            }
        }
    }

    private fun computeNextCandidateVelocity(eval: ShotEvaluation): Double {
        if (eval.isSweetSpot) {
            // Confirm this exact sweet-spot velocity on the consecutive verification shot
            return candidateVelocityTicksPerSec
        }
        val sweet = lockedWindow?.sweetSpotHeightInches
            ?: AprilTagAimOptimizer.HIVE_TIPPED_UP_ENTRY_SWEET_SPOT_HEIGHT_INCHES

        val lo = lowBracket
        val hi = highBracket
        if (lo != null && hi != null && hi.first > lo.first + 8.0 && hi.second > lo.second + 0.5) {
            val frac = ((sweet - lo.second) / (hi.second - lo.second)).coerceIn(0.15, 0.85)
            val secantVel = lo.first + frac * (hi.first - lo.first)
            return secantVel.coerceIn(
                max(MIN_ALLOWED_VELOCITY_TICKS, lo.first + 4.0),
                min(MAX_ALLOWED_VELOCITY_TICKS, hi.first - 4.0)
            )
        }

        val errIn = eval.heightErrorFromSweetSpotInches
        val rawStep = (VELOCITY_GAIN_TICKS_PER_INCH * errIn)
            .coerceIn(-MAX_VELOCITY_STEP_TICKS, MAX_VELOCITY_STEP_TICKS)
        val step = when {
            errIn > 0.0 -> max(rawStep, MIN_VELOCITY_STEP_TICKS)
            errIn < 0.0 -> min(rawStep, -MIN_VELOCITY_STEP_TICKS)
            else -> 0.0
        }
        return (candidateVelocityTicksPerSec + step)
            .coerceIn(MIN_ALLOWED_VELOCITY_TICKS, MAX_ALLOWED_VELOCITY_TICKS)
    }

    private fun backSolveBaseVelocityAt56Inches(
        optimalShotVel: Double,
        horizDistInches: Double,
        tagHeightInches: Double?
    ): Double {
        val stateOffset = IntakeLauncherSubsystem.computeTipHeightVelocityBoost(tagHeightInches)
        if (horizDistInches <= 0.0) {
            return (optimalShotVel - stateOffset).coerceIn(MIN_ALLOWED_VELOCITY_TICKS, MAX_ALLOWED_VELOCITY_TICKS)
        }
        val slope = IntakeLauncherSubsystem.VELOCITY_STEP_TICKS / IntakeLauncherSubsystem.DISTANCE_SCALE_STEP_INCHES
        val distDeltaVel = (horizDistInches - IntakeLauncherSubsystem.BASE_DISTANCE_INCHES) * slope
        return (optimalShotVel - distDeltaVel - stateOffset)
            .coerceIn(MIN_ALLOWED_VELOCITY_TICKS, MAX_ALLOWED_VELOCITY_TICKS)
    }
}
