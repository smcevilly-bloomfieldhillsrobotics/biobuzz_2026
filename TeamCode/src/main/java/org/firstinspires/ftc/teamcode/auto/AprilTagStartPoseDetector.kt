package org.firstinspires.ftc.teamcode.auto

import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.opmodes.auto.AllianceColor
import org.firstinspires.ftc.teamcode.opmodes.auto.AutoConfig
import org.firstinspires.ftc.teamcode.opmodes.auto.ShootPos
import org.firstinspires.ftc.teamcode.opmodes.auto.StartSide
import org.firstinspires.ftc.teamcode.vision.AprilTagAimOptimizer
import org.firstinspires.ftc.teamcode.vision.HiveCellState
import java.util.Locale
import kotlin.math.abs
import kotlin.math.tan

/**
 * Pure-Kotlin Autonomous Starting Position (`R1`–`R4` and `B1`–`B4`) detector & obstruction-proof
 * latch powered by the Center Hive AprilTags (`30..45`).
 *
 * Key geometric properties across all 8 legal wall starts:
 * 1. Wall / [StartSide] is 100% deterministic from tag IDs alone:
 *    - South-facing tags `34..41` are only visible from the Audience Wall (`Y = 8.5"`, heading `90°`).
 *    - North-facing tags `30..33` & `42..45` are only visible from the Far Wall (`Y = 135.5"`, heading `270°`).
 * 2. Both `TIPPED_UP` (`R1, R2, B3, B4`) and `TIPPED_DOWN` (`R3, R4, B1, B2`) Hive faces are
 *    supported (`requireElevated = false`) with 3–4 alliance tags inside Limelight 3A's `±31.65°` FOV.
 * 3. Knowing the robot's rear bumper sits against the wall (`Y = 8.5"` or `135.5"`, square at `90°` or `270°`)
 *    locks longitudinal distance `knownRobotFwdIn = |cellY - wallY|` to sub-inch precision, solving
 *    `robotX` directly from smooth 2D `tx` cell-center projection across a `24.25"–30.50"` gap between
 *    `ANGLED` and `STRAIGHT` slots.
 */
object AprilTagStartPoseDetector {

    const val AUDIENCE_WALL_Y_IN = 8.50
    const val FAR_WALL_Y_IN = 135.50
    const val AUDIENCE_WALL_HEADING_DEG = 90.0
    const val FAR_WALL_HEADING_DEG = 270.0

    /** Valid horizontal distance window from wall start poses to the Center Hive cell (`~51"–61"` nominal). */
    const val MIN_WALL_START_DIST_IN = 40.0
    const val MAX_WALL_START_DIST_IN = 74.0

    /** Maximum lateral deviation from a canonical start slot before rejecting as non-slot placement. */
    const val MAX_SLOT_X_DEVIATION_IN = 11.0

    /** Maximum sub-inch/seam lateral trim applied around the canonical slot X when seeding Follower. */
    const val MAX_REFINED_X_TRIM_IN = 2.0

    data class StartSlotCandidate(
        val slotCode: String,
        val alliance: AllianceColor,
        val startSide: StartSide,
        val shootPos: ShootPos,
        val canonicalPose: Pose
    )

    data class StartSlotDetection(
        val slotCode: String,
        val alliance: AllianceColor,
        val startSide: StartSide,
        val shootPos: ShootPos,
        val measuredXInches: Double,
        val canonicalPose: Pose,
        val refinedPose: Pose,
        val tagCount: Int,
        val hiveState: HiveCellState,
        val wrongAllianceWarning: Boolean = false
    ) {
        /** Alliance-relative Driver Station label (strictly `GARDEN SIDE` / `PARK SIDE`, never `AUDIENCE`/`FAR_SIDE`). */
        fun toAllianceRelativeLabel(displayAlliance: AllianceColor = alliance): String {
            val sideName = startSide.toFieldSideName(displayAlliance)
            return String.format(
                Locale.US,
                "%s · %s (%s, X=%.1f\")",
                sideName,
                shootPos.name,
                slotCode,
                measuredXInches
            )
        }
    }

    private val ALL_SLOTS: List<StartSlotCandidate> by lazy {
        listOf(
            StartSlotCandidate("R1", AllianceColor.RED, StartSide.AUDIENCE, ShootPos.ANGLED, AutoRoutePlanner.getStartPose(AllianceColor.RED, StartSide.AUDIENCE, ShootPos.ANGLED)),
            StartSlotCandidate("R2", AllianceColor.RED, StartSide.AUDIENCE, ShootPos.STRAIGHT, AutoRoutePlanner.getStartPose(AllianceColor.RED, StartSide.AUDIENCE, ShootPos.STRAIGHT)),
            StartSlotCandidate("R3", AllianceColor.RED, StartSide.FAR_SIDE, ShootPos.ANGLED, AutoRoutePlanner.getStartPose(AllianceColor.RED, StartSide.FAR_SIDE, ShootPos.ANGLED)),
            StartSlotCandidate("R4", AllianceColor.RED, StartSide.FAR_SIDE, ShootPos.STRAIGHT, AutoRoutePlanner.getStartPose(AllianceColor.RED, StartSide.FAR_SIDE, ShootPos.STRAIGHT)),
            StartSlotCandidate("B1", AllianceColor.BLUE, StartSide.AUDIENCE, ShootPos.STRAIGHT, AutoRoutePlanner.getStartPose(AllianceColor.BLUE, StartSide.AUDIENCE, ShootPos.STRAIGHT)),
            StartSlotCandidate("B2", AllianceColor.BLUE, StartSide.AUDIENCE, ShootPos.ANGLED, AutoRoutePlanner.getStartPose(AllianceColor.BLUE, StartSide.AUDIENCE, ShootPos.ANGLED)),
            StartSlotCandidate("B3", AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.STRAIGHT, AutoRoutePlanner.getStartPose(AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.STRAIGHT)),
            StartSlotCandidate("B4", AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.ANGLED, AutoRoutePlanner.getStartPose(AllianceColor.BLUE, StartSide.FAR_SIDE, ShootPos.ANGLED))
        )
    }

    /**
     * Evaluates one camera frame's raw Hive fiducials (`30..45`) and classifies which of the 8
     * competition starting positions (`R1`–`R4`, `B1`–`B4`) the robot occupies on the perimeter wall.
     *
     * When [lockedAlliance] is non-null (`UniversalRedAutoOpMode` / `UniversalBlueAutoOpMode`),
     * classification stays locked to that alliance unless the robot is physically sitting on the
     * opposite alliance's half of the wall (`> 12"` across `X = 72"`), in which case
     * [StartSlotDetection.wrongAllianceWarning] is raised without corrupting the locked alliance.
     */
    @JvmStatic
    @JvmOverloads
    fun detectFromSamples(
        samples: List<AprilTagAimOptimizer.RawFiducialSample>,
        mount: AprilTagAimOptimizer.CameraMount = AprilTagAimOptimizer.CameraMount(),
        lockedAlliance: AllianceColor? = null,
        tippedUpHeightInches: Double = AprilTagAimOptimizer.DEFAULT_TIPPED_UP_HEIGHT_INCHES,
        tippedDownHeightInches: Double = AprilTagAimOptimizer.DEFAULT_TIPPED_DOWN_HEIGHT_INCHES,
        mt1HiveAngleDeg: Double? = null,
        useMeasuredXTrim: Boolean = true
    ): StartSlotDetection? {
        if (samples.isEmpty()) return null

        // Partition visible Hive fiducials into Audience-facing (34..41) vs Far-facing (30..33, 42..45)
        val audienceSamples = samples.filter { it.id in 34..41 }
        val farSamples = samples.filter { it.id in 30..33 || it.id in 42..45 }
        if (audienceSamples.isEmpty() && farSamples.isEmpty()) return null

        val isAudienceWall = if (audienceSamples.isNotEmpty() && farSamples.isNotEmpty()) {
            audienceSamples.sumOf { it.targetArea } >= farSamples.sumOf { it.targetArea }
        } else {
            audienceSamples.isNotEmpty()
        }

        val wallSide = if (isAudienceWall) StartSide.AUDIENCE else StartSide.FAR_SIDE
        val wallY = if (isAudienceWall) AUDIENCE_WALL_Y_IN else FAR_WALL_Y_IN
        val wallHeadingRad = Math.toRadians(if (isAudienceWall) AUDIENCE_WALL_HEADING_DEG else FAR_WALL_HEADING_DEG)
        val activeWallSamples = if (isAudienceWall) audienceSamples else farSamples

        // Evaluate each visible 4-tag face on this wall (e.g. Red face and/or Blue face) and combine weighted X
        val faceRanges = if (isAudienceWall) listOf(34..37, 38..41) else listOf(30..33, 42..45)
        var weightedXSum = 0.0
        var weightTotal = 0.0
        var totalTagsUsed = 0
        var dominantState = HiveCellState.TIPPED_UP
        var bestFaceWeight = -1.0

        for (range in faceRanges) {
            val fused = AprilTagAimOptimizer.fuseCluster(
                samples = activeWallSamples,
                filterRange = range,
                ignoreUpsideDown = true,
                mount = mount,
                useCellCenterProjection = true,
                use2dTxForLateral = true,
                usePitchInvariantDistance = true,
                tippedUpHeightInches = tippedUpHeightInches,
                tippedDownHeightInches = tippedDownHeightInches,
                mt1HiveAngleDeg = mt1HiveAngleDeg,
                requireElevated = false
            ) ?: continue

            // Sanity-check distance to verify robot is actually at the perimeter wall (~51"–61" nominal)
            if (fused.horizontalDistanceInches !in MIN_WALL_START_DIST_IN..MAX_WALL_START_DIST_IN) continue
            if (abs(fused.txDegrees) > 34.0) continue

            val faceGroup = AprilTagAimOptimizer.faceGroupFor(fused.primaryId)
            val tipMag = if (mt1HiveAngleDeg != null && mt1HiveAngleDeg.isFinite() && abs(mt1HiveAngleDeg) >= 8.0) {
                abs(mt1HiveAngleDeg).coerceIn(15.0, 35.0)
            } else {
                27.0
            }
            val (cellX, cellY) = AprilTagAimOptimizer.getHiveFaceCenterPedroXY(faceGroup, fused.hiveState, tipMag)
                ?: continue

            val knownRobotFwdIn = if (isAudienceWall) (cellY - wallY) else (wallY - cellY)
            if (knownRobotFwdIn <= 20.0) continue

            val robotRightIn = knownRobotFwdIn * tan(Math.toRadians(fused.txDegrees))
            val solvedX = if (isAudienceWall) {
                // Facing 90° North: +robotRight is +X (East)
                cellX - robotRightIn
            } else {
                // Facing 270° South: +robotRight is -X (West)
                cellX + robotRightIn
            }
            if (solvedX !in 8.0..136.0) continue

            // Weight faces with more visible tags and more centered viewing angles higher
            val faceWeight = fused.tagCount.toDouble() / (1.0 + abs(fused.txDegrees) * 0.03)
            weightedXSum += solvedX * faceWeight
            weightTotal += faceWeight
            totalTagsUsed += fused.tagCount
            if (faceWeight > bestFaceWeight) {
                bestFaceWeight = faceWeight
                dominantState = fused.hiveState
            }
        }

        if (weightTotal <= 0.0 || totalTagsUsed == 0) return null
        val measuredX = weightedXSum / weightTotal

        // Check if robot is physically on the wrong alliance half when running a locked-alliance OpMode
        val physicalAlliance = if (measuredX < 72.0) AllianceColor.RED else AllianceColor.BLUE
        val wrongAllianceHalf = lockedAlliance != null &&
            physicalAlliance != lockedAlliance &&
            abs(measuredX - 72.0) > 8.0

        val candidateAlliance = lockedAlliance ?: physicalAlliance
        val wallCandidates = ALL_SLOTS.filter { it.startSide == wallSide && it.alliance == candidateAlliance }
        val nearest = wallCandidates.minByOrNull { abs(it.canonicalPose.x() - measuredX) } ?: return null

        if (!wrongAllianceHalf && abs(nearest.canonicalPose.x() - measuredX) > MAX_SLOT_X_DEVIATION_IN) {
            return null
        }

        val canonicalX = nearest.canonicalPose.x()
        val refinedX = if (useMeasuredXTrim && !wrongAllianceHalf) {
            measuredX.coerceIn(canonicalX - MAX_REFINED_X_TRIM_IN, canonicalX + MAX_REFINED_X_TRIM_IN)
        } else {
            canonicalX
        }
        val refinedPose = Pose(refinedX, wallY, wallHeadingRad)

        return StartSlotDetection(
            slotCode = nearest.slotCode,
            alliance = nearest.alliance,
            startSide = nearest.startSide,
            shootPos = nearest.shootPos,
            measuredXInches = measuredX,
            canonicalPose = nearest.canonicalPose,
            refinedPose = refinedPose,
            tagCount = totalTagsUsed,
            hiveState = dominantState,
            wrongAllianceWarning = wrongAllianceHalf
        )
    }

    /**
     * Multi-frame voting & obstruction-proof latch for `UniversalAutoOpMode.onInitLoop()`:
     * - Requires [confirmFrames] distinct camera frames agreeing on the same slot within
     *   [maxSpreadInches] before latching/switching.
     * - Holds the latched slot through referee / partner / hand obstructions right up to `PLAY`.
     */
    class StartPoseAutoLatch(
        private val confirmFrames: Int = 3,
        private val maxSpreadInches: Double = 3.0
    ) {
        var latchedDetection: StartSlotDetection? = null
            private set

        var isLiveVisible: Boolean = false
            private set

        private var lastFrameTimestampMs: Double = Double.NaN
        private var candidateSlotCode: String? = null
        private var candidateXs = ArrayList<Double>(4)

        fun reset() {
            latchedDetection = null
            isLiveVisible = false
            lastFrameTimestampMs = Double.NaN
            candidateSlotCode = null
            candidateXs.clear()
        }

        /**
         * Updates the latch with the latest frame's [detection] (or `null` if occluded).
         * Returns `true` when [latchedDetection]'s discrete slot (`alliance`, `startSide`, `shootPos`)
         * changed on this frame so the caller can re-sync `AutoConfig` presets cleanly.
         */
        fun update(
            detection: StartSlotDetection?,
            frameTimestampMs: Double = Double.NaN
        ): Boolean {
            if (detection == null) {
                isLiveVisible = false
                return false
            }

            if (!frameTimestampMs.isNaN() && !lastFrameTimestampMs.isNaN() && frameTimestampMs == lastFrameTimestampMs) {
                isLiveVisible = true
                return false
            }
            if (!frameTimestampMs.isNaN()) {
                lastFrameTimestampMs = frameTimestampMs
            }

            isLiveVisible = true

            // If already latched on this exact slot and not a wrong-alliance warning, gently refine X
            val currentLatch = latchedDetection
            if (currentLatch != null &&
                currentLatch.slotCode == detection.slotCode &&
                currentLatch.wrongAllianceWarning == detection.wrongAllianceWarning
            ) {
                val blendedX = 0.70 * currentLatch.measuredXInches + 0.30 * detection.measuredXInches
                val canonicalX = detection.canonicalPose.x()
                val refinedX = if (!detection.wrongAllianceWarning) {
                    blendedX.coerceIn(canonicalX - MAX_REFINED_X_TRIM_IN, canonicalX + MAX_REFINED_X_TRIM_IN)
                } else {
                    canonicalX
                }
                latchedDetection = detection.copy(
                    measuredXInches = blendedX,
                    refinedPose = Pose(refinedX, detection.canonicalPose.y(), detection.canonicalPose.heading())
                )
                candidateSlotCode = detection.slotCode
                candidateXs.clear()
                return false
            }

            // New or changed slot candidate: require confirmFrames consistent frames within maxSpreadInches
            if (candidateSlotCode != detection.slotCode) {
                candidateSlotCode = detection.slotCode
                candidateXs.clear()
            }
            candidateXs.add(detection.measuredXInches)
            if (candidateXs.size > confirmFrames) {
                candidateXs.removeAt(0)
            }

            if (candidateXs.size >= confirmFrames) {
                val minX = candidateXs.minOrNull() ?: detection.measuredXInches
                val maxX = candidateXs.maxOrNull() ?: detection.measuredXInches
                if (maxX - minX <= maxSpreadInches) {
                    val avgX = candidateXs.average()
                    val canonicalX = detection.canonicalPose.x()
                    val refinedX = if (!detection.wrongAllianceWarning) {
                        avgX.coerceIn(canonicalX - MAX_REFINED_X_TRIM_IN, canonicalX + MAX_REFINED_X_TRIM_IN)
                    } else {
                        canonicalX
                    }
                    val prevSlot = latchedDetection?.slotCode
                    latchedDetection = detection.copy(
                        measuredXInches = avgX,
                        refinedPose = Pose(refinedX, detection.canonicalPose.y(), detection.canonicalPose.heading())
                    )
                    candidateXs.clear()
                    return prevSlot != detection.slotCode
                }
            }

            return false
        }
    }

    /**
     * Applies a confirmed [StartSlotDetection] to [config], preserving the operator's chosen
     * Quick [QuickStrategy], [QuickPriority], `startDelay`, `parkTarget` (alliance-mirrored),
     * and `aprilTagMode`, or updating `startSide` and `c1Shoot` directly in `CUSTOM` mode.
     * Returns `true` if any field of [config] changed.
     */
    @JvmStatic
    fun applyDetectionToConfig(
        config: AutoConfig,
        detection: StartSlotDetection,
        lockedAlliance: AllianceColor? = null
    ): Boolean {
        if (detection.wrongAllianceWarning) return false

        val beforePreset = AutoQuickMenu.detectPreset(config, config.quickPriority)
        val targetAlliance = lockedAlliance ?: detection.alliance
        var changed = false

        if (config.alliance != targetAlliance) {
            config.switchAlliance(targetAlliance)
            changed = true
        }
        if (config.startSide != detection.startSide) {
            config.startSide = detection.startSide
            changed = true
        }
        if (config.c1Shoot != detection.shootPos) {
            config.c1Shoot = detection.shootPos
            changed = true
        }

        if (beforePreset.strategy != QuickStrategy.CUSTOM) {
            val probe = AutoQuickMenu.deepCopy(config)
            AutoQuickMenu.applyPreset(probe, beforePreset.strategy, beforePreset.priority, detection.shootPos)
            if (probe != config) {
                AutoQuickMenu.applyPreset(config, beforePreset.strategy, beforePreset.priority, detection.shootPos)
                changed = true
            }
        } else {
            config.sanitizeForAlliance()
        }
        return changed
    }
}
