package org.firstinspires.ftc.teamcode

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.pedropathing.api.PoseFactory
import com.pedropathing.drivetrain.DrivePowers
import com.pedropathing.drivetrain.Drivetrain
import com.pedropathing.follower.Follower
import com.pedropathing.localization.Localizer
import com.pedropathing.localization.MotionState
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import java.util.Locale
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.hypot
import kotlin.math.min
import kotlin.math.sin

/**
 * Physics-faithful closed-loop autonomous simulator for the 144" x 144" BIOBUZZ field.
 *
 * Runs the EXACT production [UniversalAutoProgram], [AutoRoutePlanner], [PedroAlgorithm],
 * [Follower], and [LaunchRoutineCommand] against a 50Hz/100Hz Mecanum + Flywheel + AprilTag plant,
 * producing complete pose-over-time trajectories, activity timelines, ball collection/scoring logs,
 * and exact polygon clearance/collision diagnostics.
 */
object AutoSimulationEngine {

    enum class TagScenario {
        /** Upright AprilTag always visible from valid shoot poses (nominal timing & path check). */
        ALWAYS_VISIBLE,
        /** Competition Manual match reset: Red Audience UP / Blue Far UP initially, swapping on each Hive tip! */
        MATCH_RESET_TIP_SWAP,
        /** Forces Cycle 2's primary side tag to be missing so opposite-side recovery is exercised. */
        FORCE_C2_TAG_MISSING
    }

    data class PoseFrame(
        val timeSec: Double,
        val x: Double,
        val y: Double,
        val headingDeg: Double,
        val speedInPerSec: Double,
        val omegaDegPerSec: Double,
        val activity: AutoActivityKind,
        val stepText: String,
        val intakeActive: Boolean,
        val scooperDown: Boolean,
        val flywheelVel: Double,
        val targetFlywheelVel: Double,
        val feederServosOpen: Boolean,
        val ballsDescription: String,
        val wallClearanceIn: Double,
        val hiveClearanceIn: Double,
        val flowerClearanceIn: Double
    )

    data class ActivitySpan(
        val startSec: Double,
        val endSec: Double,
        val activity: AutoActivityKind,
        val stepText: String,
        val startX: Double,
        val startY: Double,
        val startHeadingDeg: Double,
        val endX: Double,
        val endY: Double,
        val endHeadingDeg: Double,
        val distanceTraveledIn: Double,
        val minClearanceIn: Double
    )

    data class SimulationResult(
        val configId: String,
        val config: AutoConfig,
        val tagScenario: TagScenario,
        val completionTimeSec: Double,
        val totalDistanceIn: Double,
        val minWallClearanceIn: Double,
        val minHiveLegClearanceIn: Double,
        val minFlowerClearanceIn: Double,
        val collisions: List<String>,
        val pathTimeouts: List<String>,
        val preemptedBy265Cutoff: Boolean,
        val finishedBefore30Sec: Boolean,
        val parkedCleanly: Boolean,
        val parkPlacement: BioBuzzFieldGeometry.ParkPlacementReport?,
        val maxOppositeParkHalfOverlapIn: Double,
        val minOppositePartnerClearanceDuringParkIn: Double,
        val shotsCompleted: Int,
        val ballsScoredSummary: List<String>,
        val activityTimeline: List<ActivitySpan>,
        val frames: List<PoseFrame>
    ) {
        val minOverallClearanceIn: Double
            get() = minOf(minWallClearanceIn, minHiveLegClearanceIn, minFlowerClearanceIn)

        val isHealthy: Boolean
            get() = collisions.isEmpty() && pathTimeouts.isEmpty() && finishedBefore30Sec &&
                (config.parkTarget == ParkTarget.NONE || parkedCleanly)
    }

    private class SimMecanumPlant(initialPose: Pose) : Localizer, Drivetrain {
        private val poseFactory = PoseFactory.degrees()
        var currentPose: Pose = initialPose
            private set

        var cmdPowers: DrivePowers = DrivePowers.zero()
            private set

        // Realistic chassis velocities in robot frame (in/s and rad/s)
        var robotFwdVel = 0.0
            private set
        var robotStrVel = 0.0
            private set
        var omegaRadPerSec = 0.0
            private set

        override fun setPose(pose: Pose) {
            currentPose = pose
        }

        override fun state(): MotionState = MotionState.zero().withPose(currentPose)

        override fun update() {
            // Pose integration happens deterministically in stepPhysics(dtSec)
        }

        override fun reset() {
            robotFwdVel = 0.0
            robotStrVel = 0.0
            omegaRadPerSec = 0.0
            cmdPowers = DrivePowers.zero()
        }

        override fun drive(powers: DrivePowers, useHoldScaling: Boolean) {
            cmdPowers = powers
        }

        override fun maxScaling(p0: DrivePowers, p1: DrivePowers): Double = 1.0

        override fun stop() {
            cmdPowers = DrivePowers.zero()
        }

        override fun stop(hold: Boolean) {
            cmdPowers = DrivePowers.zero()
        }

        override fun debug(): MutableMap<String, Any> = mutableMapOf()

        override fun interpolateVelocity(v0: Double, v1: Double, t: Double): Double =
            v0 + (v1 - v0) * t

        fun stepPhysics(
            dtSec: Double,
            scooperDown: Boolean,
            extraFlowerStopOffsetIn: Double = 0.0,
            onWallContact: (wallName: String, impactSpeedInPerSec: Double, pose: Pose) -> Unit
        ) {
            val targetFwd = cmdPowers.forward().coerceIn(-1.0, 1.0) * PedroConstants.MAX_FORWARD_VELOCITY
            val targetStr = cmdPowers.strafe().coerceIn(-1.0, 1.0) * PedroConstants.MAX_STRAFE_VELOCITY
            val targetOmega = cmdPowers.turn().coerceIn(-1.0, 1.0) * PedroConstants.MAX_ANGULAR_VELOCITY

            // First-order drivetrain inertia (tau = 0.065s -> realistic Mecanum accel/decel on foam tiles)
            val alpha = 1.0 - exp(-dtSec / 0.065)
            robotFwdVel += (targetFwd - robotFwdVel) * alpha
            robotStrVel += (targetStr - robotStrVel) * alpha
            omegaRadPerSec += (targetOmega - omegaRadPerSec) * alpha

            val h = currentPose.heading()
            val midH = h + 0.5 * omegaRadPerSec * dtSec
            val cosH = cos(midH)
            val sinH = sin(midH)

            var worldVx = robotFwdVel * cosH - robotStrVel * sinH
            var worldVy = robotFwdVel * sinH + robotStrVel * cosH

            var nextX = currentPose.x() + worldVx * dtSec
            var nextY = currentPose.y() + worldVy * dtSec
            val nextHeadingRad = h + omegaRadPerSec * dtSec
            val nextHeadingDeg = Math.toDegrees(nextHeadingRad)

            // Rigid polycarbonate perimeter wall contact reaction [0, 144] x [0, 144]
            val corners = BioBuzzFieldGeometry.getChassisCorners(nextX, nextY, nextHeadingRad) +
                (if (scooperDown) BioBuzzFieldGeometry.getScooperCorners(nextX, nextY, nextHeadingRad) else emptyList())
            val minX = corners.minOf { it.x }
            val maxX = corners.maxOf { it.x }
            val minY = corners.minOf { it.y }
            val maxY = corners.maxOf { it.y }
            val wallInset = if (scooperDown && extraFlowerStopOffsetIn > 0.0) extraFlowerStopOffsetIn else 0.0

            var clampedVel = false
            if (minX < wallInset) {
                val raw = poseFactory.of(nextX, nextY, nextHeadingDeg)
                onWallContact("X=0", (-worldVx).coerceAtLeast(0.0), raw)
                nextX += (wallInset - minX)
                if (worldVx < 0.0) {
                    worldVx = 0.0
                    clampedVel = true
                }
            } else if (maxX > 144.0 - wallInset) {
                val raw = poseFactory.of(nextX, nextY, nextHeadingDeg)
                onWallContact("X=144", worldVx.coerceAtLeast(0.0), raw)
                nextX -= (maxX - (144.0 - wallInset))
                if (worldVx > 0.0) {
                    worldVx = 0.0
                    clampedVel = true
                }
            }
            if (minY < wallInset) {
                val raw = poseFactory.of(nextX, nextY, nextHeadingDeg)
                onWallContact("Y=0", (-worldVy).coerceAtLeast(0.0), raw)
                nextY += (wallInset - minY)
                if (worldVx != 0.0 || worldVy < 0.0) {
                    if (worldVy < 0.0) {
                        worldVy = 0.0
                        clampedVel = true
                    }
                }
            } else if (maxY > 144.0 - wallInset) {
                val raw = poseFactory.of(nextX, nextY, nextHeadingDeg)
                onWallContact("Y=144", worldVy.coerceAtLeast(0.0), raw)
                nextY -= (maxY - (144.0 - wallInset))
                if (worldVy > 0.0) {
                    worldVy = 0.0
                    clampedVel = true
                }
            }

            if (clampedVel) {
                val cn = cos(nextHeadingRad)
                val sn = sin(nextHeadingRad)
                robotFwdVel = worldVx * cn + worldVy * sn
                robotStrVel = -worldVx * sn + worldVy * cn
            }

            currentPose = poseFactory.of(nextX, nextY, nextHeadingDeg)
        }
    }

    fun simulate(
        config: AutoConfig,
        tagScenario: TagScenario = TagScenario.ALWAYS_VISIBLE,
        dtMs: Long = 20L,
        frameSampleEveryMs: Long = 100L,
        flowerStopWallOffsetIn: Double = 0.0,
        customTagVisibility: ((timeSec: Double, shotAttempt: Int, side: StartSide) -> Boolean)? = null,
        customTagSnapshot: ((timeSec: Double, shotAttempt: Int, side: StartSide) -> LimelightAimingSubsystem.AllianceTagSnapshot)? = null,
        customAimErrorDeg: ((timeSec: Double, shotAttempt: Int, pose: Pose) -> Double?)? = null
    ): SimulationResult {
        var nowMs = 1_000L
        val clock = { nowMs }
        val dtSec = dtMs / 1000.0

        val startPose = AutoRoutePlanner.getStartPose(config.alliance, config.startSide, config.c1Shoot)
        val plant = SimMecanumPlant(startPose)

        var scooperDown = false
        var intakeActive = false
        var servosOpen = false
        var targetFlywheelVel = 0.0
        var measuredFlywheelVel = 0.0
        var currentStep = "Initializing"
        var currentActivity = AutoActivityKind.IDLE
        var activeFlower: PickupTarget? = null
        var gardenSeatPowers: DrivePowers? = null

        // Track ball inventory & scoring events for clear life-performance understanding
        var currentBallsHeld = "Preload (4x Yellow Pollen)"
        var shotAttemptCount = 0
        var shotsCompleted = 0
        var launchScoredLatch = false
        val ballsScoredLog = mutableListOf<String>()

        // Match-reset cell state: Red starts Audience UP; Blue starts Far Side UP
        var uprightCellSide: StartSide = if (config.alliance == AllianceColor.RED) {
            StartSide.AUDIENCE
        } else {
            StartSide.FAR_SIDE
        }

        val pedroAlgorithm = PedroAlgorithm().apply {
            speedScaleSupplier = {
                when {
                    !scooperDown -> 1.0
                    currentActivity == AutoActivityKind.TRAVERSE -> 0.90
                    currentActivity == AutoActivityKind.SCOOP_RETRACT -> 0.85
                    else -> 0.72
                }
            }
        }
        val follower = Follower(plant, plant, pedroAlgorithm)
        follower.setPose(startPose)

        val collisions = mutableListOf<String>()
        val pathTimeouts = mutableListOf<String>()

        val hooks = object : AutoExecutionHooks {
            override val follower: Follower = follower
            override val clockMs: () -> Long = clock

            override fun setStep(stepText: String, activity: AutoActivityKind, activeFlowerTarget: PickupTarget?) {
                currentStep = stepText
                currentActivity = activity
                activeFlower = activeFlowerTarget

                when (activity) {
                    AutoActivityKind.INTAKE_GARDEN_POLLEN -> {
                        currentBallsHeld = "Collecting 4x Yellow Pollen (${config.alliance.name} Garden)"
                    }
                    AutoActivityKind.SCOOP_FLOWER_POLLEN -> {
                        currentBallsHeld = "Collecting 4x Yellow Pollen (${activeFlowerTarget?.name ?: "Flower"})"
                    }
                    AutoActivityKind.AIM_AND_SHOOT -> {
                        if (stepText.contains("Spinning up")) {
                            shotAttemptCount++
                        }
                    }
                    else -> {}
                }
            }

            override fun isAllianceTagVisible(sideHint: StartSide?): Boolean {
                val p = follower.pose()
                // Robot must roughly face the center Hive (72, 72) within +/- 40 deg camera FOV
                val angleToHive = atan2(72.0 - p.y(), 72.0 - p.x())
                var diff = angleToHive - p.heading()
                while (diff > Math.PI) diff -= 2.0 * Math.PI
                while (diff < -Math.PI) diff += 2.0 * Math.PI
                val facingHive = abs(Math.toDegrees(diff)) <= 42.0
                if (!facingHive) return false

                val robotSide = if (p.y() < 72.0) StartSide.AUDIENCE else StartSide.FAR_SIDE
                if (customTagVisibility != null) {
                    val elapsedSec = (nowMs - 1_000L) / 1000.0
                    return customTagVisibility.invoke(elapsedSec, shotAttemptCount, robotSide)
                }
                return when (tagScenario) {
                    TagScenario.ALWAYS_VISIBLE -> true
                    TagScenario.MATCH_RESET_TIP_SWAP -> (robotSide == uprightCellSide)
                    TagScenario.FORCE_C2_TAG_MISSING -> {
                        // Fail primary tag check on shot attempt #2 (C2 primary), succeed on opposite side!
                        if (shotAttemptCount == 2 && robotSide == config.cycle2.side) false else true
                    }
                }
            }

            override fun getAllianceTagSnapshot(): LimelightAimingSubsystem.AllianceTagSnapshot {
                val p = follower.pose()
                val angleToHive = atan2(72.0 - p.y(), 72.0 - p.x())
                var diff = angleToHive - p.heading()
                while (diff > Math.PI) diff -= 2.0 * Math.PI
                while (diff < -Math.PI) diff += 2.0 * Math.PI
                val facingHive = abs(Math.toDegrees(diff)) <= 42.0
                if (!facingHive) {
                    return LimelightAimingSubsystem.AllianceTagSnapshot(
                        hasUprightElevatedTag = false,
                        hasAnyRawAllianceTag = false
                    )
                }
                val robotSide = if (p.y() < 72.0) StartSide.AUDIENCE else StartSide.FAR_SIDE
                if (customTagSnapshot != null) {
                    val elapsedSec = (nowMs - 1_000L) / 1000.0
                    return customTagSnapshot.invoke(elapsedSec, shotAttemptCount, robotSide)
                }
                val vis = isAllianceTagVisible(robotSide)
                return LimelightAimingSubsystem.AllianceTagSnapshot(
                    hasUprightElevatedTag = vis,
                    hasAnyRawAllianceTag = vis
                )
            }

            override fun getAllianceTagDistanceInches(): Double? {
                if (!isAllianceTagVisible()) return null
                val p = follower.pose()
                val robotSide = if (p.y() < 72.0) StartSide.AUDIENCE else StartSide.FAR_SIDE
                return AutoRoutePlanner.estimateShootHorizontalDistanceInches(p, config.alliance, robotSide)
            }

            override fun getAllianceAimErrorDegrees(): Double? {
                if (customAimErrorDeg == null || !isAllianceTagVisible()) return null
                val elapsedSec = (nowMs - 1_000L) / 1000.0
                return customAimErrorDeg.invoke(elapsedSec, shotAttemptCount, follower.pose())
            }

            override fun getMeasuredFlywheelVelocity(): Double = measuredFlywheelVel

            override fun setIntakeForward() {
                intakeActive = true
            }

            override fun setIntakeStopped() {
                intakeActive = false
            }

            override fun setScooperDown() {
                scooperDown = true
            }

            override fun setScooperUp() {
                scooperDown = false
            }

            override fun preSpinFlywheels(targetVel: Double) {
                targetFlywheelVel = targetVel
                servosOpen = false
            }

            override fun stopFlywheelsAndServos() {
                targetFlywheelVel = 0.0
                servosOpen = false
            }

            override fun applyWallSeatDrive(fwd: Double, str: Double, turn: Double) {
                gardenSeatPowers = DrivePowers(fwd, str, turn)
            }

            override fun clearWallSeatDrive() {
                gardenSeatPowers = null
                plant.stop()
            }

            override fun setPathPassThrough(enabled: Boolean) {
                pedroAlgorithm.passThrough = enabled
            }

            override fun setPathPassThroughMode(mode: PassThroughMode) {
                pedroAlgorithm.passThroughMode = mode
            }

            override fun onLaunchActuatorState(targetVel: Double, intakeOn: Boolean, open: Boolean) {
                targetFlywheelVel = targetVel
                intakeActive = intakeOn
                if (open && !launchScoredLatch) {
                    launchScoredLatch = true
                    shotsCompleted++
                    val sideStr = if (follower.pose().y() < 72.0) "AUDIENCE" else "FAR_SIDE"
                    val tNow = (nowMs - 1000L) / 1000.0
                    ballsScoredLog.add(
                        String.format(
                            Locale.US,
                            "Shot #%d @ %.2fs (%s, %.0f RPM): %s",
                            shotsCompleted, tNow, sideStr, measuredFlywheelVel, currentBallsHeld
                        )
                    )
                    currentBallsHeld = "Empty Hopper"
                    if (tagScenario == TagScenario.MATCH_RESET_TIP_SWAP) {
                        // Tipping the Hive swaps upright/down cells!
                        uprightCellSide = if (uprightCellSide == StartSide.AUDIENCE) StartSide.FAR_SIDE else StartSide.AUDIENCE
                    }
                } else if (!open) {
                    launchScoredLatch = false
                }
                servosOpen = open
            }

            override fun onPathTimeout(stepDescription: String, path: Path) {
                val p = follower.pose()
                val end = path.endPose()
                pathTimeouts.add(
                    String.format(
                        Locale.US,
                        "Timeout @ %.2fs during '%s': pose=(%.1f, %.1f, %.1f°) target=(%.1f, %.1f, %.1f°)",
                        (nowMs - 1000L) / 1000.0,
                        stepDescription,
                        p.x(), p.y(), Math.toDegrees(p.heading()),
                        end.x(), end.y(), Math.toDegrees(end.heading())
                    )
                )
            }
        }

        val rootCmd = UniversalAutoProgram.buildCommand(
            config = config,
            hooks = hooks,
            updateFollowerInline = false
        )
        rootCmd.start()

        val frames = mutableListOf<PoseFrame>()
        val spans = mutableListOf<ActivitySpan>()

        var minWall = Double.POSITIVE_INFINITY
        var minHive = Double.POSITIVE_INFINITY
        var minFlower = Double.POSITIVE_INFINITY
        var totalDistance = 0.0
        var preempted265 = false

        var prevX = startPose.x()
        var prevY = startPose.y()

        // Span accumulator
        var spanStartSec = 0.0
        var spanActivity = currentActivity
        var spanStep = currentStep
        var spanStartX = prevX
        var spanStartY = prevY
        var spanStartH = Math.toDegrees(startPose.heading())
        var spanDist = 0.0
        var spanMinClear = Double.POSITIVE_INFINITY

        val maxSimMs = 30_000L
        var elapsedMs = 0L
        var completionMs: Long? = null
        var maxOppositeParkHalfOverlap = 0.0
        var minOppositePartnerClearanceDuringPark = Double.POSITIVE_INFINITY

        val oppositePartnerPolygon: List<BioBuzzFieldGeometry.Point>? = when (config.parkTarget) {
            ParkTarget.NONE -> null
            ParkTarget.BOTTOM_HALF -> {
                if (config.alliance == AllianceColor.RED) {
                    // Partner parked in Red TOP_HALF (up to 18"x18" inside [0..18, 102..120])
                    BioBuzzFieldGeometry.RectObstacle("PartnerRedTop", 0.0, 102.0, 18.0, 120.0, BioBuzzFieldGeometry.ObstacleKind.FLOWER).toPolygon()
                } else {
                    // Partner parked in Blue TOP_HALF (up to 18"x18" inside [126..144, 30..48])
                    BioBuzzFieldGeometry.RectObstacle("PartnerBlueTop", 126.0, 30.0, 144.0, 48.0, BioBuzzFieldGeometry.ObstacleKind.FLOWER).toPolygon()
                }
            }
            ParkTarget.TOP_HALF -> {
                if (config.alliance == AllianceColor.RED) {
                    // Partner parked in Red BOTTOM_HALF (up to 18"x18" inside [0..18, 96..114])
                    BioBuzzFieldGeometry.RectObstacle("PartnerRedBottom", 0.0, 96.0, 18.0, 114.0, BioBuzzFieldGeometry.ObstacleKind.FLOWER).toPolygon()
                } else {
                    // Partner parked in Blue BOTTOM_HALF (up to 18"x18" inside [126..144, 24..42])
                    BioBuzzFieldGeometry.RectObstacle("PartnerBlueBottom", 126.0, 24.0, 144.0, 42.0, BioBuzzFieldGeometry.ObstacleKind.FLOWER).toPolygon()
                }
            }
        }

        while (elapsedMs <= maxSimMs) {
            val tSec = elapsedMs / 1000.0
            val poseBeforeTick = follower.pose()
            val hDegBeforeTick = ((Math.toDegrees(poseBeforeTick.heading()) % 360.0) + 360.0) % 360.0

            // 1. Tick command tree & follower
            if (completionMs == null) {
                rootCmd.execute()
                if (currentActivity == AutoActivityKind.EMERGENCY_PARK_TRAVERSE) {
                    preempted265 = true
                }
                if (rootCmd.isFinished()) {
                    rootCmd.end(false)
                    plant.stop()
                    completionMs = elapsedMs
                }
            }

            // Close previous activity span at exact transition instant (before new command moves chassis)
            if (currentActivity != spanActivity || (currentActivity == AutoActivityKind.TRAVERSE && currentStep != spanStep)) {
                if (tSec > spanStartSec) {
                    spans.add(
                        ActivitySpan(
                            startSec = spanStartSec,
                            endSec = tSec,
                            activity = spanActivity,
                            stepText = spanStep,
                            startX = spanStartX,
                            startY = spanStartY,
                            startHeadingDeg = spanStartH,
                            endX = poseBeforeTick.x(),
                            endY = poseBeforeTick.y(),
                            endHeadingDeg = hDegBeforeTick,
                            distanceTraveledIn = spanDist,
                            minClearanceIn = if (spanMinClear.isInfinite()) 0.0 else spanMinClear
                        )
                    )
                }
                spanStartSec = tSec
                spanActivity = currentActivity
                spanStep = currentStep
                spanStartX = poseBeforeTick.x()
                spanStartY = poseBeforeTick.y()
                spanStartH = hDegBeforeTick
                spanDist = 0.0
                spanMinClear = Double.POSITIVE_INFINITY
            }

            follower.update()
            gardenSeatPowers?.let { seat ->
                if (!follower.isBusy()) {
                    plant.drive(seat, false)
                }
            }

            // 2. Step flywheel & Mecanum physics (including rigid perimeter wall reaction)
            val fwAlpha = 1.0 - exp(-dtSec / 0.22)
            measuredFlywheelVel += (targetFlywheelVel - measuredFlywheelVel) * fwAlpha
            plant.stepPhysics(dtSec, scooperDown, flowerStopWallOffsetIn) { wallName, impactSpeed, rawPose ->
                val isStartTouch = elapsedMs <= 250L || currentActivity == AutoActivityKind.START_DELAY
                val isRedGardenSeat = config.alliance == AllianceColor.RED &&
                    rawPose.x() < 14.0 && rawPose.y() < 36.0 &&
                    (wallName == "X=0" || (wallName == "Y=0" && rawPose.y() < 14.0)) &&
                    (currentActivity == AutoActivityKind.INTAKE_GARDEN_POLLEN || currentStep.contains("GARDEN"))
                val isBlueGardenSeat = config.alliance == AllianceColor.BLUE &&
                    rawPose.x() > 130.0 && rawPose.y() > 108.0 &&
                    (wallName == "X=144" || (wallName == "Y=144" && rawPose.y() > 130.0)) &&
                    (currentActivity == AutoActivityKind.INTAKE_GARDEN_POLLEN || currentStep.contains("GARDEN"))
                val isFlowerScoopSeat = scooperDown &&
                    (currentActivity == AutoActivityKind.SCOOP_FLOWER_POLLEN || currentActivity == AutoActivityKind.SCOOP_RETRACT) &&
                    when (activeFlower) {
                        PickupTarget.RED_PARK_SIDE -> wallName == "Y=144" && abs(rawPose.x() - 48.0) < 3.0
                        PickupTarget.BLUE_GARDEN_SIDE -> wallName == "X=144" && abs(rawPose.y() - 96.0) < 3.0
                        PickupTarget.BLUE_PARK_SIDE -> wallName == "Y=0" && abs(rawPose.x() - 96.0) < 3.0
                        PickupTarget.RED_GARDEN_SIDE -> wallName == "X=0" && abs(rawPose.y() - 48.0) < 3.0
                        else -> false
                    }

                val isIntentionalGentleContact = isStartTouch ||
                    ((isRedGardenSeat || isBlueGardenSeat || isFlowerScoopSeat) && impactSpeed <= 28.0)
                if (!isIntentionalGentleContact) {
                    val desc = String.format(Locale.US, "Unintended %s wall impact (%.1f in/s)", wallName, impactSpeed)
                    val msg = String.format(
                        Locale.US,
                        "t=%.2fs [%s] (%.1f, %.1f): %s",
                        tSec, currentActivity.name, rawPose.x(), rawPose.y(), desc
                    )
                    if (collisions.none { it.contains(wallName) && it.contains(currentActivity.name) }) {
                        collisions.add(msg)
                    }
                }
            }

            val pose = follower.pose()
            val hDeg = ((Math.toDegrees(pose.heading()) % 360.0) + 360.0) % 360.0
            val stepDist = hypot(pose.x() - prevX, pose.y() - prevY)
            totalDistance += stepDist
            spanDist += stepDist
            prevX = pose.x()
            prevY = pose.y()

            // 3. Exact physical clearance check
            val clr = BioBuzzFieldGeometry.evaluateClearance(
                x = pose.x(),
                y = pose.y(),
                headingRad = pose.heading(),
                scooperDown = scooperDown,
                activeFlowerTarget = activeFlower,
                wallToleranceInches = 0.08
            )
            minWall = min(minWall, clr.wallClearanceInches)
            minHive = min(minHive, clr.hiveLegClearanceInches)
            minFlower = min(minFlower, clr.flowerClearanceInches)
            spanMinClear = min(spanMinClear, clr.minClearanceInches)

            if (config.parkTarget != ParkTarget.NONE) {
                val livePark = BioBuzzFieldGeometry.evaluateParkPlacement(
                    x = pose.x(),
                    y = pose.y(),
                    headingRad = pose.heading(),
                    alliance = config.alliance,
                    parkTarget = config.parkTarget
                )
                if (livePark.oppositeHalfOverlapYInches > maxOppositeParkHalfOverlap) {
                    maxOppositeParkHalfOverlap = livePark.oppositeHalfOverlapYInches
                }
                if (oppositePartnerPolygon != null &&
                    (currentActivity == AutoActivityKind.PARK_TRAVERSE ||
                        currentActivity == AutoActivityKind.EMERGENCY_PARK_TRAVERSE ||
                        currentActivity == AutoActivityKind.PARKED)
                ) {
                    val chassisPoly = BioBuzzFieldGeometry.getChassisCorners(pose.x(), pose.y(), pose.heading())
                    val dPartner = BioBuzzFieldGeometry.polygonDistance(chassisPoly, oppositePartnerPolygon)
                    if (dPartner < minOppositePartnerClearanceDuringPark) {
                        minOppositePartnerClearanceDuringPark = dPartner
                    }
                }
            }

            if (clr.hasCollision) {
                for (desc in clr.collisionDescriptions) {
                    val msg = String.format(
                        Locale.US,
                        "t=%.2fs [%s] (%.1f, %.1f, %.1f°): %s",
                        tSec, currentActivity.name, pose.x(), pose.y(), hDeg, desc
                    )
                    if (collisions.none { it.endsWith(desc) && it.contains(currentActivity.name) }) {
                        collisions.add(msg)
                    }
                }
            }

            // 5. Downsampled frame capture for visualizers / CSV
            if (elapsedMs % frameSampleEveryMs == 0L || completionMs == elapsedMs) {
                val speed = hypot(plant.robotFwdVel, plant.robotStrVel)
                frames.add(
                    PoseFrame(
                        timeSec = tSec,
                        x = pose.x(),
                        y = pose.y(),
                        headingDeg = hDeg,
                        speedInPerSec = speed,
                        omegaDegPerSec = Math.toDegrees(plant.omegaRadPerSec),
                        activity = currentActivity,
                        stepText = currentStep,
                        intakeActive = intakeActive,
                        scooperDown = scooperDown,
                        flywheelVel = measuredFlywheelVel,
                        targetFlywheelVel = targetFlywheelVel,
                        feederServosOpen = servosOpen,
                        ballsDescription = currentBallsHeld,
                        wallClearanceIn = clr.wallClearanceInches,
                        hiveClearanceIn = clr.hiveLegClearanceInches,
                        flowerClearanceIn = clr.flowerClearanceInches
                    )
                )
            }

            if (completionMs != null && hypot(plant.robotFwdVel, plant.robotStrVel) < 0.5) {
                break
            }

            elapsedMs += dtMs
            nowMs += dtMs
        }

        val finalPose = follower.pose()
        val finalHDeg = ((Math.toDegrees(finalPose.heading()) % 360.0) + 360.0) % 360.0
        val finalSec = (completionMs ?: maxSimMs) / 1000.0
        if (finalSec >= spanStartSec) {
            spans.add(
                ActivitySpan(
                    startSec = spanStartSec,
                    endSec = finalSec,
                    activity = spanActivity,
                    stepText = spanStep,
                    startX = spanStartX,
                    startY = spanStartY,
                    startHeadingDeg = spanStartH,
                    endX = finalPose.x(),
                    endY = finalPose.y(),
                    endHeadingDeg = finalHDeg,
                    distanceTraveledIn = spanDist,
                    minClearanceIn = if (spanMinClear.isInfinite()) 0.0 else spanMinClear
                )
            )
        }

        val finishedInTime = completionMs != null && completionMs <= 30_000L
        val parkPlacement = if (config.parkTarget == ParkTarget.NONE) {
            null
        } else {
            BioBuzzFieldGeometry.evaluateParkPlacement(
                x = finalPose.x(),
                y = finalPose.y(),
                headingRad = finalPose.heading(),
                alliance = config.alliance,
                parkTarget = config.parkTarget
            )
        }
        val parkedCleanly = if (config.parkTarget == ParkTarget.NONE) {
            true
        } else {
            val expectedPark = AutoRoutePlanner.getParkPose(config.alliance, config.parkTarget)
            val atPose = hypot(finalPose.x() - expectedPark.x(), finalPose.y() - expectedPark.y()) <= 2.5
            atPose &&
                parkPlacement != null &&
                parkPlacement.isInsidePark &&
                parkPlacement.avoidsOppositeHalf &&
                parkPlacement.overlapAreaSqInches in 20.0..52.0 &&
                maxOppositeParkHalfOverlap <= 0.0
        }

        val configId = buildConfigId(config, tagScenario)

        return SimulationResult(
            configId = configId,
            config = config,
            tagScenario = tagScenario,
            completionTimeSec = finalSec,
            totalDistanceIn = totalDistance,
            minWallClearanceIn = minWall,
            minHiveLegClearanceIn = minHive,
            minFlowerClearanceIn = minFlower,
            collisions = collisions,
            pathTimeouts = pathTimeouts,
            preemptedBy265Cutoff = preempted265,
            finishedBefore30Sec = finishedInTime,
            parkedCleanly = parkedCleanly,
            parkPlacement = parkPlacement,
            maxOppositeParkHalfOverlapIn = maxOppositeParkHalfOverlap,
            minOppositePartnerClearanceDuringParkIn = minOppositePartnerClearanceDuringPark,
            shotsCompleted = shotsCompleted,
            ballsScoredSummary = ballsScoredLog,
            activityTimeline = spans,
            frames = frames
        )
    }

    fun buildConfigId(c: AutoConfig, scenario: TagScenario = TagScenario.ALWAYS_VISIBLE): String {
        fun fmtWait(cc: CycleConfig): String = when (cc.waitCondition) {
            CycleWaitCondition.NONE -> ""
            CycleWaitCondition.TIME_DELAY -> "_WAIT_${String.format(Locale.US, "%.1fs", cc.waitDelaySec)}"
            CycleWaitCondition.APRIL_TAG_MOVED -> "_WAIT_TAGMOVED"
        }
        val c2Str = if (c.cycle2.target == PickupTarget.NONE) {
            "C2_NONE"
        } else {
            "C2_${c.cycle2.target}_${c.cycle2.route}_${c.cycle2.side}_${c.cycle2.shootPos}${fmtWait(c.cycle2)}"
        }
        val c3Str = if (c.cycle2.target == PickupTarget.NONE || c.cycle3.target == PickupTarget.NONE) {
            "C3_NONE"
        } else {
            "C3_${c.cycle3.target}_${c.cycle3.route}_${c.cycle3.side}_${c.cycle3.shootPos}${fmtWait(c.cycle3)}"
        }
        val c4Str = if (
            c.cycle2.target == PickupTarget.NONE ||
            c.cycle3.target == PickupTarget.NONE ||
            c.cycle4.target == PickupTarget.NONE
        ) {
            ""
        } else {
            "__C4_${c.cycle4.target}_${c.cycle4.route}_${c.cycle4.side}_${c.cycle4.shootPos}${fmtWait(c.cycle4)}"
        }
        val pkStr = if (c.parkTarget == ParkTarget.NONE) "PK_NONE" else "PK_${c.parkTarget}_${c.parkRoute}"
        val pmPrefix = if (c.pathMode == PathMode.PER_CYCLE) "" else "${c.pathMode.name}_"
        val scenSuffix = if (scenario == TagScenario.ALWAYS_VISIBLE) "" else "__${scenario.name}"
        return "${c.alliance}_${pmPrefix}${c.startSide}_C1_${c.c1Shoot}__${c2Str}__${c3Str}${c4Str}__${pkStr}$scenSuffix"
    }
}
