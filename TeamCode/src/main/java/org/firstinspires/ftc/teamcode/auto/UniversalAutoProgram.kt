package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import org.firstinspires.ftc.teamcode.nextftc.NextCommand
import org.firstinspires.ftc.teamcode.nextftc.deferred
import org.firstinspires.ftc.teamcode.nextftc.delay
import org.firstinspires.ftc.teamcode.nextftc.followPath
import org.firstinspires.ftc.teamcode.nextftc.instant
import org.firstinspires.ftc.teamcode.nextftc.series
import java.util.Locale
import kotlin.math.hypot
import kotlin.math.roundToLong

enum class AutoActivityKind {
    IDLE,
    START_DELAY,
    CYCLE_WAIT,
    TRAVERSE,
    AIM_AND_SHOOT,
    TAG_RECOVERY_TRAVERSE,
    INTAKE_GARDEN_POLLEN,
    SCOOP_LOWER,
    SCOOP_FLOWER_POLLEN,
    SCOOP_RETRACT,
    PARK_TRAVERSE,
    EMERGENCY_PARK_TRAVERSE,
    PARKED
}

/**
 * Hardware/Simulation abstraction for [UniversalAutoProgram] so the exact same command sequence
 * executes identically on physical REV Hub hardware and in the closed-loop JVM physics simulator.
 */
interface AutoExecutionHooks {
    val follower: Follower
    val clockMs: () -> Long
    val robot: RobotHardware? get() = null

    fun setStep(stepText: String, activity: AutoActivityKind, activeFlower: PickupTarget? = null)
    fun isAllianceTagVisible(sideHint: StartSide? = null): Boolean
    fun getAllianceTagSnapshot(): LimelightAimingSubsystem.AllianceTagSnapshot {
        val visible = isAllianceTagVisible()
        return LimelightAimingSubsystem.AllianceTagSnapshot(
            hasUprightElevatedTag = visible,
            hasAnyRawAllianceTag = visible
        )
    }
    fun getAllianceTagDistanceInches(): Double?
    /**
     * Optional pitch-corrected AprilTag cluster height above the floor (inches), used to add
     * extra flywheel velocity when the alliance Hive cell is tipped UP above its flat 42.32" pose.
     */
    fun getAllianceTagHeightInches(): Double? = null
    /**
     * Optional signed AprilTag aiming error in degrees (`tx - aimOffset`, positive = target right).
     * When non-null during [LaunchRoutineCommand], gently trims in-place chassis heading (`|turn| <= 0.22`)
     * to cancel 1°–4° odometry heading drift accumulated after Garden/Flower wall seating.
     */
    fun getAllianceAimErrorDegrees(): Double? = null
    fun getChassisAngularVelocityDegPerSec(): Double = 0.0
    fun getBaseTargetVelocity(): Double = IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY
    fun getNectarBaseTargetVelocity(): Double = getBaseTargetVelocity()
    fun getPollenBaseTargetVelocity(): Double = IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY
    fun getMeasuredFlywheelVelocity(): Double? = null
    fun getMeasuredPollenFlywheelVelocity(): Double? = null

    fun setIntakeForward()
    fun setIntakeStopped()
    fun setScooperDown()
    fun setScooperUp()
    fun preSpinFlywheels(targetVel: Double = getBaseTargetVelocity()) {}
    fun preSpinDualFlywheels(
        nectarTargetVel: Double = getNectarBaseTargetVelocity(),
        pollenTargetVel: Double = getPollenBaseTargetVelocity()
    ) {
        preSpinFlywheels(nectarTargetVel)
    }
    fun stopFlywheelsAndServos()
    fun applyWallSeatDrive(fwd: Double, str: Double, turn: Double) {}
    fun clearWallSeatDrive() {}
    fun setPathPassThrough(enabled: Boolean) {}
    fun setPathPassThroughMode(mode: PassThroughMode) {
        setPathPassThrough(mode.isBlending)
    }
    fun onLaunchActuatorState(targetVel: Double, intakeOn: Boolean, servosOpen: Boolean) {}
    fun onPathTimeout(stepDescription: String, path: Path) {}
}

/**
 * Single-source-of-truth autonomous command builder for [UniversalAutoOpMode].
 */
object UniversalAutoProgram {

    const val EMERGENCY_PARK_CUTOFF_MS = 26_500L
    const val MATCH_DURATION_MS = 30_000L
    const val GARDEN_PLUNGE_TIMEOUT_MS = 950L
    const val GARDEN_INTAKE_MS = 280L
    const val GARDEN_EXIT_INTAKE_MS = 550L
    const val SCOOP_LOWER_MS = 140L
    const val FLOWER_SCOOP_DWELL_MS = 1_450L
    const val FLOWER_SCOOP_ADVANCE_TIMEOUT_MS = 900L
    const val FLOWER_SCOOP_RETRACT_TIMEOUT_MS = 1_100L
    const val FLOWER_STALL_GRACE_MS = 220L
    const val FLOWER_STALL_WINDOW_MS = 180L
    const val FLOWER_STALL_MIN_MOVE_IN = 0.25
    const val FLOWER_STALL_SEATED_DIST_IN = 4.5
    const val FLOWER_STALL_SEATED_DWELL_MS = 750L
    const val FLOWER_STALL_EARLY_DWELL_MS = 200L
    const val MIN_SPINUP_MS = 160L
    const val TAG_WAIT_INTAKE_SETTLE_MS = 1_200L
    const val TAG_BASELINE_SETTLE_MS = 80L
    const val TAG_MOVE_CONFIRM_MS = 160L
    const val PRELOAD_LAUNCH_FEED_MS = 1_150L
    const val LAUNCH_FEED_MS = 1_300L
    @JvmField var ENABLE_BALL_DIP_EARLY_EXIT = true

    fun describeTargetBalls(target: PickupTarget, alliance: AllianceColor): String = when (target) {
        PickupTarget.NONE -> "None"
        PickupTarget.GARDEN -> "4x Yellow Pollen (${alliance.name} Garden)"
        PickupTarget.RED_PARK_SIDE -> "4x Yellow Pollen (Flower 1 Top)"
        PickupTarget.BLUE_GARDEN_SIDE -> "4x Yellow Pollen (Flower 2 Right)"
        PickupTarget.BLUE_PARK_SIDE -> "4x Yellow Pollen (Flower 3 Bottom)"
        PickupTarget.RED_GARDEN_SIDE -> "4x Yellow Pollen (Flower 4 Left)"
    }

    fun buildCommand(
        config: AutoConfig,
        hooks: AutoExecutionHooks,
        updateFollowerInline: Boolean = false
    ): NextCommand {
        val follower = hooks.follower
        val clock = hooks.clockMs
        val routine = mutableListOf<NextCommand>()
        var autoStartTimeMs = 0L
        var engagedScoopFlower: PickupTarget? = null

        fun followSegmentsDynamic(
            stepLabel: String,
            activity: AutoActivityKind,
            activeFlower: PickupTarget? = null,
            finalSegmentTimeoutMs: Long = 6000L,
            onProgressHook: (() -> Unit)? = null,
            onSegmentTimeout: (() -> Unit)? = null,
            segmentSupplier: (Pose) -> List<AutoRoutePlanner.PlannedSegment>
        ): NextCommand = deferred {
            hooks.setStep(stepLabel, activity, activeFlower)
            val livePose = follower.pose()
            val segs = segmentSupplier(livePose)
            if (segs.isEmpty()) {
                instant {}
            } else {
                series(
                    *segs.mapIndexed { idx, seg ->
                        val isFinal = idx == segs.lastIndex
                        val segTimeout = seg.timeoutMsOverride ?: if (isFinal) finalSegmentTimeoutMs else 6000L
                        followPath(
                            follower = follower,
                            path = seg.path,
                            timeoutMs = segTimeout,
                            clockMs = clock,
                            updateFollowerInline = updateFollowerInline,
                            passThroughMode = seg.passThroughMode,
                            onPassThroughModeChange = { mode -> hooks.setPathPassThroughMode(mode) },
                            onProgress = onProgressHook,
                            onTimeout = { p ->
                                onSegmentTimeout?.invoke()
                                if (segTimeout >= 6000L) {
                                    hooks.onPathTimeout(stepLabel, p)
                                }
                            }
                        )
                    }.toTypedArray()
                )
            }
        }

        fun expectedNectarVelocityForShootPose(shootPose: Pose, side: StartSide): Double {
            val expectedDist = AutoRoutePlanner.estimateShootHorizontalDistanceInches(shootPose, config.alliance, side)
            return IntakeLauncherSubsystem.getDistanceScaledVelocity(hooks.getNectarBaseTargetVelocity(), expectedDist)
        }

        fun expectedPollenVelocityForShootPose(shootPose: Pose, side: StartSide): Double {
            val expectedDist = AutoRoutePlanner.estimateShootHorizontalDistanceInches(shootPose, config.alliance, side)
            return IntakeLauncherSubsystem.getDistanceScaledVelocity(hooks.getPollenBaseTargetVelocity(), expectedDist)
        }

        fun preSpinForShootPose(shootPose: Pose, side: StartSide) {
            val nectarVel = expectedNectarVelocityForShootPose(shootPose, side)
            val pollenVel = expectedPollenVelocityForShootPose(shootPose, side)
            hooks.preSpinDualFlywheels(nectarVel, pollenVel)
        }

        fun buildLaunchWithOptionalRecovery(
            cycleLabel: String,
            intendedSide: StartSide,
            shootType: ShootPos,
            recoveryRoute: TraverseRoute,
            maxTagWaitMs: Long,
            feedMs: Long = LAUNCH_FEED_MS
        ): NextCommand {
            val effectiveMode = config.aprilTagMode

            fun makeLaunchCmd(
                labelPrefix: String,
                mode: AprilTagMode,
                waitMs: Long,
                activeSide: StartSide
            ): LaunchRoutineCommand {
                val waitForever = (mode == AprilTagMode.WAIT_IN_PLACE)
                val requireTag = (mode != AprilTagMode.OFF)
                val nominalShootPose = AutoRoutePlanner.getShootPose(config.alliance, shootType, activeSide)
                val initialNectarVel = expectedNectarVelocityForShootPose(nominalShootPose, activeSide)
                val initialPollenVel = expectedPollenVelocityForShootPose(nominalShootPose, activeSide)
                fun resolveEffectiveShootDistance(): Pair<Double, Double?> {
                    val liveVisionDist = hooks.getAllianceTagDistanceInches()
                    val tagHeight = hooks.getAllianceTagHeightInches()
                    val effectiveDist = if (liveVisionDist != null && liveVisionDist > 0.0) {
                        liveVisionDist
                    } else {
                        AutoRoutePlanner.estimateShootHorizontalDistanceInches(follower.pose(), config.alliance, activeSide)
                    }
                    return Pair(effectiveDist, tagHeight)
                }
                return LaunchRoutineCommand(
                    robot = hooks.robot,
                    durationMs = if (waitForever) Long.MAX_VALUE else (waitMs + feedMs + 1200L),
                    targetVelocity = initialNectarVel,
                    pollenTargetVelocity = initialPollenVel,
                    // Leave minVelocity = null so LaunchRoutineCommand dynamically gates each side against
                    // (liveDistanceScaledTargetVelocity - MIN_VELOCITY_TOLERANCE_TICKS) across close & far shots!
                    minVelocity = null,
                    pollenMinVelocity = null,
                    velocitySupplier = {
                        val (effectiveDist, tagHeight) = resolveEffectiveShootDistance()
                        IntakeLauncherSubsystem.getDistanceScaledVelocity(
                            hooks.getNectarBaseTargetVelocity(),
                            effectiveDist,
                            tagHeight
                        )
                    },
                    pollenVelocitySupplier = {
                        val (effectiveDist, tagHeight) = resolveEffectiveShootDistance()
                        IntakeLauncherSubsystem.getDistanceScaledVelocity(
                            hooks.getPollenBaseTargetVelocity(),
                            effectiveDist,
                            tagHeight
                        )
                    },
                    tagValidator = if (requireTag) {
                        { hooks.isAllianceTagVisible() }
                    } else null,
                    onStatusUpdate = { msg -> hooks.setStep("$labelPrefix: $msg", AutoActivityKind.AIM_AND_SHOOT) },
                    maxTagWaitMs = when (mode) {
                        AprilTagMode.WAIT_IN_PLACE -> Long.MAX_VALUE
                        AprilTagMode.REROUTE -> waitMs
                        AprilTagMode.OFF -> 1000L
                    },
                    minSpinupMs = MIN_SPINUP_MS,
                    feedDurationMs = feedMs,
                    requireLiveTagAtLaunch = waitForever,
                    intakeHoldSettleMs = if (waitForever || waitMs > TAG_WAIT_INTAKE_SETTLE_MS) {
                        TAG_WAIT_INTAKE_SETTLE_MS
                    } else {
                        Long.MAX_VALUE
                    },
                    clockMs = clock,
                    measuredVelocitySupplier = if (hooks.robot?.pollenLauncher != null || hooks.getMeasuredPollenFlywheelVelocity() != null || hooks.getMeasuredFlywheelVelocity() != null) {
                        { hooks.getMeasuredPollenFlywheelVelocity() ?: hooks.getMeasuredFlywheelVelocity() ?: (hooks.robot?.pollenLauncher?.velocity ?: 0.0) }
                    } else null,
                    measuredPollenVelocitySupplier = if (hooks.robot?.pollenLauncher != null || hooks.getMeasuredPollenFlywheelVelocity() != null || hooks.getMeasuredFlywheelVelocity() != null) {
                        { hooks.getMeasuredPollenFlywheelVelocity() ?: hooks.getMeasuredFlywheelVelocity() ?: (hooks.robot?.pollenLauncher?.velocity ?: 0.0) }
                    } else null,
                    onActuatorState = { vel, intake, servos -> hooks.onLaunchActuatorState(vel, intake, servos) },
                    aimErrorSupplier = { hooks.getAllianceAimErrorDegrees() },
                    angularVelocityDegPerSecSupplier = { hooks.getChassisAngularVelocityDegPerSec() },
                    enableEarlyBallCountExit = ENABLE_BALL_DIP_EARLY_EXIT,
                    loweredTagDetectedSupplier = if (mode == AprilTagMode.REROUTE) {
                        {
                            val snap = hooks.getAllianceTagSnapshot()
                            !snap.hasUprightElevatedTag && snap.hasAnyRawAllianceTag
                        }
                    } else null,
                    onAimTurnPower = { turn ->
                        if (kotlin.math.abs(turn) > 1e-4) {
                            hooks.applyWallSeatDrive(0.0, 0.0, turn)
                        } else {
                            hooks.clearWallSeatDrive()
                        }
                    },
                    onStart = { hooks.setStep("$labelPrefix: Spinning up & checking AprilTag...", AutoActivityKind.AIM_AND_SHOOT) }
                )
            }

            return object : NextCommand {
                private var primaryLaunch: LaunchRoutineCommand? = null
                private var recoverySeq: NextCommand? = null

                override fun start() {
                    recoverySeq = null
                    primaryLaunch = makeLaunchCmd(cycleLabel, effectiveMode, maxTagWaitMs, intendedSide).also { it.start() }
                }

                override fun execute() {
                    if (recoverySeq != null) {
                        recoverySeq!!.execute()
                    } else {
                        primaryLaunch?.execute()
                    }
                }

                override fun isFinished(): Boolean {
                    if (recoverySeq != null) return recoverySeq!!.isFinished()
                    val prim = primaryLaunch ?: return true
                    if (!prim.isFinished()) return false

                    prim.end(false)
                    if (prim.abortedNoTag && effectiveMode == AprilTagMode.REROUTE) {
                        val oppositeSide = if (intendedSide == StartSide.AUDIENCE) StartSide.FAR_SIDE else StartSide.AUDIENCE
                        val oppositeShoot = AutoRoutePlanner.getShootPose(config.alliance, shootType, oppositeSide)
                        val routeDesc = config.describeRoute(recoveryRoute)

                        val seq = series(
                            instant { preSpinForShootPose(oppositeShoot, oppositeSide) },
                            followSegmentsDynamic(
                                "$cycleLabel: No tag on ${intendedSide.name}! Rerouting via $routeDesc to ${oppositeSide.name}...",
                                AutoActivityKind.TAG_RECOVERY_TRAVERSE
                            ) { from ->
                                AutoRoutePlanner.planToShootSegments(from, config.alliance, recoveryRoute, oppositeShoot, config.pathMode)
                            },
                            makeLaunchCmd(
                                labelPrefix = "$cycleLabel (Opposite Recovery)",
                                mode = AprilTagMode.WAIT_IN_PLACE, // Wait in place on opposite side until tag seen or <=26.5s park cutoff
                                waitMs = 25_000L,
                                activeSide = oppositeSide
                            )
                        )
                        recoverySeq = seq
                        seq.start()
                        return false
                    }
                    return true
                }

                override fun end(interrupted: Boolean) {
                    if (recoverySeq != null) {
                        recoverySeq?.end(interrupted)
                    } else {
                        primaryLaunch?.end(interrupted)
                    }
                }
            }
        }

        // Record start timestamp
        routine.add(instant { autoStartTimeMs = clock() })

        // 1. Optional Start Delay
        if (config.startDelay > 0) {
            routine.add(instant {
                hooks.setStep("Waiting for start delay (${config.startDelay}s)...", AutoActivityKind.START_DELAY)
            })
            routine.add(delay(config.startDelay * 1000L, clock))
        }

        // 2. Cycle 1 (Preload: 4x Yellow Pollen) — pre-spin flywheels to C1 shoot-pose distance RPM during off-wall move!
        val c1Start = AutoRoutePlanner.getStartPose(config.alliance, config.startSide, config.c1Shoot)
        val c1Shoot = AutoRoutePlanner.getShootPose(config.alliance, config.c1Shoot, config.startSide)
        routine.add(instant { preSpinForShootPose(c1Shoot, config.startSide) })
        if (hypot(c1Start.x() - c1Shoot.x(), c1Start.y() - c1Shoot.y()) > 0.2 ||
            kotlin.math.abs(c1Start.heading() - c1Shoot.heading()) > 1e-2
        ) {
            routine.add(
                followSegmentsDynamic("C1: Moving off wall to ${config.c1Shoot.name} Shoot Pos...", AutoActivityKind.TRAVERSE) { from ->
                    AutoRoutePlanner.planStartToFirstShootSegments(from, c1Shoot)
                }
            )
        }

        routine.add(
            buildLaunchWithOptionalRecovery(
                cycleLabel = "C1 (Preload)",
                intendedSide = config.startSide,
                shootType = config.c1Shoot,
                recoveryRoute = config.cycle2.route,
                maxTagWaitMs = config.cycle2.maxTagWaitMs,
                feedMs = PRELOAD_LAUNCH_FEED_MS
            )
        )

        fun buildBetweenCycleWaitCommand(cycleNum: Int, cycleConfig: CycleConfig): NextCommand? {
            return when (cycleConfig.waitCondition) {
                CycleWaitCondition.NONE -> null
                CycleWaitCondition.TIME_DELAY -> {
                    val delayMs = (cycleConfig.waitDelaySec * 1000.0).roundToLong().coerceAtLeast(0L)
                    if (delayMs <= 0L) {
                        null
                    } else {
                        object : NextCommand {
                            private var waitStartMs = 0L
                            private var lastStatusBucket = -1L

                            override fun start() {
                                waitStartMs = clock()
                                lastStatusBucket = -1L
                                hooks.stopFlywheelsAndServos()
                                hooks.setIntakeStopped()
                                hooks.setStep(
                                    String.format(
                                        Locale.US,
                                        "C%d: Waiting %.1fs time delay before starting cycle...",
                                        cycleNum,
                                        cycleConfig.waitDelaySec
                                    ),
                                    AutoActivityKind.CYCLE_WAIT
                                )
                            }

                            override fun execute() {
                                val elapsed = clock() - waitStartMs
                                val bucket = elapsed / 500L
                                if (elapsed >= 500L && bucket != lastStatusBucket) {
                                    lastStatusBucket = bucket
                                    val remSec = ((delayMs - elapsed).coerceAtLeast(0L)) / 1000.0
                                    hooks.setStep(
                                        String.format(
                                            Locale.US,
                                            "C%d: Waiting %.1fs delay (%.1fs remaining)...",
                                            cycleNum,
                                            cycleConfig.waitDelaySec,
                                            remSec
                                        ),
                                        AutoActivityKind.CYCLE_WAIT
                                    )
                                }
                            }

                            override fun isFinished(): Boolean = (clock() - waitStartMs) >= delayMs
                        }
                    }
                }
                CycleWaitCondition.APRIL_TAG_MOVED -> {
                    val maxWaitMs = if (cycleConfig.maxMoveWaitSec > 0.0) {
                        (cycleConfig.maxMoveWaitSec * 1000.0).roundToLong().coerceAtLeast(100L)
                    } else {
                        Long.MAX_VALUE
                    }
                    object : NextCommand {
                        private var waitStartMs = 0L
                        private val baselineSamples = mutableListOf<LimelightAimingSubsystem.AllianceTagSnapshot>()
                        private var baselineLocked = false
                        private var baseline = LimelightAimingSubsystem.AllianceTagSnapshot(
                            hasUprightElevatedTag = false,
                            hasAnyRawAllianceTag = false
                        )
                        private var movedSinceMs: Long? = null
                        private var confirmedMoved = false
                        private var lastStatusBucket = -1L

                        override fun start() {
                            waitStartMs = clock()
                            hooks.stopFlywheelsAndServos()
                            hooks.setIntakeStopped()
                            baselineSamples.clear()
                            val firstSnap = hooks.getAllianceTagSnapshot()
                            baselineSamples.add(firstSnap)
                            baseline = firstSnap
                            baselineLocked = false
                            movedSinceMs = null
                            confirmedMoved = false
                            lastStatusBucket = -1L
                            val baseDesc = if (baseline.hasUprightElevatedTag) "UP" else "DOWN"
                            val timeoutSuffix = if (maxWaitMs < Long.MAX_VALUE) {
                                String.format(Locale.US, " (max %.1fs)", cycleConfig.maxMoveWaitSec)
                            } else ""
                            hooks.setStep(
                                "C$cycleNum: Waiting for AprilTag / Hive movement from $baseDesc$timeoutSuffix before starting cycle...",
                                AutoActivityKind.CYCLE_WAIT
                            )
                        }

                        override fun execute() {
                            if (confirmedMoved) return
                            val now = clock()
                            val elapsed = now - waitStartMs

                            if (maxWaitMs < Long.MAX_VALUE && elapsed >= maxWaitMs) {
                                confirmedMoved = true
                                hooks.setStep(
                                    String.format(
                                        Locale.US,
                                        "C%d: Max AprilTag wait (%.1fs) reached! Starting cycle...",
                                        cycleNum,
                                        cycleConfig.maxMoveWaitSec
                                    ),
                                    AutoActivityKind.CYCLE_WAIT
                                )
                                return
                            }

                            val current = hooks.getAllianceTagSnapshot()

                            if (!baselineLocked) {
                                baselineSamples.add(current)
                                baseline = LimelightAimingSubsystem.AllianceTagSnapshot.mergeBaseline(baselineSamples)
                                if (elapsed >= TAG_BASELINE_SETTLE_MS) {
                                    baselineLocked = true
                                }
                                return
                            }

                            if (current.hasMovedFrom(baseline)) {
                                if (movedSinceMs == null) {
                                    movedSinceMs = now
                                }
                                if ((now - movedSinceMs!!) >= TAG_MOVE_CONFIRM_MS) {
                                    confirmedMoved = true
                                    hooks.setStep(
                                        "C$cycleNum: AprilTag movement confirmed! Starting cycle...",
                                        AutoActivityKind.CYCLE_WAIT
                                    )
                                }
                            } else {
                                movedSinceMs = null
                                val bucket = elapsed / 500L
                                if (elapsed >= 500L && bucket != lastStatusBucket) {
                                    lastStatusBucket = bucket
                                    val baseDesc = if (baseline.hasUprightElevatedTag) "UP" else "DOWN"
                                    val timeoutInfo = if (maxWaitMs < Long.MAX_VALUE) {
                                        String.format(Locale.US, " / %.1fs max", cycleConfig.maxMoveWaitSec)
                                    } else ""
                                    hooks.setStep(
                                        String.format(
                                            Locale.US,
                                            "C%d: Waiting in place for AprilTag movement from %s (%.1fs%s)...",
                                            cycleNum,
                                            baseDesc,
                                            elapsed / 1000.0,
                                            timeoutInfo
                                        ),
                                        AutoActivityKind.CYCLE_WAIT
                                    )
                                }
                            }
                        }

                        override fun isFinished(): Boolean = confirmedMoved
                    }
                }
            }
        }

        // 3. Generic Cycle Builder (Cycle 2, Cycle 3 & Cycle 4)
        fun addCycle(cycleNum: Int, cycleConfig: CycleConfig) {
            if (cycleConfig.target == PickupTarget.NONE) return
            buildBetweenCycleWaitCommand(cycleNum, cycleConfig)?.let { waitCmd ->
                routine.add(waitCmd)
            }
            val ballDesc = describeTargetBalls(cycleConfig.target, config.alliance)
            val isGarden = (cycleConfig.target == PickupTarget.GARDEN)
            val flowerApproachPose = if (!isGarden) {
                AutoRoutePlanner.getFlowerApproachPose(AutoRoutePlanner.targetToFlowerNum(cycleConfig.target))
            } else null
            val gardenCornerPose = if (isGarden) {
                AutoRoutePlanner.getGardenCornerPose(config.alliance)
            } else null

            var scooperPreLoweredAtMs: Long? = null
            var scoopStalledOnWall = false
            var gardenIntakeStarted = false
            val cycleRouteDesc = config.describeRoute(cycleConfig.route)
            val pickupTraverseLabel = "C$cycleNum: Traversing via $cycleRouteDesc to ${cycleConfig.target.name} ($ballDesc)..."

            // 3a. Traverse dynamically from live pose to Garden or Flower staging.
            //     - For GARDEN pickups: spin up intake within 26.0" of the corner so total intake window stays <= 1500ms.
            //     - For FLOWER pickups: deploy +4.0" scooper & start intake once aligned (<=20°) within 5.5" of 26.5"/117.5" staging!
            routine.add(instant {
                scooperPreLoweredAtMs = null
                scoopStalledOnWall = false
                gardenIntakeStarted = false
                hooks.stopFlywheelsAndServos()
            })
            routine.add(
                followSegmentsDynamic(
                    stepLabel = pickupTraverseLabel,
                    activity = AutoActivityKind.TRAVERSE,
                    finalSegmentTimeoutMs = if (isGarden) GARDEN_PLUNGE_TIMEOUT_MS else 6000L,
                    onProgressHook = when {
                        isGarden && gardenCornerPose != null -> {
                            {
                                if (!gardenIntakeStarted) {
                                    val p = follower.pose()
                                    if (hypot(p.x() - gardenCornerPose.x(), p.y() - gardenCornerPose.y()) <= 28.0) {
                                        gardenIntakeStarted = true
                                        hooks.setIntakeForward()
                                    }
                                }
                            }
                        }
                        flowerApproachPose != null -> {
                            {
                                if (scooperPreLoweredAtMs == null) {
                                    val p = follower.pose()
                                    var hErr = flowerApproachPose.heading() - p.heading()
                                    while (hErr > Math.PI) hErr -= 2.0 * Math.PI
                                    while (hErr < -Math.PI) hErr += 2.0 * Math.PI
                                    if (hypot(p.x() - flowerApproachPose.x(), p.y() - flowerApproachPose.y()) <= 5.5 &&
                                        kotlin.math.abs(hErr) <= Math.toRadians(20.0)
                                    ) {
                                        scooperPreLoweredAtMs = clock()
                                        engagedScoopFlower = cycleConfig.target
                                        hooks.setStep(pickupTraverseLabel, AutoActivityKind.TRAVERSE, cycleConfig.target)
                                        hooks.setScooperDown()
                                        hooks.setIntakeForward()
                                    }
                                }
                            }
                        }
                        else -> null
                    }
                ) { from ->
                    AutoRoutePlanner.planToPickupSegments(from, config.alliance, cycleConfig.target, cycleConfig.route, config.pathMode)
                }
            )

            // 3b. Ball Collection (Garden 4x Yellow Pollen flush against corner walls vs. Perimeter Flower 4x Yellow Pollen)
            if (isGarden) {
                val targetCornerHeadingRad = if (config.alliance == AllianceColor.BLUE) {
                    Math.toRadians(90.0)
                } else {
                    Math.toRadians(270.0)
                }
                routine.add(object : NextCommand {
                    private var intakeStartMs = 0L

                    override fun start() {
                        intakeStartMs = clock()
                        hooks.setStep(
                            "C$cycleNum: Intaking 4x Yellow Pollen in ${config.alliance.name} Garden (flush wall seat)...",
                            AutoActivityKind.INTAKE_GARDEN_POLLEN
                        )
                        hooks.setIntakeForward()
                    }

                    override fun execute() {
                        var hErr = targetCornerHeadingRad - follower.pose().heading()
                        while (hErr > Math.PI) hErr -= 2.0 * Math.PI
                        while (hErr < -Math.PI) hErr += 2.0 * Math.PI
                        val turnHold = (hErr * PedroConstants.HEADING_P).coerceIn(-0.25, 0.25)
                        hooks.applyWallSeatDrive(fwd = 0.22, str = -0.22, turn = turnHold)
                    }

                    override fun isFinished(): Boolean = (clock() - intakeStartMs) >= GARDEN_INTAKE_MS

                    override fun end(interrupted: Boolean) {
                        hooks.clearWallSeatDrive()
                        if (interrupted) {
                            hooks.setIntakeStopped()
                        }
                    }
                })
            } else {
                val flowerScoopPose = AutoRoutePlanner.getFlowerScoopPose(
                    AutoRoutePlanner.targetToFlowerNum(cycleConfig.target)
                )
                val flowerHeadingRad = flowerScoopPose.heading()
                // Only wait for remaining servo lower time if transit was too short to finish deploying on the move
                routine.add(object : NextCommand {
                    private var waitStartMs = 0L
                    private var remainingMs = 0L

                    override fun start() {
                        waitStartMs = clock()
                        engagedScoopFlower = cycleConfig.target
                        hooks.setScooperDown()
                        hooks.setIntakeForward()
                        val alreadyElapsed = scooperPreLoweredAtMs?.let { waitStartMs - it } ?: 0L
                        remainingMs = (SCOOP_LOWER_MS - alreadyElapsed).coerceAtLeast(0L)
                        if (remainingMs > 0L) {
                            hooks.setStep(
                                "C$cycleNum: Lowering scooper for ${cycleConfig.target.name}...",
                                AutoActivityKind.SCOOP_LOWER,
                                cycleConfig.target
                            )
                        }
                    }

                    override fun isFinished(): Boolean = (clock() - waitStartMs) >= remainingMs
                })

                val rawScoopAdvanceCmd = followSegmentsDynamic(
                    stepLabel = "C$cycleNum: Advancing +4.0\" scoop flush to wall in ${cycleConfig.target.name}...",
                    activity = AutoActivityKind.SCOOP_FLOWER_POLLEN,
                    activeFlower = cycleConfig.target,
                    finalSegmentTimeoutMs = FLOWER_SCOOP_ADVANCE_TIMEOUT_MS,
                    onSegmentTimeout = { scoopStalledOnWall = true }
                ) { from ->
                    AutoRoutePlanner.planFlowerScoopInSegments(from, cycleConfig.target)
                }
                routine.add(object : NextCommand {
                    private var advanceStartMs = 0L
                    private val poseWindow = ArrayDeque<Triple<Long, Double, Double>>(16)

                    override fun start() {
                        advanceStartMs = clock()
                        scoopStalledOnWall = false
                        poseWindow.clear()
                        val p = follower.pose()
                        poseWindow.addLast(Triple(advanceStartMs, p.x(), p.y()))
                        rawScoopAdvanceCmd.start()
                    }

                    override fun execute() {
                        rawScoopAdvanceCmd.execute()
                        val now = clock()
                        val p = follower.pose()
                        poseWindow.addLast(Triple(now, p.x(), p.y()))
                        while (poseWindow.size > 1 && (now - poseWindow[1].first) >= FLOWER_STALL_WINDOW_MS) {
                            poseWindow.removeFirst()
                        }
                    }

                    override fun isFinished(): Boolean {
                        if (rawScoopAdvanceCmd.isFinished()) return true
                        val now = clock()
                        if ((now - advanceStartMs) >= FLOWER_STALL_GRACE_MS && poseWindow.isNotEmpty()) {
                            val anchor = poseWindow.first()
                            if ((now - anchor.first) >= FLOWER_STALL_WINDOW_MS) {
                                val p = follower.pose()
                                val movedIn = hypot(p.x() - anchor.second, p.y() - anchor.third)
                                if (movedIn < FLOWER_STALL_MIN_MOVE_IN) {
                                    scoopStalledOnWall = true
                                    return true
                                }
                            }
                        }
                        return false
                    }

                    override fun end(interrupted: Boolean) {
                        rawScoopAdvanceCmd.end(interrupted || scoopStalledOnWall)
                    }
                })

                routine.add(object : NextCommand {
                    private var dwellStartMs = 0L
                    private var targetDwellMs = FLOWER_SCOOP_DWELL_MS
                    private var holdWallDrive = true

                    override fun start() {
                        dwellStartMs = clock()
                        if (!scoopStalledOnWall) {
                            targetDwellMs = FLOWER_SCOOP_DWELL_MS
                            holdWallDrive = true
                            hooks.setStep(
                                "C$cycleNum: Scoop flush against wall — extracting 4x Yellow Pollen from ${cycleConfig.target.name}...",
                                AutoActivityKind.SCOOP_FLOWER_POLLEN,
                                cycleConfig.target
                            )
                        } else {
                            val p = follower.pose()
                            val distToScoop = hypot(p.x() - flowerScoopPose.x(), p.y() - flowerScoopPose.y())
                            if (distToScoop <= FLOWER_STALL_SEATED_DIST_IN) {
                                targetDwellMs = FLOWER_STALL_SEATED_DWELL_MS
                                holdWallDrive = true
                                hooks.setStep(
                                    "C$cycleNum: Wall contact detected — quick ${targetDwellMs}ms extract from ${cycleConfig.target.name}...",
                                    AutoActivityKind.SCOOP_FLOWER_POLLEN,
                                    cycleConfig.target
                                )
                            } else {
                                targetDwellMs = FLOWER_STALL_EARLY_DWELL_MS
                                holdWallDrive = false
                                hooks.setStep(
                                    "C$cycleNum: Obstruction stall detected — brief ${targetDwellMs}ms intake before retracting from ${cycleConfig.target.name}...",
                                    AutoActivityKind.SCOOP_FLOWER_POLLEN,
                                    cycleConfig.target
                                )
                            }
                        }
                    }

                    override fun execute() {
                        var hErr = flowerHeadingRad - follower.pose().heading()
                        while (hErr > Math.PI) hErr -= 2.0 * Math.PI
                        while (hErr < -Math.PI) hErr += 2.0 * Math.PI
                        val turnHold = (hErr * PedroConstants.HEADING_P).coerceIn(-0.25, 0.25)
                        hooks.applyWallSeatDrive(
                            fwd = if (holdWallDrive) 0.18 else 0.0,
                            str = 0.0,
                            turn = turnHold
                        )
                    }

                    override fun isFinished(): Boolean = (clock() - dwellStartMs) >= targetDwellMs

                    override fun end(interrupted: Boolean) {
                        hooks.clearWallSeatDrive()
                    }
                })
                // Pre-spin flywheels to exact return shoot-pose distance RPM (servos remain closed!) as soon
                // as Flower dwell finishes so the ~1.0s SCOOP_RETRACT back-out overlaps flywheel acceleration!
                val flowerNextShoot = AutoRoutePlanner.getShootPose(config.alliance, cycleConfig.shootPos, cycleConfig.side)
                routine.add(instant { preSpinForShootPose(flowerNextShoot, cycleConfig.side) })
                routine.add(
                    followSegmentsDynamic(
                        stepLabel = "C$cycleNum: Backing 14.0\" clear of ${cycleConfig.target.name} with intake & pre-spin active...",
                        activity = AutoActivityKind.SCOOP_RETRACT,
                        activeFlower = cycleConfig.target,
                        finalSegmentTimeoutMs = FLOWER_SCOOP_RETRACT_TIMEOUT_MS
                    ) { from ->
                        AutoRoutePlanner.planFlowerBackOutSegments(from, cycleConfig.target)
                    }
                )
                routine.add(instant {
                    engagedScoopFlower = null
                    hooks.setScooperUp()
                    hooks.setIntakeStopped()
                })
            }

            // 3c. Pre-spin flywheels to destination shoot-pose distance velocity during return transit!
            val nextShoot = AutoRoutePlanner.getShootPose(config.alliance, cycleConfig.shootPos, cycleConfig.side)
            routine.add(instant { preSpinForShootPose(nextShoot, cycleConfig.side) })
            val returnToShootCmd = followSegmentsDynamic(
                stepLabel = "C$cycleNum: Returning via $cycleRouteDesc to ${cycleConfig.side.name} ${cycleConfig.shootPos.name} Shoot...",
                activity = AutoActivityKind.TRAVERSE
            ) { from ->
                AutoRoutePlanner.planToShootSegments(from, config.alliance, cycleConfig.route, nextShoot, config.pathMode)
            }
            if (isGarden) {
                routine.add(object : NextCommand {
                    private var exitStartMs = 0L
                    private var intakeStopped = false

                    override fun start() {
                        exitStartMs = clock()
                        intakeStopped = false
                        returnToShootCmd.start()
                    }

                    override fun execute() {
                        if (!intakeStopped && (clock() - exitStartMs) >= GARDEN_EXIT_INTAKE_MS) {
                            hooks.setIntakeStopped()
                            intakeStopped = true
                        }
                        returnToShootCmd.execute()
                    }

                    override fun isFinished(): Boolean = returnToShootCmd.isFinished()

                    override fun end(interrupted: Boolean) {
                        if (!intakeStopped) {
                            hooks.setIntakeStopped()
                            intakeStopped = true
                        }
                        returnToShootCmd.end(interrupted)
                    }
                })
            } else {
                routine.add(returnToShootCmd)
            }

            // 3d. Score collected balls (REROUTE across field, WAIT_IN_PLACE until tag, or OFF blind)
            routine.add(
                buildLaunchWithOptionalRecovery(
                    cycleLabel = "C$cycleNum",
                    intendedSide = cycleConfig.side,
                    shootType = cycleConfig.shootPos,
                    recoveryRoute = cycleConfig.route,
                    maxTagWaitMs = cycleConfig.maxTagWaitMs
                )
            )
        }

        val effectiveCycle2 = config.cycle2.copy(
            target = config.cycle2.target.coerceToAlliance(config.alliance)
        )
        val effectiveCycle3 = config.cycle3.copy(
            target = config.cycle3.target.coerceToAlliance(config.alliance)
        )
        val effectiveCycle4 = config.cycle4.copy(
            target = config.cycle4.target.coerceToAlliance(config.alliance)
        )

        addCycle(2, effectiveCycle2)
        if (effectiveCycle2.target != PickupTarget.NONE) {
            addCycle(3, effectiveCycle3)
            if (effectiveCycle3.target != PickupTarget.NONE) {
                addCycle(4, effectiveCycle4)
            }
        }

        val cycleSequence = series(*routine.toTypedArray())

        // 4. Parent Supervisor with <=26.5s Emergency Park Preemption & Graceful Endgame Park
        return object : NextCommand {
            private var activeSequence: NextCommand? = null
            private var isParking = false

            private fun buildParkCommand(emergency: Boolean): NextCommand {
                val parkCommands = mutableListOf<NextCommand>()
                val flowerToEscape = engagedScoopFlower
                parkCommands.add(instant {
                    hooks.clearWallSeatDrive()
                    hooks.setIntakeStopped()
                    hooks.stopFlywheelsAndServos()
                    if (flowerToEscape == null) {
                        hooks.setScooperUp()
                    }
                })
                if (flowerToEscape != null) {
                    parkCommands.add(
                        followSegmentsDynamic(
                            stepLabel = "Cutoff! Backing +4.0\" scoop clear of ${flowerToEscape.name} before raising...",
                            activity = AutoActivityKind.SCOOP_RETRACT,
                            activeFlower = flowerToEscape,
                            finalSegmentTimeoutMs = FLOWER_SCOOP_RETRACT_TIMEOUT_MS
                        ) { from ->
                            AutoRoutePlanner.planFlowerBackOutSegments(from, flowerToEscape)
                        }
                    )
                    parkCommands.add(instant {
                        engagedScoopFlower = null
                        hooks.setScooperUp()
                    })
                }

                if (config.parkTarget != ParkTarget.NONE) {
                    val parkRouteDesc = config.describeRoute(config.parkRoute)
                    val label = if (emergency) {
                        "26.5s Cutoff! Preempting cycle -> Safe Park (${config.parkTarget.name} via $parkRouteDesc)..."
                    } else {
                        "Cycles complete! Parking (${config.parkTarget.name} via $parkRouteDesc)..."
                    }
                    val kind = if (emergency) AutoActivityKind.EMERGENCY_PARK_TRAVERSE else AutoActivityKind.PARK_TRAVERSE
                    parkCommands.add(
                        followSegmentsDynamic(label, kind) { from ->
                            AutoRoutePlanner.planSafeParkSegments(from, config.alliance, config.parkTarget, config.parkRoute, config.pathMode)
                        }
                    )
                    parkCommands.add(instant {
                        hooks.setStep("Autonomous Complete & Parked (${config.parkTarget.name})!", AutoActivityKind.PARKED)
                    })
                } else {
                    parkCommands.add(instant {
                        hooks.setStep("Autonomous Complete!", AutoActivityKind.IDLE)
                    })
                }
                return series(*parkCommands.toTypedArray())
            }

            override fun start() {
                isParking = false
                engagedScoopFlower = null
                activeSequence = cycleSequence
                activeSequence?.start()
            }

            override fun execute() {
                val now = clock()
                if (!isParking && autoStartTimeMs > 0L) {
                    val elapsed = now - autoStartTimeMs
                    val reserveMs = if (config.parkTarget == ParkTarget.NONE) {
                        0L
                    } else {
                        AutoRoutePlanner.estimateSafeParkTimeMs(
                            fromPose = follower.pose(),
                            alliance = config.alliance,
                            parkTarget = config.parkTarget,
                            parkRoute = config.parkRoute,
                            scooperDown = (engagedScoopFlower != null),
                            pathMode = config.pathMode
                        )
                    }
                    val dynamicCutoffMs = (MATCH_DURATION_MS - reserveMs).coerceAtMost(EMERGENCY_PARK_CUTOFF_MS)
                    if (config.parkTarget != ParkTarget.NONE && elapsed >= dynamicCutoffMs) {
                        activeSequence?.end(true)
                        isParking = true
                        activeSequence = buildParkCommand(emergency = true).also { it.start() }
                    }
                }
                activeSequence?.execute()
            }

            override fun isFinished(): Boolean {
                if (isParking) return activeSequence?.isFinished() ?: true

                if (activeSequence?.isFinished() == true) {
                    activeSequence?.end(false)
                    if (config.parkTarget == ParkTarget.NONE) {
                        hooks.setStep("Autonomous Complete!", AutoActivityKind.IDLE)
                        return true
                    }
                    isParking = true
                    activeSequence = buildParkCommand(emergency = false).also { it.start() }
                    activeSequence?.execute()
                    return activeSequence?.isFinished() ?: false
                }
                return false
            }

            override fun end(interrupted: Boolean) {
                activeSequence?.end(interrupted)
                hooks.setIntakeStopped()
                hooks.stopFlywheelsAndServos()
            }
        }
    }
}
