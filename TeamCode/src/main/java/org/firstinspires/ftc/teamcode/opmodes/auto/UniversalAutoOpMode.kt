package org.firstinspires.ftc.teamcode.opmodes.auto

import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.paths.Path
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.NextCommand
import org.firstinspires.ftc.teamcode.nextftc.NextOpMode
import java.util.OptionalDouble

enum class AllianceColor { RED, BLUE }
enum class StartSide {
    AUDIENCE,
    FAR_SIDE;

    fun isGardenSideFor(alliance: AllianceColor): Boolean =
        (alliance == AllianceColor.RED && this == AUDIENCE) ||
            (alliance == AllianceColor.BLUE && this == FAR_SIDE)

    fun toFieldSideName(alliance: AllianceColor): String =
        if (isGardenSideFor(alliance)) "GARDEN SIDE" else "PARK SIDE"

    fun opposite(): StartSide = if (this == AUDIENCE) FAR_SIDE else AUDIENCE

    companion object {
        @JvmStatic
        fun gardenSideFor(alliance: AllianceColor): StartSide =
            if (alliance == AllianceColor.RED) AUDIENCE else FAR_SIDE

        @JvmStatic
        fun parkSideFor(alliance: AllianceColor): StartSide =
            if (alliance == AllianceColor.RED) FAR_SIDE else AUDIENCE

        @JvmStatic
        fun fromFieldSide(alliance: AllianceColor, isGardenSide: Boolean): StartSide =
            if (isGardenSide) gardenSideFor(alliance) else parkSideFor(alliance)
    }
}
enum class ShootPos { STRAIGHT, ANGLED }
enum class TraverseRoute { CORRIDOR, CENTER }
enum class PathMode { FASTEST, FORCE_CENTER, FORCE_CORRIDOR, PER_CYCLE }
enum class ParkTarget {
    NONE,
    BOTTOM_HALF,
    TOP_HALF;

    fun isParkWallHalfFor(alliance: AllianceColor): Boolean =
        (alliance == AllianceColor.RED && this == TOP_HALF) ||
            (alliance == AllianceColor.BLUE && this == BOTTOM_HALF)

    fun toFieldParkName(alliance: AllianceColor): String = when (this) {
        NONE -> "NONE"
        else -> if (isParkWallHalfFor(alliance)) "PARK WALL HALF" else "CENTER HALF"
    }

    fun toShortPlanLabel(alliance: AllianceColor): String = when (this) {
        NONE -> "No Park"
        else -> if (isParkWallHalfFor(alliance)) "Park WALL" else "Park CNTR"
    }

    fun mirrorAcrossAlliances(): ParkTarget = when (this) {
        NONE -> NONE
        TOP_HALF -> BOTTOM_HALF
        BOTTOM_HALF -> TOP_HALF
    }

    companion object {
        @JvmStatic
        fun parkWallHalfFor(alliance: AllianceColor): ParkTarget =
            if (alliance == AllianceColor.RED) TOP_HALF else BOTTOM_HALF

        @JvmStatic
        fun centerHalfFor(alliance: AllianceColor): ParkTarget =
            if (alliance == AllianceColor.RED) BOTTOM_HALF else TOP_HALF
    }
}
enum class AprilTagMode { REROUTE, WAIT_IN_PLACE, OFF }
enum class CycleWaitCondition { NONE, TIME_DELAY, APRIL_TAG_MOVED }
enum class PickupTarget {
    NONE,
    GARDEN,
    RED_PARK_SIDE,
    BLUE_GARDEN_SIDE,
    BLUE_PARK_SIDE,
    RED_GARDEN_SIDE;

    fun isAllowedFor(alliance: AllianceColor): Boolean = when (this) {
        NONE, GARDEN -> true
        BLUE_GARDEN_SIDE, BLUE_PARK_SIDE -> alliance == AllianceColor.BLUE
        RED_PARK_SIDE, RED_GARDEN_SIDE -> alliance == AllianceColor.RED
    }

    fun coerceToAlliance(alliance: AllianceColor): PickupTarget = when (this) {
        NONE, GARDEN -> this
        RED_PARK_SIDE -> if (alliance == AllianceColor.BLUE) BLUE_PARK_SIDE else RED_PARK_SIDE
        BLUE_PARK_SIDE -> if (alliance == AllianceColor.RED) RED_PARK_SIDE else BLUE_PARK_SIDE
        RED_GARDEN_SIDE -> if (alliance == AllianceColor.BLUE) BLUE_GARDEN_SIDE else RED_GARDEN_SIDE
        BLUE_GARDEN_SIDE -> if (alliance == AllianceColor.RED) RED_GARDEN_SIDE else BLUE_GARDEN_SIDE
    }

    fun nextForAlliance(alliance: AllianceColor): PickupTarget {
        val allowed = allowedFor(alliance)
        val coerced = coerceToAlliance(alliance)
        val idx = allowed.indexOf(coerced).coerceAtLeast(0)
        return allowed[(idx + 1) % allowed.size]
    }

    fun prevForAlliance(alliance: AllianceColor): PickupTarget {
        val allowed = allowedFor(alliance)
        val coerced = coerceToAlliance(alliance)
        val idx = allowed.indexOf(coerced).coerceAtLeast(0)
        return allowed[(idx - 1 + allowed.size) % allowed.size]
    }

    fun toMenuLabel(): String = when (this) {
        NONE -> "NONE"
        GARDEN -> "GARDEN"
        RED_GARDEN_SIDE, BLUE_GARDEN_SIDE -> "GARDEN FLOWER"
        RED_PARK_SIDE, BLUE_PARK_SIDE -> "PARK FLOWER"
    }

    fun toShortPlanLabel(): String = when (this) {
        NONE -> "None"
        GARDEN -> "Garden"
        RED_GARDEN_SIDE, BLUE_GARDEN_SIDE -> "Garden Flw"
        RED_PARK_SIDE, BLUE_PARK_SIDE -> "Park Flw"
    }

    companion object {
        @JvmStatic
        fun allowedFor(alliance: AllianceColor): List<PickupTarget> =
            if (alliance == AllianceColor.BLUE) {
                listOf(NONE, GARDEN, BLUE_GARDEN_SIDE, BLUE_PARK_SIDE)
            } else {
                listOf(NONE, GARDEN, RED_PARK_SIDE, RED_GARDEN_SIDE)
            }
    }
}

data class CycleConfig(
    var target: PickupTarget = PickupTarget.NONE,
    var route: TraverseRoute = TraverseRoute.CORRIDOR,
    var shootPos: ShootPos = ShootPos.STRAIGHT,
    var side: StartSide = StartSide.AUDIENCE,
    var requireTag: Boolean = false,
    var maxTagWaitMs: Long = 1000L,
    var waitCondition: CycleWaitCondition = CycleWaitCondition.NONE,
    var waitDelaySec: Double = 1.0,
    var maxMoveWaitSec: Double = 0.0
)

data class AutoConfig(
    var alliance: AllianceColor = AllianceColor.RED,
    var pathMode: PathMode = PathMode.FASTEST,
    var startSide: StartSide = StartSide.AUDIENCE, // Configures the initial start and C1 (RED GARDEN SIDE -> C1 tips Hive to FAR_SIDE)
    var startDelay: Int = 0,
    var c1Shoot: ShootPos = ShootPos.ANGLED,
    var cycle2: CycleConfig = CycleConfig(PickupTarget.GARDEN, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.FAR_SIDE),
    var cycle3: CycleConfig = CycleConfig(PickupTarget.NONE, TraverseRoute.CENTER, ShootPos.ANGLED, StartSide.FAR_SIDE),
    var cycle4: CycleConfig = CycleConfig(PickupTarget.NONE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.FAR_SIDE),
    var strictAprilTag: Boolean = true,
    var parkTarget: ParkTarget = ParkTarget.BOTTOM_HALF,
    var parkRoute: TraverseRoute = TraverseRoute.CORRIDOR,
    var aprilTagMode: AprilTagMode = if (strictAprilTag) AprilTagMode.REROUTE else AprilTagMode.OFF,
    var quickPriority: QuickPriority = QuickPriority.GARDEN_FIRST,
    var autoDetectStart: Boolean = true
) {
    init {
        strictAprilTag = (aprilTagMode != AprilTagMode.OFF)
    }

    fun describeRoute(cycleRoute: TraverseRoute): String = when (pathMode) {
        PathMode.FASTEST -> "FASTEST"
        PathMode.FORCE_CENTER -> "CENTER (Forced)"
        PathMode.FORCE_CORRIDOR -> "CORRIDOR (Forced)"
        PathMode.PER_CYCLE -> cycleRoute.name
    }

    /**
     * Switches [alliance] to [newAlliance] while preserving alliance-relative `GARDEN SIDE` /
     * `PARK SIDE` selections for start wall and all cycles, plus remapping alliance flowers.
     */
    fun switchAlliance(newAlliance: AllianceColor): Boolean {
        if (newAlliance == alliance) {
            return sanitizeForAlliance()
        }
        startSide = startSide.opposite()
        cycle2.side = cycle2.side.opposite()
        cycle3.side = cycle3.side.opposite()
        cycle4.side = cycle4.side.opposite()
        parkTarget = parkTarget.mirrorAcrossAlliances()
        alliance = newAlliance
        sanitizeForAlliance()
        return true
    }

    /**
     * Ensures [cycle2], [cycle3], and [cycle4] flower selections strictly belong to [alliance],
     * symmetrically mapping opposite-alliance flowers (`GARDEN_SIDE` <-> `GARDEN_SIDE`, `PARK_SIDE` <-> `PARK_SIDE`).
     */
    fun sanitizeForAlliance(): Boolean {
        strictAprilTag = (aprilTagMode != AprilTagMode.OFF)
        val c2 = cycle2.target.coerceToAlliance(alliance)
        val c3 = cycle3.target.coerceToAlliance(alliance)
        val c4 = cycle4.target.coerceToAlliance(alliance)
        val changed = c2 != cycle2.target || c3 != cycle3.target || c4 != cycle4.target
        cycle2.target = c2
        cycle3.target = c3
        cycle4.target = c4
        return changed
    }
}

@Autonomous(
    name = AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME,
    group = AutoTeleOpPreselector.COMPETITION_GROUP,
    preselectTeleOp = AutoTeleOpPreselector.RED_TELEOP_NAME
)
open class UniversalAutoOpMode @JvmOverloads constructor(
    private val lockedAlliance: AllianceColor? = null
) : NextOpMode() {

    companion object {
        @JvmField var ENABLE_AUTO_VISION_HEADING_TRIM = true
        @JvmField var ENABLE_AUTO_VISION_POSE_FUSION = true
        @JvmField var USE_REFINED_START_X_FROM_VISION = true
    }

    private val config = AutoConfigManager.loadConfig().apply {
        if (lockedAlliance != null) {
            switchAlliance(lockedAlliance)
        } else {
            sanitizeForAlliance()
        }
        quickPriority = AutoQuickMenu.detectPreset(this, quickPriority).priority
    }
    private var lastPreselectedTeleOp: String? = null
    private var autoStopTriggered = false

    private var menuMode = AutoMenuMode.QUICK
    private var menuIndex = 0
    private var numMenuItems = 6

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: com.pedropathing.revhub.drivetrains.Mecanum
    private lateinit var pedroAlgorithm: PedroAlgorithm
    private lateinit var follower: Follower
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem
    private lateinit var poseFusionHelper: PoseFusionHelper

    private var currentStep = "Configuring Auto"
    private var currentActivity = AutoActivityKind.IDLE
    private var autoPreSpinTargetVel = 0.0
    private var gardenSeatPowers: com.pedropathing.drivetrain.DrivePowers? = null
    private var lastPoseSampleX = Double.NaN
    private var lastPoseSampleY = Double.NaN
    private var lastHeadingSampleDeg = Double.NaN
    private var lastHeadingSampleNanos = 0L
    private var estimatedVelXInPerSec = 0.0
    private var estimatedVelYInPerSec = 0.0
    private var estimatedHeadingVelDegPerSec = 0.0
    private val autoGyroAimTracker = AprilTagAimOptimizer.GyroFusedAimTracker()
    private var latestFilteredAutoDistInches: Double? = null
    private var latestGyroFusedAutoAimErrDeg: Double? = null
    private var flightLogger: RobotFlightLogger? = null
    private var pendingAutoLogEvent = ""

    private var lastDpadUp = false
    private var lastDpadDown = false
    private var lastDpadLeft = false
    private var lastDpadRight = false
    private var lastA = false
    private var lastX = false
    private var lastB = false
    private var lastY = false
    private val startPoseLatch = AprilTagStartPoseDetector.StartPoseAutoLatch()
    private var manualAllianceOverrideInInit: AllianceColor? = null

    private val validTagIds: IntRange
        get() = if (config.alliance == AllianceColor.BLUE) 38..45 else 30..37

    private fun getStartPose(): Pose =
        AutoRoutePlanner.getStartPose(config.alliance, config.startSide, config.c1Shoot)

    private fun resolveEffectiveStartPose(): Pose {
        val latched = startPoseLatch.latchedDetection
        if (config.autoDetectStart &&
            USE_REFINED_START_X_FROM_VISION &&
            latched != null &&
            !latched.wrongAllianceWarning &&
            latched.alliance == config.alliance &&
            latched.startSide == config.startSide &&
            latched.shootPos == config.c1Shoot
        ) {
            return latched.refinedPose
        }
        return getStartPose()
    }

    private fun syncPreselectedTeleOpIfNeeded(): String {
        val targetTeleOp = AutoTeleOpPreselector.teleOpForAlliance(config.alliance)
        if (targetTeleOp != lastPreselectedTeleOp) {
            AutoTeleOpPreselector.syncPreselectedTeleOp(
                opModeName = AutoTeleOpPreselector.UNIVERSAL_AUTO_NAME,
                alliance = config.alliance,
                forceBroadcast = false
            )
            lastPreselectedTeleOp = targetTeleOp
        }
        return targetTeleOp
    }

    override fun onInit() {
        autoStopTriggered = false
        menuMode = AutoMenuMode.QUICK
        menuIndex = 0
        startPoseLatch.reset()
        manualAllianceOverrideInInit = null
        if (lockedAlliance != null) {
            config.switchAlliance(lockedAlliance)
        } else {
            if (config.sanitizeForAlliance()) {
                AutoConfigManager.saveConfig(config)
            }
            syncPreselectedTeleOpIfNeeded()
        }
        config.quickPriority = AutoQuickMenu.detectPreset(config, config.quickPriority).priority

        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
        robot.initIntakeAndLauncher(hardwareMap)
        robot.initLimelight(hardwareMap)

        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)
        intakeLauncher = IntakeLauncherSubsystem(robot)
        telemetrySubsystem = TelemetrySubsystem(telemetry)

        pedroMecanum = robot.createPedroMecanum(hardwareMap)
        val pinpointLocalizer = PinpointLocalizer(hardwareMap, PinpointConfig { c ->
            c.name.set(PedroConstants.PINPOINT_DEVICE_NAME)
            c.xPodDirection.set(PedroConstants.X_POD_DIRECTION)
            c.yPodDirection.set(PedroConstants.Y_POD_DIRECTION)
            c.xPodOffset.set(PedroConstants.X_POD_OFFSET_MM)
            c.yPodOffset.set(PedroConstants.Y_POD_OFFSET_MM)
            c.offsetUnits.set(DistanceUnit.MM)
            if (PedroConstants.USE_CUSTOM_TICKS_PER_INCH) {
                c.ticksPerUnit.set(OptionalDouble.of(PedroConstants.CUSTOM_TICKS_PER_INCH))
                c.encoderResolutionUnit.set(DistanceUnit.INCH)
            }
        })

        pedroAlgorithm = PedroAlgorithm().apply {
            speedScaleSupplier = {
                when {
                    !intakeLauncher.isScooperEngaged -> 1.0
                    currentActivity == AutoActivityKind.TRAVERSE -> 0.90
                    currentActivity == AutoActivityKind.SCOOP_RETRACT -> 0.85
                    else -> 0.72
                }
            }
        }

        follower = Follower(pinpointLocalizer, pedroMecanum, pedroAlgorithm)
        poseFusionHelper = PoseFusionHelper(follower, aimingSubsystem)

        follower.setPose(getStartPose())
        telemetry.addData("Status", "Initialized. Use Gamepad 1 to configure.")
        telemetry.update()
    }

    override fun onInitLoop() {
        aimingSubsystem.update(null)
        val gp = gamepad1

        // 'A' button toggles AprilTag Start-Position Auto-Detect ON <-> MANUAL during INIT
        if (gp.a && !lastA) {
            config.autoDetectStart = !config.autoDetectStart
            if (config.autoDetectStart) {
                startPoseLatch.reset()
                manualAllianceOverrideInInit = null
            }
            AutoConfigManager.saveConfig(config)
        }

        if (gp.y && !lastY) {
            menuMode = menuMode.toggle()
            menuIndex = 0
        }

        if (lockedAlliance != null) {
            config.switchAlliance(lockedAlliance)
        } else {
            if (gp.x && !lastX && config.alliance != AllianceColor.BLUE) {
                manualAllianceOverrideInInit = AllianceColor.BLUE
                startPoseLatch.reset()
                config.switchAlliance(AllianceColor.BLUE)
                AutoConfigManager.saveConfig(config)
            }
            if (gp.b && !lastB && config.alliance != AllianceColor.RED) {
                manualAllianceOverrideInInit = AllianceColor.RED
                startPoseLatch.reset()
                config.switchAlliance(AllianceColor.RED)
                AutoConfigManager.saveConfig(config)
            }
        }

        // Run AprilTag wall-slot detection across all 16 Hive fiducials (including TIPPED_DOWN faces)
        val effectiveLockedAlliance = lockedAlliance ?: manualAllianceOverrideInInit
        val rawHiveSamples = aimingSubsystem.getRawHiveFiducialSamples()
        val mt1Est = aimingSubsystem.getCachedVisionEstimate()
        val reliableTilt = if (mt1Est != null && mt1Est.isValid && mt1Est.tagCount >= 2 && mt1Est.ambiguity < 0.15) {
            mt1Est.hiveAngleDeg
        } else null
        val frameTs = aimingSubsystem.getCachedFrameTiming()?.first ?: Double.NaN
        val liveDetection = AprilTagStartPoseDetector.detectFromSamples(
            samples = rawHiveSamples,
            mount = LimelightAimingSubsystem.currentCameraMount(),
            lockedAlliance = effectiveLockedAlliance,
            tippedUpHeightInches = LimelightAimingSubsystem.TIPPED_UP_TAG_HEIGHT_INCHES,
            tippedDownHeightInches = LimelightAimingSubsystem.TIPPED_DOWN_TAG_HEIGHT_INCHES,
            mt1HiveAngleDeg = reliableTilt,
            useMeasuredXTrim = USE_REFINED_START_X_FROM_VISION
        )
        startPoseLatch.update(liveDetection, frameTs)

        val latchedStart = startPoseLatch.latchedDetection
        if (config.autoDetectStart && latchedStart != null && !latchedStart.wrongAllianceWarning) {
            if (AprilTagStartPoseDetector.applyDetectionToConfig(config, latchedStart, effectiveLockedAlliance)) {
                config.quickPriority = AutoQuickMenu.detectPreset(config, config.quickPriority).priority
                AutoConfigManager.saveConfig(config)
            }
        }

        val entries = AutoQuickMenu.buildEntries(
            config = config,
            lockedAlliance = lockedAlliance,
            menuMode = menuMode,
            preferredPriority = config.quickPriority,
            onManualStartOverride = {
                config.autoDetectStart = false
            },
            onPriorityChanged = { config.quickPriority = it }
        )

        numMenuItems = entries.size
        if (menuIndex >= numMenuItems) menuIndex = (numMenuItems - 1).coerceAtLeast(0)

        if (gp.dpad_up && !lastDpadUp) menuIndex = (menuIndex - 1 + numMenuItems) % numMenuItems
        if (gp.dpad_down && !lastDpadDown) menuIndex = (menuIndex + 1) % numMenuItems

        if (gp.dpad_right && !lastDpadRight) {
            val editedLabel = entries[menuIndex].label
            entries[menuIndex].onNext()
            if (editedLabel == "Alliance" && lockedAlliance == null) {
                manualAllianceOverrideInInit = config.alliance
                startPoseLatch.reset()
            }
            config.quickPriority = AutoQuickMenu.detectPreset(config, config.quickPriority).priority
            AutoConfigManager.saveConfig(config)
        }
        if (gp.dpad_left && !lastDpadLeft) {
            val editedLabel = entries[menuIndex].label
            entries[menuIndex].onPrev()
            if (editedLabel == "Alliance" && lockedAlliance == null) {
                manualAllianceOverrideInInit = config.alliance
                startPoseLatch.reset()
            }
            config.quickPriority = AutoQuickMenu.detectPreset(config, config.quickPriority).priority
            AutoConfigManager.saveConfig(config)
        }

        lastA = gp.a; lastX = gp.x; lastB = gp.b; lastY = gp.y
        lastDpadUp = gp.dpad_up; lastDpadDown = gp.dpad_down
        lastDpadLeft = gp.dpad_left; lastDpadRight = gp.dpad_right

        val startPose = resolveEffectiveStartPose()
        follower.setPose(startPose)

        val otherModeLabel = if (menuMode == AutoMenuMode.QUICK) "Advanced" else "Quick"
        val autoStartBadge = if (config.autoDetectStart) "AUTO" else "MANUAL"
        telemetry.addLine("=== ${config.alliance.name} AUTO [${menuMode.displayName}] (Y: $otherModeLabel | A: Start=$autoStartBadge) ===")
        telemetry.addLine("D-Pad Up/Down: Select | L/R: Change")

        entries.forEachIndexed { idx, entry ->
            val prefix = if (menuIndex == idx) " > " else "   "
            val suffix = if (menuIndex == idx) " < " else ""
            telemetry.addLine("$prefix${entry.label}: ${entry.value()}$suffix")
        }

        telemetry.addLine("--------------------------------")
        telemetry.addLine("Plan: ${AutoQuickMenu.formatPlanSummary(config)}")
        telemetry.addLine("Start: ${AutoQuickMenu.formatStartPosition(config)}")

        val activeLatched = startPoseLatch.latchedDetection
        val autoStartStatusLine = when {
            activeLatched != null && activeLatched.wrongAllianceWarning ->
                String.format(java.util.Locale.US, "*** WARN: ROBOT AT X=%.1f\" (OPPOSITE ALLIANCE WALL)! ***", activeLatched.measuredXInches)
            config.autoDetectStart && activeLatched != null && startPoseLatch.isLiveVisible ->
                "Auto-Start [LIVE ${activeLatched.tagCount} tags]: ${activeLatched.toAllianceRelativeLabel(config.alliance)}"
            config.autoDetectStart && activeLatched != null ->
                "Auto-Start [LATCHED - OCCLUDED]: ${activeLatched.toAllianceRelativeLabel(config.alliance)}"
            config.autoDetectStart ->
                "Auto-Start [SEARCHING TAGS -> Holding Saved Start]"
            activeLatched != null && (activeLatched.startSide != config.startSide || activeLatched.shootPos != config.c1Shoot) ->
                "Auto-Start [MANUAL | Camera sees ${activeLatched.toAllianceRelativeLabel(config.alliance)}]"
            else ->
                "Auto-Start [MANUAL - Press A to enable AprilTag Auto-Start]"
        }
        telemetry.addLine(autoStartStatusLine)

        val nextOpModeStr = if (lockedAlliance != null) {
            AutoTeleOpPreselector.teleOpForAlliance(lockedAlliance)
        } else {
            syncPreselectedTeleOpIfNeeded()
        }
        telemetry.addLine("Next TeleOp: $nextOpModeStr (Auto-Init)")

        val target = aimingSubsystem.getAnyElevationAprilTag(validTagIds, ignoreUpsideDown = true)
        if (target != null && target.isValid) {
            val hStr = target.avgTagHeightInches?.let { String.format(java.util.Locale.US, " | H: %.1f\"", it) } ?: ""
            telemetry.addData("Limelight", "Tag #${target.id} [%s] | Horiz: %.1f\"%s", target.hiveState.name, target.horizontalDistanceInches, hStr)
        } else {
            telemetry.addData("Limelight", "Searching for tags in range $validTagIds...")
        }

        telemetry.update()
    }

    override fun onStartCommand(): NextCommand {
        if (lockedAlliance != null) {
            config.switchAlliance(lockedAlliance)
        } else {
            AutoConfigManager.saveConfig(config)
        }
        val effectiveStartPose = resolveEffectiveStartPose()
        follower.setPose(effectiveStartPose)
        FieldPoseHandoff.record(
            effectiveStartPose.x(),
            effectiveStartPose.y(),
            Math.toDegrees(effectiveStartPose.heading()),
            config.alliance
        )
        AutoTeleOpPreselector.armTransitionOnStop(this, config.alliance)
        val startModeTag = if (config.autoDetectStart && startPoseLatch.latchedDetection != null) {
            "AUTO(${startPoseLatch.latchedDetection?.slotCode},X=${String.format(java.util.Locale.US, "%.1f", effectiveStartPose.x())})"
        } else {
            "MANUAL(X=${String.format(java.util.Locale.US, "%.1f", effectiveStartPose.x())})"
        }
        flightLogger?.close()
        flightLogger = RobotFlightLogger("Auto_${config.alliance.name}").also {
            it.log(
                RobotFlightLogger.LogRow(
                    phaseOrStep = "AUTO_START",
                    event = "START=$startModeTag | PLAN: ${AutoQuickMenu.formatPlanSummary(config)}"
                )
            )
        }

        val hooks = object : AutoExecutionHooks {
            override val follower: Follower get() = this@UniversalAutoOpMode.follower
            override val clockMs: () -> Long = System::currentTimeMillis
            override val robot: RobotHardware get() = this@UniversalAutoOpMode.robot

            override fun setStep(stepText: String, activity: AutoActivityKind, activeFlower: PickupTarget?) {
                if (stepText != currentStep) {
                    pendingAutoLogEvent = "STEP: $stepText"
                }
                if (activity == AutoActivityKind.AIM_AND_SHOOT && currentActivity != AutoActivityKind.AIM_AND_SHOOT) {
                    // Fresh shooting cycle: reset gyro-fused tracker so previous cycle's bearing never bleeds over
                    autoGyroAimTracker.reset()
                    latestGyroFusedAutoAimErrDeg = null
                }
                currentStep = stepText
                currentActivity = activity
            }

            override fun isAllianceTagVisible(sideHint: StartSide?): Boolean {
                return aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)?.isValid == true
            }

            override fun getAllianceTagSnapshot(): LimelightAimingSubsystem.AllianceTagSnapshot {
                return aimingSubsystem.captureAllianceTagSnapshot(validTagIds)
            }

            override fun getAllianceTagDistanceInches(): Double? {
                val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                return if (tag != null && tag.isValid && tag.horizontalDistanceInches > 0.0) {
                    latestFilteredAutoDistInches ?: tag.horizontalDistanceInches
                } else {
                    latestFilteredAutoDistInches
                }
            }

            override fun getAllianceTagHeightInches(): Double? {
                val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                return if (tag != null && tag.isValid) tag.avgTagHeightInches else null
            }

            override fun getAllianceAimErrorDegrees(): Double? {
                if (!ENABLE_AUTO_VISION_HEADING_TRIM) return null
                return latestGyroFusedAutoAimErrDeg
            }

            override fun getChassisAngularVelocityDegPerSec(): Double = estimatedHeadingVelDegPerSec

            override fun setIntakeForward() {
                intakeLauncher.runIntakeForward()
            }

            override fun setIntakeStopped() {
                intakeLauncher.stopIntake()
            }

            override fun setScooperDown() {
                intakeLauncher.setScooperDown()
            }

            override fun setScooperUp() {
                intakeLauncher.setScooperUp()
            }

            override fun preSpinFlywheels(targetVel: Double) {
                preSpinDualFlywheels(targetVel, targetVel)
            }

            override fun preSpinDualFlywheels(nectarTargetVel: Double, pollenTargetVel: Double) {
                autoPreSpinTargetVel = if (pollenTargetVel > 0.0) pollenTargetVel else nectarTargetVel
                robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
                robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
                intakeLauncher.driveSharedFlywheelVelocity(autoPreSpinTargetVel)
                intakeLauncher.recordExternalActuatorState(autoPreSpinTargetVel, intakeLauncher.intakePower, autoPreSpinTargetVel)
            }

            override fun stopFlywheelsAndServos() {
                autoPreSpinTargetVel = 0.0
                intakeLauncher.stopFlywheels()
                robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
                robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
                intakeLauncher.recordExternalActuatorState(0.0, intakeLauncher.intakePower, 0.0)
            }

            override fun onLaunchActuatorState(targetVel: Double, intakeOn: Boolean, servosOpen: Boolean) {
                val intakeCmd = if (intakeOn) -IntakeLauncherSubsystem.SHOOTING_INTAKE_POWER else 0.0
                intakeLauncher.recordExternalActuatorState(targetVel, intakeCmd)
            }

            override fun applyWallSeatDrive(fwd: Double, str: Double, turn: Double) {
                gardenSeatPowers = com.pedropathing.drivetrain.DrivePowers(fwd, str, turn)
            }

            override fun clearWallSeatDrive() {
                gardenSeatPowers = null
                pedroMecanum.stop()
            }

            override fun setPathPassThrough(enabled: Boolean) {
                pedroAlgorithm.passThrough = enabled
            }

            override fun setPathPassThroughMode(mode: PassThroughMode) {
                pedroAlgorithm.passThroughMode = mode
            }

            override fun onPathTimeout(stepDescription: String, path: Path) {
                currentStep = "WARN Timeout: $stepDescription"
            }
        }

        return UniversalAutoProgram.buildCommand(
            config = config,
            hooks = hooks,
            updateFollowerInline = false
        )
    }

    override fun onPreCommandLoop() {
        // Sample Pinpoint / Follower and Limelight ONCE per loop BEFORE activeCommand.execute()
        // so path & launch commands act on zero-lag current-tick pose and vision data!
        follower.update()
        aimingSubsystem.refresh()

        val pose = follower.pose()
        val nowNanos = System.nanoTime()
        val nowMs = System.currentTimeMillis()
        val headingDeg = Math.toDegrees(pose.heading())
        if (!lastHeadingSampleDeg.isNaN() && nowNanos > lastHeadingSampleNanos) {
            val dtSec = ((nowNanos - lastHeadingSampleNanos) / 1_000_000_000.0).coerceAtLeast(1e-4)
            if (dtSec <= 0.10) {
                val deltaDeg = AprilTagAimOptimizer.wrapDegrees(headingDeg - lastHeadingSampleDeg)
                val rawOmega = (deltaDeg / dtSec).coerceIn(-360.0, 360.0)
                val rawVx = ((pose.x() - lastPoseSampleX) / dtSec).coerceIn(-120.0, 120.0)
                val rawVy = ((pose.y() - lastPoseSampleY) / dtSec).coerceIn(-120.0, 120.0)
                estimatedHeadingVelDegPerSec = 0.5 * estimatedHeadingVelDegPerSec + 0.5 * rawOmega
                estimatedVelXInPerSec = 0.5 * estimatedVelXInPerSec + 0.5 * rawVx
                estimatedVelYInPerSec = 0.5 * estimatedVelYInPerSec + 0.5 * rawVy
            }
        }
        lastPoseSampleX = pose.x()
        lastPoseSampleY = pose.y()
        lastHeadingSampleDeg = headingDeg
        lastHeadingSampleNanos = nowNanos

        // Update 1D Pinpoint-velocity-filtered AprilTag horizontal distance & 100Hz gyro-fused auto-aim error
        val liveTag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        val isLiveValid = liveTag != null && liveTag.isValid
        latestFilteredAutoDistInches = aimingSubsystem.getFilteredHorizontalDistanceInches(
            liveTag = liveTag,
            odomHeadingDeg = headingDeg,
            odomVelXInPerSec = estimatedVelXInPerSec,
            odomVelYInPerSec = estimatedVelYInPerSec,
            nowMs = nowMs
        )
        val effectiveDist = latestFilteredAutoDistInches ?: liveTag?.horizontalDistanceInches?.takeIf { it > 0.0 }
        val aimOffsetDeg = DriverControls.computeAimOffsetDegrees(effectiveDist)

        latestGyroFusedAutoAimErrDeg = if (ENABLE_AUTO_VISION_HEADING_TRIM) {
            autoGyroAimTracker.update(
                nowMs = nowMs,
                odomHeadingDeg = headingDeg,
                odomHeadingVelDegPerSec = estimatedHeadingVelDegPerSec,
                visionTxDeg = liveTag?.txDegrees,
                visionValid = isLiveValid,
                aimOffsetDeg = aimOffsetDeg,
                visionTimestampMs = liveTag?.frameTimestampMs,
                visionLatencySec = liveTag?.totalLatencySec ?: 0.0,
                odomVelXInPerSec = estimatedVelXInPerSec,
                odomVelYInPerSec = estimatedVelYInPerSec,
                targetDistanceInches = effectiveDist,
                enableStrafeLead = true
            )
        } else {
            autoGyroAimTracker.reset()
            null
        }

        // Maintain single-encoder (Pollen) software velocity PIDF during autonomous pre-spin traverses
        if (autoPreSpinTargetVel > 0.0 && currentActivity != AutoActivityKind.AIM_AND_SHOOT) {
            intakeLauncher.driveSharedFlywheelVelocity(autoPreSpinTargetVel)
        }

        // Gently zero out accumulated wall-seating wheel-slip (X, Y) drift while stationary during AIM_AND_SHOOT
        if (ENABLE_AUTO_VISION_POSE_FUSION &&
            currentActivity == AutoActivityKind.AIM_AND_SHOOT &&
            !follower.isBusy()
        ) {
            poseFusionHelper.update(angularVelDegPerSec = estimatedHeadingVelDegPerSec)
        }
    }

    override fun onLoop() {
        gardenSeatPowers?.let { powers ->
            if (!follower.isBusy()) {
                pedroMecanum.drive(powers, false)
            }
        }
        val pose = follower.pose()
        FieldPoseHandoff.record(pose.x(), pose.y(), Math.toDegrees(pose.heading()), config.alliance)
        val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)

        // Single canonical encoder on the shared flywheel shaft (Pollen motor)
        val pollenVel = robot.pollenLauncher?.velocity ?: 0.0
        val nectarVel = pollenVel
        val rightServo = robot.nectarLauncherServo?.position ?: 0.0
        val leftServo = robot.pollenLauncherServo?.position ?: 0.0
        val servosOpenNow = kotlin.math.abs(rightServo - IntakeLauncherSubsystem.RIGHT_SERVO_LAUNCH_POSITION) < 0.08 ||
            kotlin.math.abs(leftServo - IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION) < 0.08
        val effectiveDist = latestFilteredAutoDistInches ?: tag?.horizontalDistanceInches?.takeIf { it > 0.0 }
        val aimOff = DriverControls.computeAimOffsetDegrees(effectiveDist)
        val aimErr = latestGyroFusedAutoAimErrDeg ?: if (tag != null && tag.isValid) tag.txDegrees - aimOff else null

        flightLogger?.log(
            RobotFlightLogger.LogRow(
                phaseOrStep = currentActivity.name,
                event = pendingAutoLogEvent,
                odomXIn = pose.x(),
                odomYIn = pose.y(),
                odomHeadingDeg = Math.toDegrees(pose.heading()),
                odomVxInPerSec = estimatedVelXInPerSec,
                odomVyInPerSec = estimatedVelYInPerSec,
                odomOmegaDegPerSec = estimatedHeadingVelDegPerSec,
                tag = tag,
                effectiveHorizDistIn = effectiveDist,
                aimOffsetDeg = aimOff,
                aimErrDeg = aimErr,
                isAimed = aimErr != null && kotlin.math.abs(aimErr) <= LaunchRoutineCommand.AUTO_AIM_LAUNCH_TOLERANCE_DEG,
                targetVelTicksPerSec = intakeLauncher.currentTargetVelocity,
                nectarVelTicksPerSec = nectarVel,
                pollenVelTicksPerSec = pollenVel,
                intakePower = intakeLauncher.intakePower,
                servosOpen = servosOpenNow
            )
        )
        pendingAutoLogEvent = ""

        telemetry.addData("Auto Step", currentStep)
        telemetry.addData("Activity", currentActivity.name)
        telemetrySubsystem.publishAutoData(
            "Cycle Auto [${config.alliance.name}]", currentStep, intakeLauncher,
            pose.x(), pose.y(), Math.toDegrees(pose.heading()), tag, tag != null && tag.isValid,
            nectarVel, pollenVel,
            rightServo, leftServo
        )

        // Hold servo PWM & brake mode throughout the 30.0s autonomous window, then self-stop
        // naturally if the Driver Station 30s timer was turned off so DS still queues TeleOp.
        if (!autoStopTriggered && !isCommandActive && runtime >= 30.05) {
            autoStopTriggered = true
            requestOpModeStop()
        }
    }

    override fun onStop() {
        if (::follower.isInitialized) {
            val finalPose = follower.pose()
            FieldPoseHandoff.record(
                finalPose.x(),
                finalPose.y(),
                Math.toDegrees(finalPose.heading()),
                config.alliance
            )
        }
        flightLogger?.log(RobotFlightLogger.LogRow(phaseOrStep = currentActivity.name, event = "OPMODE_STOP"))
        flightLogger?.close()
        flightLogger = null
    }
}
