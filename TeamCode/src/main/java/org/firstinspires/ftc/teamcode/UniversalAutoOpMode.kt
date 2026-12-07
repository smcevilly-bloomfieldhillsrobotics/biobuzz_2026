package org.firstinspires.ftc.teamcode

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
enum class StartSide { AUDIENCE, FAR_SIDE }
enum class ShootPos { STRAIGHT, ANGLED }
enum class TraverseRoute { CORRIDOR, CENTER }
enum class PathMode { FASTEST, FORCE_CENTER, FORCE_CORRIDOR, PER_CYCLE }
enum class ParkTarget { NONE, BOTTOM_HALF, TOP_HALF }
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
    var waitDelaySec: Double = 1.0
)

data class AutoConfig(
    var alliance: AllianceColor = AllianceColor.RED,
    var pathMode: PathMode = PathMode.FASTEST,
    var startSide: StartSide = StartSide.AUDIENCE, // Configures the initial start and C1
    var startDelay: Int = 0,
    var c1Shoot: ShootPos = ShootPos.ANGLED,
    var cycle2: CycleConfig = CycleConfig(PickupTarget.GARDEN, TraverseRoute.CORRIDOR, ShootPos.STRAIGHT, StartSide.AUDIENCE),
    var cycle3: CycleConfig = CycleConfig(PickupTarget.NONE, TraverseRoute.CENTER, ShootPos.STRAIGHT, StartSide.AUDIENCE),
    var cycle4: CycleConfig = CycleConfig(PickupTarget.NONE, TraverseRoute.CORRIDOR, ShootPos.ANGLED, StartSide.FAR_SIDE),
    var strictAprilTag: Boolean = true,
    var parkTarget: ParkTarget = ParkTarget.BOTTOM_HALF,
    var parkRoute: TraverseRoute = TraverseRoute.CORRIDOR,
    var aprilTagMode: AprilTagMode = if (strictAprilTag) AprilTagMode.REROUTE else AprilTagMode.OFF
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

    private val config = AutoConfigManager.loadConfig().apply {
        if (lockedAlliance != null) {
            alliance = lockedAlliance
        }
        sanitizeForAlliance()
    }
    private var lastPreselectedTeleOp: String? = null
    private var autoStopTriggered = false

    private var menuIndex = if (lockedAlliance != null) 1 else 0
    private var numMenuItems = 9

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: com.pedropathing.revhub.drivetrains.Mecanum
    private lateinit var pedroAlgorithm: PedroAlgorithm
    private lateinit var follower: Follower
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem

    private var currentStep = "Configuring Auto"
    private var currentActivity = AutoActivityKind.IDLE
    private var gardenSeatPowers: com.pedropathing.drivetrain.DrivePowers? = null

    private var lastDpadUp = false
    private var lastDpadDown = false
    private var lastDpadLeft = false
    private var lastDpadRight = false
    private var lastX = false
    private var lastB = false

    private val validTagIds: IntRange
        get() = if (config.alliance == AllianceColor.BLUE) 38..45 else 30..37

    private fun getStartPose(): Pose =
        AutoRoutePlanner.getStartPose(config.alliance, config.startSide, config.c1Shoot)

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
        if (lockedAlliance != null) {
            config.alliance = lockedAlliance
            config.sanitizeForAlliance()
        } else {
            if (config.sanitizeForAlliance()) {
                AutoConfigManager.saveConfig(config)
            }
            syncPreselectedTeleOpIfNeeded()
        }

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
            .withLogger { _ ->
                val pose = follower.pose()
                val packet = TelemetryPacket()
                packet.put("Step", currentStep)
                packet.put("Activity", currentActivity.name)
                val fieldOverlay = packet.fieldOverlay()
                fieldOverlay.setStroke(if (config.alliance == AllianceColor.BLUE) "#3B82F6" else "#EF4444")
                fieldOverlay.setStrokeWidth(2)
                val drawX = pose.x() - 72.0
                val drawY = 72.0 - pose.y()
                val drawHeading = pose.heading() - Math.PI / 2.0
                fieldOverlay.strokeCircle(drawX, drawY, 9.0)
                val length = 12.0
                fieldOverlay.strokeLine(
                    drawX,
                    drawY,
                    drawX + length * Math.cos(drawHeading),
                    drawY + length * Math.sin(drawHeading)
                )
                FtcDashboard.getInstance().sendTelemetryPacket(packet)
            }

        follower.setPose(getStartPose())
        telemetry.addData("Status", "Initialized. Use Gamepad 1 to configure.")
        telemetry.update()
    }

    private inline fun <reified T : Enum<T>> nextEnum(current: T): T {
        val vals = enumValues<T>()
        return vals[(current.ordinal + 1) % vals.size]
    }

    private inline fun <reified T : Enum<T>> prevEnum(current: T): T {
        val vals = enumValues<T>()
        return vals[(current.ordinal - 1 + vals.size) % vals.size]
    }

    override fun onInitLoop() {
        aimingSubsystem.update(null)
        val gp = gamepad1

        if (lockedAlliance != null) {
            config.alliance = lockedAlliance
            config.sanitizeForAlliance()
        } else {
            if (gp.x && !lastX && config.alliance != AllianceColor.BLUE) {
                config.alliance = AllianceColor.BLUE
                config.sanitizeForAlliance()
                AutoConfigManager.saveConfig(config)
            }
            if (gp.b && !lastB && config.alliance != AllianceColor.RED) {
                config.alliance = AllianceColor.RED
                config.sanitizeForAlliance()
                AutoConfigManager.saveConfig(config)
            }
        }

        val showC3 = config.cycle2.target != PickupTarget.NONE
        val showC4 = showC3 && config.cycle3.target != PickupTarget.NONE
        val showPerCycleRoutes = config.pathMode == PathMode.PER_CYCLE

        data class MenuEntry(
            val label: String,
            val value: () -> String,
            val onNext: () -> Unit,
            val onPrev: () -> Unit
        )

        val allianceLabel = if (lockedAlliance != null) "${config.alliance.name} (LOCKED)" else config.alliance.name
        val entries = buildList {
            add(MenuEntry(
                label = "Alliance",
                value = { allianceLabel },
                onNext = {
                    if (lockedAlliance == null) {
                        config.alliance = nextEnum(config.alliance)
                        config.sanitizeForAlliance()
                    }
                },
                onPrev = {
                    if (lockedAlliance == null) {
                        config.alliance = prevEnum(config.alliance)
                        config.sanitizeForAlliance()
                    }
                }
            ))
            add(MenuEntry("Path Mode", { config.pathMode.name },
                { config.pathMode = nextEnum(config.pathMode) },
                { config.pathMode = prevEnum(config.pathMode) }))
            add(MenuEntry("Start Side", { config.startSide.name },
                { config.startSide = nextEnum(config.startSide) },
                { config.startSide = prevEnum(config.startSide) }))
            add(MenuEntry("C1 Start Delay", { "${config.startDelay}s" },
                { config.startDelay = (config.startDelay + 1).coerceAtMost(15) },
                { config.startDelay = (config.startDelay - 1).coerceAtLeast(0) }))
            add(MenuEntry("C1 Shoot Pos", { config.c1Shoot.name },
                { config.c1Shoot = nextEnum(config.c1Shoot) },
                { config.c1Shoot = prevEnum(config.c1Shoot) }))
            add(MenuEntry("C2 Target", { config.cycle2.target.name },
                { config.cycle2.target = config.cycle2.target.nextForAlliance(config.alliance) },
                { config.cycle2.target = config.cycle2.target.prevForAlliance(config.alliance) }))
            if (config.cycle2.target != PickupTarget.NONE) {
                add(MenuEntry("C2 Start Cond", { config.cycle2.waitCondition.name },
                    { config.cycle2.waitCondition = nextEnum(config.cycle2.waitCondition) },
                    { config.cycle2.waitCondition = prevEnum(config.cycle2.waitCondition) }))
                if (config.cycle2.waitCondition == CycleWaitCondition.TIME_DELAY) {
                    add(MenuEntry("C2 Wait Delay", { String.format(java.util.Locale.US, "%.1fs", config.cycle2.waitDelaySec) },
                        { config.cycle2.waitDelaySec = (config.cycle2.waitDelaySec + 0.5).coerceAtMost(15.0) },
                        { config.cycle2.waitDelaySec = (config.cycle2.waitDelaySec - 0.5).coerceAtLeast(0.5) }))
                }
            }
            if (showPerCycleRoutes) {
                add(MenuEntry("C2 Route", { config.cycle2.route.name },
                    { config.cycle2.route = nextEnum(config.cycle2.route) },
                    { config.cycle2.route = prevEnum(config.cycle2.route) }))
            }
            add(MenuEntry("C2 Side", { config.cycle2.side.name },
                { config.cycle2.side = nextEnum(config.cycle2.side) },
                { config.cycle2.side = prevEnum(config.cycle2.side) }))
            add(MenuEntry("C2 Shoot Pos", { config.cycle2.shootPos.name },
                { config.cycle2.shootPos = nextEnum(config.cycle2.shootPos) },
                { config.cycle2.shootPos = prevEnum(config.cycle2.shootPos) }))
            if (showC3) {
                add(MenuEntry("C3 Target", { config.cycle3.target.name },
                    { config.cycle3.target = config.cycle3.target.nextForAlliance(config.alliance) },
                    { config.cycle3.target = config.cycle3.target.prevForAlliance(config.alliance) }))
                if (config.cycle3.target != PickupTarget.NONE) {
                    add(MenuEntry("C3 Start Cond", { config.cycle3.waitCondition.name },
                        { config.cycle3.waitCondition = nextEnum(config.cycle3.waitCondition) },
                        { config.cycle3.waitCondition = prevEnum(config.cycle3.waitCondition) }))
                    if (config.cycle3.waitCondition == CycleWaitCondition.TIME_DELAY) {
                        add(MenuEntry("C3 Wait Delay", { String.format(java.util.Locale.US, "%.1fs", config.cycle3.waitDelaySec) },
                            { config.cycle3.waitDelaySec = (config.cycle3.waitDelaySec + 0.5).coerceAtMost(15.0) },
                            { config.cycle3.waitDelaySec = (config.cycle3.waitDelaySec - 0.5).coerceAtLeast(0.5) }))
                    }
                }
                if (showPerCycleRoutes) {
                    add(MenuEntry("C3 Route", { config.cycle3.route.name },
                        { config.cycle3.route = nextEnum(config.cycle3.route) },
                        { config.cycle3.route = prevEnum(config.cycle3.route) }))
                }
                add(MenuEntry("C3 Side", { config.cycle3.side.name },
                    { config.cycle3.side = nextEnum(config.cycle3.side) },
                    { config.cycle3.side = prevEnum(config.cycle3.side) }))
                add(MenuEntry("C3 Shoot Pos", { config.cycle3.shootPos.name },
                    { config.cycle3.shootPos = nextEnum(config.cycle3.shootPos) },
                    { config.cycle3.shootPos = prevEnum(config.cycle3.shootPos) }))
            }
            if (showC4) {
                add(MenuEntry("C4 Target", { config.cycle4.target.name },
                    { config.cycle4.target = config.cycle4.target.nextForAlliance(config.alliance) },
                    { config.cycle4.target = config.cycle4.target.prevForAlliance(config.alliance) }))
                if (config.cycle4.target != PickupTarget.NONE) {
                    add(MenuEntry("C4 Start Cond", { config.cycle4.waitCondition.name },
                        { config.cycle4.waitCondition = nextEnum(config.cycle4.waitCondition) },
                        { config.cycle4.waitCondition = prevEnum(config.cycle4.waitCondition) }))
                    if (config.cycle4.waitCondition == CycleWaitCondition.TIME_DELAY) {
                        add(MenuEntry("C4 Wait Delay", { String.format(java.util.Locale.US, "%.1fs", config.cycle4.waitDelaySec) },
                            { config.cycle4.waitDelaySec = (config.cycle4.waitDelaySec + 0.5).coerceAtMost(15.0) },
                            { config.cycle4.waitDelaySec = (config.cycle4.waitDelaySec - 0.5).coerceAtLeast(0.5) }))
                    }
                }
                if (showPerCycleRoutes) {
                    add(MenuEntry("C4 Route", { config.cycle4.route.name },
                        { config.cycle4.route = nextEnum(config.cycle4.route) },
                        { config.cycle4.route = prevEnum(config.cycle4.route) }))
                }
                add(MenuEntry("C4 Side", { config.cycle4.side.name },
                    { config.cycle4.side = nextEnum(config.cycle4.side) },
                    { config.cycle4.side = prevEnum(config.cycle4.side) }))
                add(MenuEntry("C4 Shoot Pos", { config.cycle4.shootPos.name },
                    { config.cycle4.shootPos = nextEnum(config.cycle4.shootPos) },
                    { config.cycle4.shootPos = prevEnum(config.cycle4.shootPos) }))
            }
            add(MenuEntry("AprilTag Mode", { config.aprilTagMode.name },
                {
                    config.aprilTagMode = nextEnum(config.aprilTagMode)
                    config.strictAprilTag = (config.aprilTagMode != AprilTagMode.OFF)
                },
                {
                    config.aprilTagMode = prevEnum(config.aprilTagMode)
                    config.strictAprilTag = (config.aprilTagMode != AprilTagMode.OFF)
                }))
            add(MenuEntry("End Game Park", { config.parkTarget.name },
                { config.parkTarget = nextEnum(config.parkTarget) },
                { config.parkTarget = prevEnum(config.parkTarget) }))
            if (showPerCycleRoutes) {
                add(MenuEntry("End Game Route", { config.parkRoute.name },
                    { config.parkRoute = nextEnum(config.parkRoute) },
                    { config.parkRoute = prevEnum(config.parkRoute) }))
            }
        }

        numMenuItems = entries.size
        if (menuIndex >= numMenuItems) menuIndex = numMenuItems - 1

        if (gp.dpad_up && !lastDpadUp) menuIndex = (menuIndex - 1 + numMenuItems) % numMenuItems
        if (gp.dpad_down && !lastDpadDown) menuIndex = (menuIndex + 1) % numMenuItems

        if (gp.dpad_right && !lastDpadRight) {
            entries[menuIndex].onNext()
            AutoConfigManager.saveConfig(config)
        }
        if (gp.dpad_left && !lastDpadLeft) {
            entries[menuIndex].onPrev()
            AutoConfigManager.saveConfig(config)
        }

        lastX = gp.x; lastB = gp.b
        lastDpadUp = gp.dpad_up; lastDpadDown = gp.dpad_down
        lastDpadLeft = gp.dpad_left; lastDpadRight = gp.dpad_right

        val startPose = getStartPose()
        follower.setPose(startPose)

        telemetry.addLine("=== CYCLE AUTO CONFIGURATION ===")
        telemetry.addLine("D-Pad Up/Down to Select, L/R to Change")

        entries.forEachIndexed { idx, entry ->
            val prefix = if (menuIndex == idx) " > " else "   "
            val suffix = if (menuIndex == idx) " < " else ""
            telemetry.addLine("$prefix${entry.label}: ${entry.value()}$suffix")
        }

        telemetry.addLine("--------------------------------")

        val isBlue = config.alliance == AllianceColor.BLUE
        val isAud = config.startSide == StartSide.AUDIENCE

        val nextOpModeStr = if (lockedAlliance != null) {
            AutoTeleOpPreselector.teleOpForAlliance(lockedAlliance)
        } else {
            syncPreselectedTeleOpIfNeeded()
        }
        telemetry.addLine("Post-Auto TeleOp: $nextOpModeStr (Auto-Init)")

        val startTileStr = if (!isBlue) {
            if (isAud) {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 2, X=24\" Seam (32.75, 8.5, 90°)" else "Tile 3, X=48.25\" (57.0, 8.5, 90°)"
            } else {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 32, X=24\" Seam (32.75, 135.5, 270°)" else "Tile 33, X=72\" Seam (63.25, 135.5, 270°)"
            }
        } else {
            if (isAud) {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 5, X=120\" Seam (111.25, 8.5, 90°)" else "Tile 4, X=72\" Seam (80.75, 8.5, 90°)"
            } else {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 35, X=120\" Seam (111.25, 135.5, 270°)" else "Tile 34, X=95.75\" (87.0, 135.5, 270°)"
            }
        }
        telemetry.addLine("Start Position: $startTileStr")

        val target = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        if (target != null && target.isValid) {
            telemetry.addData("Limelight", "Tag #${target.id} | Dist: %.1f\"", target.distanceInches)
        } else {
            telemetry.addData("Limelight", "Searching for tags in range $validTagIds...")
        }

        telemetry.update()
    }

    override fun onStartCommand(): NextCommand {
        if (lockedAlliance != null) {
            config.alliance = lockedAlliance
            config.sanitizeForAlliance()
        } else {
            AutoConfigManager.saveConfig(config)
        }
        AutoTeleOpPreselector.armTransitionOnStop(this, config.alliance)

        val hooks = object : AutoExecutionHooks {
            override val follower: Follower get() = this@UniversalAutoOpMode.follower
            override val clockMs: () -> Long = System::currentTimeMillis
            override val robot: RobotHardware get() = this@UniversalAutoOpMode.robot

            override fun setStep(stepText: String, activity: AutoActivityKind, activeFlower: PickupTarget?) {
                currentStep = stepText
                currentActivity = activity
            }

            override fun isAllianceTagVisible(sideHint: StartSide?): Boolean {
                aimingSubsystem.refresh()
                return aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)?.isValid == true
            }

            override fun getAllianceTagSnapshot(): LimelightAimingSubsystem.AllianceTagSnapshot {
                aimingSubsystem.refresh()
                return aimingSubsystem.captureAllianceTagSnapshot(validTagIds)
            }

            override fun getAllianceTagDistanceInches(): Double? {
                aimingSubsystem.refresh()
                val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                return if (tag != null && tag.isValid && tag.distanceInches > 0.0) tag.distanceInches else null
            }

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
                robot.launcherMotor?.velocity = targetVel
                robot.pollenLauncher?.velocity = targetVel
                robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
                robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
            }

            override fun stopFlywheelsAndServos() {
                robot.launcherMotor?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
                robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
                robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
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

    override fun onLoop() {
        follower.update()
        gardenSeatPowers?.let { powers ->
            if (!follower.isBusy()) {
                pedroMecanum.drive(powers, false)
            }
        }
        aimingSubsystem.update(null)
        val pose = follower.pose()
        val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)

        telemetry.addData("Auto Step", currentStep)
        telemetry.addData("Activity", currentActivity.name)
        telemetrySubsystem.publishAutoData(
            "Cycle Auto [${config.alliance.name}]", currentStep, intakeLauncher,
            pose.x(), pose.y(), Math.toDegrees(pose.heading()), tag, tag != null && tag.isValid,
            robot.launcherMotor?.velocity ?: 0.0, robot.pollenLauncher?.velocity ?: 0.0,
            robot.nectarLauncherServo?.position ?: 0.0, robot.pollenLauncherServo?.position ?: 0.0
        )

        // Hold servo PWM & brake mode throughout the 30.0s autonomous window, then self-stop
        // naturally if the Driver Station 30s timer was turned off so DS still queues TeleOp.
        if (!autoStopTriggered && !isCommandActive && runtime >= 30.05) {
            autoStopTriggered = true
            requestOpModeStop()
        }
    }
}
