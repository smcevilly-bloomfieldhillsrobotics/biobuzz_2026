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
enum class ParkTarget { NONE, BOTTOM_HALF, TOP_HALF }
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
    var maxTagWaitMs: Long = 1000L
)

data class AutoConfig(
    var alliance: AllianceColor = AllianceColor.RED,
    var startSide: StartSide = StartSide.AUDIENCE, // Configures the initial start and C1
    var startDelay: Int = 0,
    var c1Shoot: ShootPos = ShootPos.ANGLED,
    var cycle2: CycleConfig = CycleConfig(PickupTarget.GARDEN, TraverseRoute.CORRIDOR, ShootPos.STRAIGHT, StartSide.AUDIENCE),
    var cycle3: CycleConfig = CycleConfig(PickupTarget.NONE, TraverseRoute.CENTER, ShootPos.STRAIGHT, StartSide.AUDIENCE),
    var strictAprilTag: Boolean = true,
    var parkTarget: ParkTarget = ParkTarget.BOTTOM_HALF,
    var parkRoute: TraverseRoute = TraverseRoute.CORRIDOR
) {
    /**
     * Ensures [cycle2] and [cycle3] flower selections strictly belong to [alliance],
     * symmetrically mapping opposite-alliance flowers (`GARDEN_SIDE` <-> `GARDEN_SIDE`, `PARK_SIDE` <-> `PARK_SIDE`).
     */
    fun sanitizeForAlliance(): Boolean {
        val c2 = cycle2.target.coerceToAlliance(alliance)
        val c3 = cycle3.target.coerceToAlliance(alliance)
        val changed = c2 != cycle2.target || c3 != cycle3.target
        cycle2.target = c2
        cycle3.target = c3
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
    private var allianceAtInit: AllianceColor = config.alliance
    private var lastPreselectedTeleOp: String? = null
    private var autoStopTriggered = false

    private var menuIndex = if (lockedAlliance != null) 1 else 0
    private var numMenuItems = 9

    private val robot = RobotHardware()
    private lateinit var pedroMecanum: com.pedropathing.revhub.drivetrains.Mecanum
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
        }
        if (config.sanitizeForAlliance() || lockedAlliance != null) {
            AutoConfigManager.saveConfig(config)
        }
        allianceAtInit = config.alliance
        syncPreselectedTeleOpIfNeeded()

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

        val pedroAlgorithm = PedroAlgorithm().apply {
            speedScaleSupplier = {
                when {
                    !intakeLauncher.isScooperEngaged -> 1.0
                    currentActivity == AutoActivityKind.SCOOP_RETRACT -> 0.70
                    else -> 0.55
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
        numMenuItems = if (showC3) 15 else 11
        if (menuIndex >= numMenuItems) menuIndex = numMenuItems - 1

        if (gp.dpad_up && !lastDpadUp) menuIndex = (menuIndex - 1 + numMenuItems) % numMenuItems
        if (gp.dpad_down && !lastDpadDown) menuIndex = (menuIndex + 1) % numMenuItems

        if (gp.dpad_right && !lastDpadRight) {
            when (menuIndex) {
                0 -> if (lockedAlliance == null) {
                    config.alliance = nextEnum(config.alliance)
                    config.sanitizeForAlliance()
                }
                1 -> config.startSide = nextEnum(config.startSide)
                2 -> config.startDelay = (config.startDelay + 1).coerceAtMost(15)
                3 -> config.c1Shoot = nextEnum(config.c1Shoot)
                4 -> config.cycle2.target = config.cycle2.target.nextForAlliance(config.alliance)
                5 -> config.cycle2.route = nextEnum(config.cycle2.route)
                6 -> config.cycle2.side = nextEnum(config.cycle2.side)
                7 -> config.cycle2.shootPos = nextEnum(config.cycle2.shootPos)
                8 -> if (showC3) config.cycle3.target = config.cycle3.target.nextForAlliance(config.alliance) else config.strictAprilTag = !config.strictAprilTag
                9 -> if (showC3) config.cycle3.route = nextEnum(config.cycle3.route) else config.parkTarget = nextEnum(config.parkTarget)
                10 -> if (showC3) config.cycle3.side = nextEnum(config.cycle3.side) else config.parkRoute = nextEnum(config.parkRoute)
                11 -> if (showC3) config.cycle3.shootPos = nextEnum(config.cycle3.shootPos)
                12 -> if (showC3) config.strictAprilTag = !config.strictAprilTag
                13 -> if (showC3) config.parkTarget = nextEnum(config.parkTarget)
                14 -> if (showC3) config.parkRoute = nextEnum(config.parkRoute)
            }
            AutoConfigManager.saveConfig(config)
        }
        if (gp.dpad_left && !lastDpadLeft) {
            when (menuIndex) {
                0 -> if (lockedAlliance == null) {
                    config.alliance = prevEnum(config.alliance)
                    config.sanitizeForAlliance()
                }
                1 -> config.startSide = prevEnum(config.startSide)
                2 -> config.startDelay = (config.startDelay - 1).coerceAtLeast(0)
                3 -> config.c1Shoot = prevEnum(config.c1Shoot)
                4 -> config.cycle2.target = config.cycle2.target.prevForAlliance(config.alliance)
                5 -> config.cycle2.route = prevEnum(config.cycle2.route)
                6 -> config.cycle2.side = prevEnum(config.cycle2.side)
                7 -> config.cycle2.shootPos = prevEnum(config.cycle2.shootPos)
                8 -> if (showC3) config.cycle3.target = config.cycle3.target.prevForAlliance(config.alliance) else config.strictAprilTag = !config.strictAprilTag
                9 -> if (showC3) config.cycle3.route = prevEnum(config.cycle3.route) else config.parkTarget = prevEnum(config.parkTarget)
                10 -> if (showC3) config.cycle3.side = prevEnum(config.cycle3.side) else config.parkRoute = prevEnum(config.parkRoute)
                11 -> if (showC3) config.cycle3.shootPos = prevEnum(config.cycle3.shootPos)
                12 -> if (showC3) config.strictAprilTag = !config.strictAprilTag
                13 -> if (showC3) config.parkTarget = prevEnum(config.parkTarget)
                14 -> if (showC3) config.parkRoute = prevEnum(config.parkRoute)
            }
            AutoConfigManager.saveConfig(config)
        }

        lastX = gp.x; lastB = gp.b
        lastDpadUp = gp.dpad_up; lastDpadDown = gp.dpad_down
        lastDpadLeft = gp.dpad_left; lastDpadRight = gp.dpad_right

        follower.setPose(getStartPose())

        telemetry.addLine("=== CYCLE AUTO CONFIGURATION ===")
        telemetry.addLine("D-Pad Up/Down to Select, L/R to Change")

        fun p(idx: Int, label: String, value: String) {
            val prefix = if (menuIndex == idx) " > " else "   "
            val suffix = if (menuIndex == idx) " < " else ""
            telemetry.addLine("$prefix$label: $value$suffix")
        }

        val allianceLabel = if (lockedAlliance != null) "${config.alliance.name} (LOCKED)" else config.alliance.name
        p(0, "Alliance", allianceLabel)
        p(1, "Start Side", config.startSide.name)
        p(2, "C1 Start Delay", "${config.startDelay}s")
        p(3, "C1 Shoot Pos", config.c1Shoot.name)
        p(4, "C2 Target", config.cycle2.target.name)
        p(5, "C2 Route", config.cycle2.route.name)
        p(6, "C2 Side", config.cycle2.side.name)
        p(7, "C2 Shoot Pos", config.cycle2.shootPos.name)
        if (showC3) {
            p(8, "C3 Target", config.cycle3.target.name)
            p(9, "C3 Route", config.cycle3.route.name)
            p(10, "C3 Side", config.cycle3.side.name)
            p(11, "C3 Shoot Pos", config.cycle3.shootPos.name)
            p(12, "Strict AprilTag", if (config.strictAprilTag) "ON" else "OFF")
            p(13, "End Game Park", config.parkTarget.name)
            p(14, "End Game Route", config.parkRoute.name)
        } else {
            p(8, "Strict AprilTag", if (config.strictAprilTag) "ON" else "OFF")
            p(9, "End Game Park", config.parkTarget.name)
            p(10, "End Game Route", config.parkRoute.name)
        }

        telemetry.addLine("--------------------------------")

        val isBlue = config.alliance == AllianceColor.BLUE
        val isAud = config.startSide == StartSide.AUDIENCE

        val nextOpModeStr = syncPreselectedTeleOpIfNeeded()
        telemetry.addLine("Auto-Preselecting: $nextOpModeStr")
        if (lockedAlliance == null && config.alliance != allianceAtInit) {
            telemetry.addLine("NOTE: Alliance changed -> Re-select Auto on DS to refresh TeleOp queue")
        }

        val startTileStr = if (!isBlue) {
            if (isAud) {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 1 (Angled)" else "Tile 3 (Straight)"
            } else {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 31 (Angled)" else "Tile 33 (Straight)"
            }
        } else {
            if (isAud) {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 6 (Angled)" else "Tile 4 (Straight)"
            } else {
                if (config.c1Shoot == ShootPos.ANGLED) "Tile 36 (Angled)" else "Tile 34 (Straight)"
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
        val hooks = object : AutoExecutionHooks {
            override val follower: Follower get() = this@UniversalAutoOpMode.follower
            override val clockMs: () -> Long = System::currentTimeMillis
            override val robot: RobotHardware get() = this@UniversalAutoOpMode.robot

            override fun setStep(stepText: String, activity: AutoActivityKind, activeFlower: PickupTarget?) {
                currentStep = stepText
                currentActivity = activity
            }

            override fun isAllianceTagVisible(sideHint: StartSide?): Boolean {
                return aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)?.isValid == true
            }

            override fun getAllianceTagDistanceInches(): Double? {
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
