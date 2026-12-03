package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.*
import java.util.OptionalDouble
import com.pedropathing.api.Paths
import com.pedropathing.api.PoseFactory
import com.pedropathing.paths.Path
import com.qualcomm.robotcore.eventloop.opmode.OpMode

enum class AllianceColor { RED, BLUE }
enum class StartSide { AUDIENCE, FAR_SIDE }
enum class ShootPos { STRAIGHT, ANGLED }
enum class TraverseRoute { CORRIDOR, CENTER }
enum class ParkTarget { NONE, BOTTOM_HALF, TOP_HALF }
enum class PickupTarget { NONE, GARDEN, RED_PARK_SIDE, BLUE_GARDEN_SIDE, BLUE_PARK_SIDE, RED_GARDEN_SIDE }

data class CycleConfig(
    var target: PickupTarget = PickupTarget.NONE,
    var route: TraverseRoute = TraverseRoute.CORRIDOR,
    var shootPos: ShootPos = ShootPos.STRAIGHT,
    var side: StartSide = StartSide.AUDIENCE,
    var requireTag: Boolean = false,
    var maxTagWaitMs: Long = 2000L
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
)

// We omit the hardcoded 'preselectTeleOp' here because we will inject it dynamically in onInit based on config
@Autonomous(name = "Universal Configurable Auto", group = "Competition")
class UniversalAutoOpMode : NextOpMode() {

    // Initialize with loaded settings from the previous match/session!
    private val config = AutoConfigManager.loadConfig()
    private var menuIndex = 0
    private var numMenuItems = 9 // Dynamically updated based on C2/C3 Targets

    private var autoStartTimeMs = 0L

    private val robot = RobotHardware()
    private lateinit var follower: Follower
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem

    private var currentStep = "Configuring Auto"
    private val paths = PedroPaths()
    private val poseFactory = PoseFactory.degrees()

    private var lastDpadUp = false
    private var lastDpadDown = false
    private var lastDpadLeft = false
    private var lastDpadRight = false
    private var lastX = false
    private var lastB = false

    private val validTagIds: IntRange
        get() = if (config.alliance == AllianceColor.BLUE) 38..45 else 30..37

    private fun getStartPose(): Pose {
        val isBlue = config.alliance == AllianceColor.BLUE
        val isAud = config.startSide == StartSide.AUDIENCE
        return if (!isBlue) {
            if (isAud) poseFactory.of(if (config.c1Shoot == ShootPos.STRAIGHT) 57.0 else 32.75, 8.5, 90.0)
            else poseFactory.of(if (config.c1Shoot == ShootPos.STRAIGHT) 69.0 else 32.75, 135.5, 270.0)
        } else {
            if (isAud) poseFactory.of(if (config.c1Shoot == ShootPos.STRAIGHT) 75.0 else 111.25, 8.5, 90.0)
            else poseFactory.of(if (config.c1Shoot == ShootPos.STRAIGHT) 87.0 else 111.25, 135.5, 270.0)
        }
    }

    private fun getShootPose(shootType: ShootPos, targetSide: StartSide): Pose {
        val isBlue = config.alliance == AllianceColor.BLUE
        val isAud = targetSide == StartSide.AUDIENCE
        return if (!isBlue) {
            if (isAud) if (shootType == ShootPos.STRAIGHT) poseFactory.of(57.0, 14.0, 90.0) else poseFactory.of(32.75, 24.0, 55.5)
            else if (shootType == ShootPos.STRAIGHT) poseFactory.of(69.0, 130.0, 270.0) else poseFactory.of(32.75, 120.0, 304.5)
        } else {
            if (isAud) if (shootType == ShootPos.STRAIGHT) poseFactory.of(75.0, 14.0, 90.0) else poseFactory.of(111.25, 24.0, 124.5)
            else if (shootType == ShootPos.STRAIGHT) poseFactory.of(87.0, 130.0, 270.0) else poseFactory.of(111.25, 120.0, 235.5)
        }
    }

    private fun getRouteX(route: TraverseRoute): Double {
        val isBlue = config.alliance == AllianceColor.BLUE
        if (route == TraverseRoute.CENTER) return 72.0
        // Route through safe corridors maintaining > 6 inches of clearance from all obstacles:
        // Robot is 17.5" wide (8.75" half-width).
        // Flowers protrude ~5" from the outer walls (X=0 and X=144).
        // Metal Submersible Frames are at X=48 and X=96.
        // Red Corridor perfectly centered between Flower (X=5) and Metal Bar (X=48) -> 26.5
        // Blue Corridor perfectly centered between Flower (X=139) and Metal Bar (X=96) -> 117.5
        return if (!isBlue) 26.5 else 117.5
    }

    // Set the Next OpMode name string manually using reflection since we want dynamic runtime evaluation
    private fun preselectNextOpMode(opModeName: String) {
        try {
            // Check if standard FTC next op mode setter exists (only present in certain custom SDK forks)
            val field = OpMode::class.java.getDeclaredField("nextOpModeName")
            field.isAccessible = true
            field.set(this, opModeName)
        } catch (ignored: Exception) {
            // Silently ignore if the field doesn't exist to prevent cluttering the telemetry screen
            // Standard FTC SDK relies on the @Autonomous(preselectTeleOp = "...") annotation instead
        }
    }

    override fun onInit() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
        robot.initIntakeAndLauncher(hardwareMap)
        robot.initLimelight(hardwareMap)

        val pedroMecanum = robot.createPedroMecanum(hardwareMap)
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
            speedScaleSupplier = { if (intakeLauncher.isScooperEngaged) 0.5 else 1.0 }
        }

        follower = Follower(pinpointLocalizer, pedroMecanum, pedroAlgorithm)
            .withLogger { _ ->
                val pose = follower.pose()
                val packet = TelemetryPacket()
                packet.put("Step", currentStep)
                val fieldOverlay = packet.fieldOverlay()
                fieldOverlay.setStroke(if (config.alliance == AllianceColor.BLUE) "#3B82F6" else "#EF4444")
                fieldOverlay.setStrokeWidth(2)
                val drawX = pose.x() - 72.0
                val drawY = 72.0 - pose.y() 
                val drawHeading = pose.heading() - Math.PI / 2.0 
                fieldOverlay.strokeCircle(drawX, drawY, 9.0)
                val length = 12.0
                fieldOverlay.strokeLine(drawX, drawY, drawX + length * Math.cos(drawHeading), drawY + length * Math.sin(drawHeading))
                FtcDashboard.getInstance().sendTelemetryPacket(packet)
            }

        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)
        intakeLauncher = IntakeLauncherSubsystem(robot)
        telemetrySubsystem = TelemetrySubsystem(telemetry)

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

        // Quick toggles
        if (gp.x && !lastX) config.alliance = AllianceColor.BLUE
        if (gp.b && !lastB) config.alliance = AllianceColor.RED
        
        // Dynamic Menu Sizing
        val showC3 = config.cycle2.target != PickupTarget.NONE
        numMenuItems = if (showC3) 15 else 11

        // Menu Navigation
        if (gp.dpad_up && !lastDpadUp) menuIndex = (menuIndex - 1 + numMenuItems) % numMenuItems
        if (gp.dpad_down && !lastDpadDown) menuIndex = (menuIndex + 1) % numMenuItems

        // Menu Value Modification
        if (gp.dpad_right && !lastDpadRight) {
            when (menuIndex) {
                0 -> config.alliance = nextEnum(config.alliance)
                1 -> config.startSide = nextEnum(config.startSide)
                2 -> config.startDelay = (config.startDelay + 1).coerceAtMost(15)
                3 -> config.c1Shoot = nextEnum(config.c1Shoot)
                4 -> config.cycle2.target = nextEnum(config.cycle2.target)
                5 -> config.cycle2.route = nextEnum(config.cycle2.route)
                6 -> config.cycle2.side = nextEnum(config.cycle2.side)
                7 -> config.cycle2.shootPos = nextEnum(config.cycle2.shootPos)
                8 -> if (showC3) config.cycle3.target = nextEnum(config.cycle3.target) else config.strictAprilTag = !config.strictAprilTag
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
                0 -> config.alliance = prevEnum(config.alliance)
                1 -> config.startSide = prevEnum(config.startSide)
                2 -> config.startDelay = (config.startDelay - 1).coerceAtLeast(0)
                3 -> config.c1Shoot = prevEnum(config.c1Shoot)
                4 -> config.cycle2.target = prevEnum(config.cycle2.target)
                5 -> config.cycle2.route = prevEnum(config.cycle2.route)
                6 -> config.cycle2.side = prevEnum(config.cycle2.side)
                7 -> config.cycle2.shootPos = prevEnum(config.cycle2.shootPos)
                8 -> if (showC3) config.cycle3.target = prevEnum(config.cycle3.target) else config.strictAprilTag = !config.strictAprilTag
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

        p(0, "Alliance", config.alliance.name)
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
        
        // Show corresponding starting tile based on config
        val isBlue = config.alliance == AllianceColor.BLUE
        val isAud = config.startSide == StartSide.AUDIENCE
        
        // Dynamically configure the next TeleOp string
        val nextOpModeStr = if (isBlue) "BioBuzz Teleop - BLUE ALLIANCE" else "BioBuzz Teleop - RED ALLIANCE"
        preselectNextOpMode(nextOpModeStr)
        telemetry.addLine("Auto-Preselecting: $nextOpModeStr")
        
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

    private fun generatePathList(from: Pose, to: Pose, keepHeading: Boolean = false): List<Path> {
        val dist = Math.hypot(to.x() - from.x(), to.y() - from.y())
        if (dist < 0.1 && Math.abs(to.heading() - from.heading()) < 1e-3) {
            return emptyList()
        }
        
        return if (keepHeading || Math.abs(from.heading() - to.heading()) < 1e-3) {
            if (dist < 0.1) emptyList() else listOf(Paths.line(from, to).constant(from.heading()))
        } else {
            listOf(Paths.line(from, to).linear(from.heading(), to.heading()))
        }
    }

    private fun buildSafePaths(points: List<Pose>, targetHeadingsRad: List<Double>): List<Path> {
        val pathList = mutableListOf<Path>()
        if (points.isEmpty()) return pathList

        var lastP = points[0]
        var currentHeading = lastP.heading()
        
        for (i in 1 until points.size) {
            val p = points[i]
            val targetH = targetHeadingsRad[i]
            val dist = Math.hypot(p.x() - lastP.x(), p.y() - lastP.y())
            
            if (dist > 0.1) {
                if (Math.abs(currentHeading - targetH) < 1e-3) {
                    pathList.add(Paths.line(lastP, p).constant(currentHeading))
                } else {
                    pathList.add(Paths.line(lastP, p).linear(currentHeading, targetH))
                }
                lastP = p
                currentHeading = targetH
            } else {
                // Point is too close, skip the line segment but accumulate the intended heading
                currentHeading = targetH
            }
        }
        return pathList
    }

    private fun generateSegment(from: Pose, route: TraverseRoute, to: Pose): List<Path> {
        val rx = getRouteX(route)
        val startHeading = from.heading()
        val targetHeading = to.heading()
        
        // --- Dog-Leg Logic to clear Flower 1 & 3 during final strafe ---
        // We use Y=30 and Y=114 here as the absolutely safe crossing planes!
        // We also check for the Submersible Hive Frames (Y=48 to Y=96).
        // If we are navigating to/from Flower 2 (Y=94.8) or Flower 4 (Y=47), 
        // we must cross horizontally outside of the metal frame range (e.g. Y=100 or Y=44)
        
        fun getSafeY(y: Double): Double {
            if (y < 30.0) return 30.0
            if (y > 114.0) return 114.0
            // Metal Bar Avoidance: If Y is between 46 and 98 (buffer added for robot width)
            // we force the horizontal crossing to happen below or above the bars.
            if (y > 46.0 && y < 98.0) {
                // The metal bar extends from Y=48 to Y=96.
                // Our robot has a 17.5" width (8.75" half-width) and 17.0" length (8.5" half-length).
                // When we strafe at H=0 to reach Flower 2, if we cross at Y=100,
                // our bottom edge is 100 - 8.75 = 91.25, which CLIPS the top of the Y=96 bar!
                // To safely cross ABOVE the bar, Center Y must be > 96 + 8.75 (104.75). We'll use 106.0.
                // To safely cross BELOW the bar, Center Y must be < 48 - 8.75 (39.25). We'll use 38.0.
                return if (y > 72.0) 110.0 else 34.0
            }
            return y
        }

        val safeFromY = getSafeY(from.y())
        val safeTargetY = getSafeY(to.y())

        val points = mutableListOf<Pose>()
        val headings = mutableListOf<Double>()
        points.add(from)
        headings.add(from.heading())

        // 0a. Snap to Orthogonal Heading (0, 90, 180, 270) before ANY X/Y translation to prevent bounding box expansion
        val startHeadingDeg = Math.toDegrees(startHeading)
        val snappedDeg = Math.round(startHeadingDeg / 90.0) * 90.0
        val snappedRad = Math.toRadians(snappedDeg)
        if (Math.abs(startHeading - snappedRad) > 1e-3) {
            points.add(poseFactory.of(from.x(), from.y(), snappedDeg))
            headings.add(snappedRad)
        }

        // 0b. If starting at a dangerous depth, move vertically to safe depth first!
        points.add(poseFactory.of(from.x(), safeFromY, Math.toDegrees(snappedRad)))
        headings.add(snappedRad)
        
        // 1. Move horizontally to the safe route X coordinate
        points.add(poseFactory.of(rx, safeFromY, Math.toDegrees(snappedRad)))
        headings.add(snappedRad)
        
        // 2. Drive vertically along corridor to the SAFE target Y coordinate
        // Snap to target heading immediately while driving down the corridor!
        points.add(poseFactory.of(rx, safeTargetY, Math.toDegrees(targetHeading)))
        headings.add(targetHeading)

        // 3. Move horizontally from the corridor to the final target X coordinate 
        points.add(poseFactory.of(to.x(), safeTargetY, Math.toDegrees(targetHeading)))
        headings.add(targetHeading)
        
        // 4. Drop down vertically to the final tight Y coordinate (dog-leg) if it was protected
        points.add(poseFactory.of(to.x(), to.y(), Math.toDegrees(targetHeading)))
        headings.add(targetHeading)
        
        // 5. Final target pose with final target heading
        points.add(to)
        headings.add(targetHeading)
        
        return buildSafePaths(points, headings)
    }

    override fun onStartCommand(): NextCommand {
        val launchVel = IntakeLauncherSubsystem.TARGET_VELOCITY
        val routine = mutableListOf<NextCommand>()

        routine.add(instant { autoStartTimeMs = System.currentTimeMillis() })

        // 1. Start Delay
        if (config.startDelay > 0) {
            routine.add(instant { currentStep = "Waiting for start delay (${config.startDelay}s)..." })
            routine.add(delay(config.startDelay * 1000L))
        }

        // C1 (PRELOAD)
        val c1Start = getStartPose()
        var currentPose = getShootPose(config.c1Shoot, config.startSide)
        
        if (Math.abs(c1Start.x() - currentPose.x()) > 0.5 || Math.abs(c1Start.y() - currentPose.y()) > 0.5) {
            routine.add(instant { currentStep = "Moving from Start to C1 Shoot Pos..." })
            routine.addAll(generatePathList(c1Start, currentPose).map { followPath(follower, it) })
        }
        
        routine.add(LaunchRoutineCommand(
            robot = robot, durationMs = 4000L + if (config.strictAprilTag) config.cycle2.maxTagWaitMs else 0L, targetVelocity = launchVel, minVelocity = launchVel - 15.0,
            velocitySupplier = { IntakeLauncherSubsystem.TARGET_VELOCITY },
            tagValidator = if (config.strictAprilTag) {
                { aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)?.isValid == true }
            } else {
                { true }
            }, onStatusUpdate = { currentStep = it },
            onStart = { currentStep = "C1: Spinning up flywheels..." }
        ))

        // Process a generic cycle
        fun addCycle(cycleNum: Int, cycleConfig: CycleConfig) {
            if (cycleConfig.target == PickupTarget.NONE) return

            val tgtPose = if (cycleConfig.target == PickupTarget.GARDEN) {
                if (config.alliance == AllianceColor.BLUE) poseFactory.of(133.5, 133.5, 90.0)
                else poseFactory.of(10.5, 10.5, 270.0)
            } else {
                paths.getFlowerApproachPose(when (cycleConfig.target) {
                    PickupTarget.RED_PARK_SIDE -> 1
                    PickupTarget.BLUE_GARDEN_SIDE -> 2
                    PickupTarget.BLUE_PARK_SIDE -> 3
                    PickupTarget.RED_GARDEN_SIDE -> 4
                    else -> 1
                })
            }
            val nextShoot = getShootPose(cycleConfig.shootPos, cycleConfig.side)

            // Traverse to Target
            routine.add(instant { 
                currentStep = "C$cycleNum: Traversing via ${cycleConfig.route} to ${cycleConfig.target}..." 
                robot.launcherMotor?.velocity = 0.0
            })
            if (cycleConfig.target == PickupTarget.GARDEN) {
                val toGardenPaths = paths.shootToOriginCornerPaths(currentPose, cycleConfig.route)
                routine.addAll(toGardenPaths.map { followPath(follower, it) })
            } else {
                routine.addAll(generateSegment(currentPose, cycleConfig.route, tgtPose).map { followPath(follower, it) })
            }

            // Pickup Action
            if (cycleConfig.target == PickupTarget.GARDEN) {
                routine.add(instant {
                    currentStep = "C$cycleNum: Running intake in Garden..."
                    intakeLauncher.runIntakeForward()
                })
                routine.add(delay(3000L))
                routine.add(instant { intakeLauncher.stopIntake() })
            } else {
                val fnum = when (cycleConfig.target) {
                    PickupTarget.RED_PARK_SIDE -> 1
                    PickupTarget.BLUE_GARDEN_SIDE -> 2
                    PickupTarget.BLUE_PARK_SIDE -> 3
                    PickupTarget.RED_GARDEN_SIDE -> 4
                    else -> 1
                }
                val scoopPose = paths.getFlowerScoopPose(fnum)
                routine.add(instant { 
                    currentStep = "C$cycleNum: Lowering scooper..." 
                    intakeLauncher.setScooperDown()
                })
                routine.add(delay(500L))
                routine.add(instant { 
                    currentStep = "C$cycleNum: Intaking and pushing into flower..." 
                    intakeLauncher.runIntakeForward()
                })
                routine.addAll(generatePathList(tgtPose, scoopPose, keepHeading = true).map { followPath(follower, it) })
                routine.add(delay(2500L))
                
                // 1. Back away 12 inches while intake is STILL running (NO scoop movement yet, NO rotation)
                routine.add(instant { currentStep = "C$cycleNum: Reversing 12 inches with intake active..." })
                routine.addAll(generatePathList(scoopPose, tgtPose, keepHeading = true).map { followPath(follower, it) })
                
                // 2. Turn off intake and raise scoop fully before navigating back to shoot
                routine.add(instant { 
                    currentStep = "C$cycleNum: Raising scooper fully and turning..." 
                    intakeLauncher.setScooperUp()
                    intakeLauncher.stopIntake()
                })
            }

            // Return to Shoot
            routine.add(instant { currentStep = "C$cycleNum: Returning to Shoot Position..." })
            if (cycleConfig.target == PickupTarget.GARDEN) {
                val backPaths = paths.originCornerToShootPaths(nextShoot, cycleConfig.route)
                routine.addAll(backPaths.map { followPath(follower, it) })
            } else {
                // Ensure the robot is fully stopped from backing out before starting the large segment turn
                routine.add(delay(200L))
                routine.addAll(generateSegment(tgtPose, cycleConfig.route, nextShoot).map { followPath(follower, it) })
            }
            
            // Dynamic Launch Command with Custom Timeout & Tag Requirements
            // In Strict AprilTag Mode, wait up to cycleConfig.maxTagWaitMs. Otherwise, shoot blind instantly.
            val waitTimeoutMs = if (config.strictAprilTag) cycleConfig.maxTagWaitMs else 0L
            
            // We use a custom object that wraps the LaunchRoutineCommand so we can detect if it failed to find a tag.
            // If it failed AND requireTag is true, we immediately queue up the opposite side sequence!
            val launchCmd = LaunchRoutineCommand(
                robot = robot, 
                durationMs = 4000L + waitTimeoutMs, 
                targetVelocity = launchVel, 
                minVelocity = launchVel - 15.0,
                velocitySupplier = {
                    val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    if (tag != null && tag.isValid) IntakeLauncherSubsystem.getDistanceScaledVelocity(IntakeLauncherSubsystem.TARGET_VELOCITY, tag.distanceInches)
                    else IntakeLauncherSubsystem.TARGET_VELOCITY
                },
                tagValidator = if (config.strictAprilTag) {
                    { aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)?.isValid == true }
                } else null,
                onStatusUpdate = { currentStep = it },
                onStart = { currentStep = "C$cycleNum: Firing..." }
            )
            
            var recoverySequence: NextCommand? = null
            
            routine.add(object : NextCommand {
                override fun start() { launchCmd.start() }
                override fun execute() { 
                    if (recoverySequence != null) {
                        recoverySequence!!.execute()
                    } else {
                        launchCmd.execute() 
                    }
                }
                override fun isFinished(): Boolean {
                    if (recoverySequence != null) return recoverySequence!!.isFinished()
                    
                    // If launch finishes normally, check if we need to spawn recovery
                    if (launchCmd.isFinished()) {
                        if (!launchCmd.isLaunching && config.strictAprilTag) {
                            currentStep = "C$cycleNum: Tag not found! Re-routing to opposite side..."
                            
                            val oppositeSide = if (cycleConfig.side == StartSide.AUDIENCE) StartSide.FAR_SIDE else StartSide.AUDIENCE
                            val oppositeShoot = getShootPose(cycleConfig.shootPos, oppositeSide)
                            val oppositePathList = generateSegment(nextShoot, cycleConfig.route, oppositeShoot)
                            
                            recoverySequence = series(
                                *oppositePathList.map { followPath(follower, it) }.toTypedArray(),
                                instant { currentStep = "C$cycleNum: Opposite side reached. Re-attempting launch." },
                                LaunchRoutineCommand(
                                    robot = robot, 
                                    // 30000L duration ensures the wait timer for the tag will basically never expire, 
                                    // holding it in phase 0 checking for the tag over and over until the 26.5s park timeout kills it!
                                    durationMs = 30000L, 
                                    targetVelocity = launchVel, 
                                    minVelocity = launchVel - 15.0,
                                    velocitySupplier = {
                                        val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                                        if (tag != null && tag.isValid) IntakeLauncherSubsystem.getDistanceScaledVelocity(IntakeLauncherSubsystem.TARGET_VELOCITY, tag.distanceInches)
                                        else IntakeLauncherSubsystem.TARGET_VELOCITY
                                    },
                                    tagValidator = { aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)?.isValid == true }, 
                                    onStatusUpdate = { currentStep = "C$cycleNum (Recovery): $it" },
                                    onStart = { currentStep = "C$cycleNum (Recovery): Waiting for tag indefinitely..." }
                                )
                            )
                            val seq = recoverySequence
                            seq?.start()
                            return false // We are not finished, we must run the recovery!
                        }
                        return true
                    }
                    return false
                }
                override fun end(interrupted: Boolean) {
                    recoverySequence?.end(interrupted) ?: launchCmd.end(interrupted)
                }
            })
            currentPose = nextShoot
        }

        addCycle(2, config.cycle2)
        addCycle(3, config.cycle3)

        // Compile the routine but wrap it in an interruptible execution
        val executionSequence = series(*routine.toTypedArray())

        // Create a parent command that checks the 26.5s timeout constraint.
        // If the timeout is hit, it aborts the cycle sequence and forces the park routine.
        return object : NextCommand {
            private var activeSequence: NextCommand? = null
            private var isParking = false

            override fun start() {
                activeSequence = executionSequence
                activeSequence?.start()
            }

            override fun execute() {
                if (!isParking && autoStartTimeMs > 0 && (System.currentTimeMillis() - autoStartTimeMs) >= 26500L) {
                    // Time to park! Abort the current cycle sequence.
                    activeSequence?.end(true)
                    isParking = true

                    val parkRoutine = mutableListOf<NextCommand>()
                    parkRoutine.add(instant {
                        currentStep = "26.5s elapsed! Aborting cycle and forcing park..."
                        intakeLauncher.stopIntake()
                        robot.launcherMotor?.velocity = 0.0
                        robot.pollenLauncher?.velocity = 0.0
                        robot.leftLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
                        robot.rightLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
                        intakeLauncher.setScooperUp()
                    })

                    if (config.parkTarget != ParkTarget.NONE) {
                        val isBlue = config.alliance == AllianceColor.BLUE
                        val parkCurrentPose = follower.pose()
                        
                        val orthoPaths = paths.createOrthogonalParkPath(
                            parkCurrentPose, 
                            isBlue, 
                            useTopHalf = (config.parkTarget == ParkTarget.TOP_HALF)
                        )
                        parkRoutine.addAll(orthoPaths.map { followPath(follower, it) })
                        parkRoutine.add(instant { currentStep = "Autonomous Complete & Parked!" })
                    } else {
                        parkRoutine.add(instant { currentStep = "Autonomous Complete!" })
                    }

                    activeSequence = series(*parkRoutine.toTypedArray())
                    activeSequence?.start()
                }

                activeSequence?.execute()
            }

            override fun isFinished(): Boolean {
                if (isParking) return activeSequence?.isFinished() ?: true
                
                // If the normal sequence finishes completely before 26.5s
                if (activeSequence?.isFinished() == true) {
                    if (config.parkTarget == ParkTarget.NONE) return true
                    
                    // We finished early. Trigger parking gracefully right now.
                    isParking = true
                    val parkCurrentPose = follower.pose()
                    val parkRoutine = mutableListOf<NextCommand>()
                    parkRoutine.add(instant { 
                        currentStep = "Cycles complete! Parking gracefully..." 
                        robot.launcherMotor?.velocity = 0.0
                        robot.pollenLauncher?.velocity = 0.0
                    })
                    
                    val isBlue = config.alliance == AllianceColor.BLUE
                    val orthoPaths = paths.createOrthogonalParkPath(
                        parkCurrentPose, 
                        isBlue, 
                        useTopHalf = (config.parkTarget == ParkTarget.TOP_HALF)
                    )
                    parkRoutine.addAll(orthoPaths.map { followPath(follower, it) })
                    parkRoutine.add(instant { currentStep = "Autonomous Complete & Parked!" })
                    
                    activeSequence = series(*parkRoutine.toTypedArray())
                    activeSequence?.start()
                    return false // Keep running until the newly injected park sequence finishes
                }
                
                return false
            }

            override fun end(interrupted: Boolean) {
                activeSequence?.end(interrupted)
                intakeLauncher.stopIntake()
                robot.launcherMotor?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
            }
        }
    }

    override fun onLoop() {
        follower.update()
        aimingSubsystem.update(null)
        val pose = follower.pose()
        val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)

        telemetry.addData("Auto Step", currentStep)
        telemetrySubsystem.publishAutoData(
            "Cycle Auto [${config.alliance.name}]", currentStep, intakeLauncher,
            pose.x(), pose.y(), Math.toDegrees(pose.heading()), tag, tag != null && tag.isValid,
            robot.launcherMotor?.velocity ?: 0.0, robot.pollenLauncher?.velocity ?: 0.0,
            robot.nectarLauncherServo?.position ?: 0.0, robot.pollenLauncherServo?.position ?: 0.0
        )
    }
}
