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

/**
 * Universal Configurable Autonomous OpMode.
 * Uses Gamepad 1 during the INIT phase to dynamically configure the auto routine.
 */
@Autonomous(name = "Universal Configurable Auto", group = "Competition", preselectTeleOp = "BioBuzz Mecanum Teleop (Pedro)")
class UniversalAutoOpMode : NextOpMode() {

    enum class StartPosition { RED_GARDEN, ANGLED_45, BLUE_GARDEN }
    enum class AllianceColor { RED, BLUE }
    enum class ParkTileSection { BOTTOM_HALF, TOP_HALF }
    enum class PickupTarget { NONE, GARDEN, FLOWER }

    data class AutoConfiguration(
        var alliance: AllianceColor = AllianceColor.RED,
        var startPosition: StartPosition = StartPosition.RED_GARDEN,
        var parkOnly: Boolean = false,
        var pickupTarget: PickupTarget = PickupTarget.NONE,
        var selectedFlower: Int = 1, // 1 to 4 (1=Top, increment clockwise)
        var parkTileSection: ParkTileSection = ParkTileSection.BOTTOM_HALF,
        var startDelaySeconds: Int = 0
    )

    private val config = AutoConfiguration()

    private val robot = RobotHardware()
    private lateinit var follower: Follower
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem

    private var currentStep = "Configuring Universal Auto"
    private val paths = PedroPaths()

    // Gamepad debouncing state
    private var lastDpadLeft = false
    private var lastDpadRight = false
    private var lastDpadUp = false
    private var lastDpadDown = false
    private var lastLeftBumper = false
    private var lastRightBumper = false
    private var lastStartBtn = false
    private var lastX = false
    private var lastB = false
    private var lastY = false
    private var lastA = false

    private val validTagIds: IntRange
        get() = if (config.alliance == AllianceColor.BLUE) 38..45 else 30..37

    private val currentStartPose: Pose
        get() = if (config.alliance == AllianceColor.BLUE) {
            when (config.startPosition) {
                StartPosition.RED_GARDEN -> paths.blueAprilTagStartPose
                StartPosition.ANGLED_45 -> paths.blueAltStartPose
                StartPosition.BLUE_GARDEN -> paths.blueAprilTagFinalPose
            }
        } else {
            when (config.startPosition) {
                StartPosition.RED_GARDEN -> paths.aprilTagStartPose
                StartPosition.ANGLED_45 -> paths.altStartPose
                StartPosition.BLUE_GARDEN -> paths.redTopStdStartPose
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

        follower = Follower(pinpointLocalizer, pedroMecanum, PedroAlgorithm())
            .withLogger { _ ->
                val pose = follower.pose()
                val packet = TelemetryPacket()
                packet.put("Step", currentStep)
                packet.put("X", pose.x())
                packet.put("Y", pose.y())
                packet.put("Heading (deg)", Math.toDegrees(pose.heading()))
                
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

        telemetry.addData("Status", "Initialization complete. Awaiting configuration.")
        telemetry.update()
    }

    override fun onInitLoop() {
        aimingSubsystem.update(null)

        // Read Gamepad inputs with debouncing
        val gp = gamepad1
        
        if (gp.x && !lastX) config.alliance = AllianceColor.BLUE
        if (gp.b && !lastB) config.alliance = AllianceColor.RED
        
        if (gp.dpad_right && !lastDpadRight) {
            config.startPosition = when (config.startPosition) {
                StartPosition.RED_GARDEN -> StartPosition.ANGLED_45
                StartPosition.ANGLED_45 -> StartPosition.BLUE_GARDEN
                StartPosition.BLUE_GARDEN -> StartPosition.RED_GARDEN
            }
        }
        if (gp.dpad_left && !lastDpadLeft) {
            config.startPosition = when (config.startPosition) {
                StartPosition.RED_GARDEN -> StartPosition.BLUE_GARDEN
                StartPosition.ANGLED_45 -> StartPosition.RED_GARDEN
                StartPosition.BLUE_GARDEN -> StartPosition.ANGLED_45
            }
        }
        
        if (gp.y && !lastY) config.parkOnly = !config.parkOnly

        // Button A toggles Pickup Target: NONE -> GARDEN -> FLOWER -> NONE
        if (gp.a && !lastA) {
            config.pickupTarget = when (config.pickupTarget) {
                PickupTarget.NONE -> PickupTarget.GARDEN
                PickupTarget.GARDEN -> PickupTarget.FLOWER
                PickupTarget.FLOWER -> PickupTarget.NONE
            }
        }

        // When FLOWER is selected, Guide/Back (or D-Pad Left/Right with A, or X/B) cycles Flower 1..4
        // Let's allow cycling selected flower using Gamepad 1 Left/Right Trigger or X (when not toggling alliance)
        // Or cleaner: D-Pad Up/Down when Holding 'A' / using Start button to cycle flower 1..4
        val startBtn = gp.start
        if (startBtn && !lastStartBtn) {
            config.selectedFlower = if (config.selectedFlower >= 4) 1 else config.selectedFlower + 1
        }
        
        // Toggle Park Entry: TOP_HALF vs BOTTOM_HALF using Bumpers
        val lb = gp.left_bumper
        val rb = gp.right_bumper
        if ((lb && !lastLeftBumper) || (rb && !lastRightBumper)) {
            config.parkTileSection = if (config.parkTileSection == ParkTileSection.BOTTOM_HALF) {
                ParkTileSection.TOP_HALF
            } else {
                ParkTileSection.BOTTOM_HALF
            }
        }
        
        if (gp.dpad_up && !lastDpadUp) config.startDelaySeconds = (config.startDelaySeconds + 1).coerceAtMost(15)
        if (gp.dpad_down && !lastDpadDown) config.startDelaySeconds = (config.startDelaySeconds - 1).coerceAtLeast(0)

        // Save last state
        lastX = gp.x; lastB = gp.b; lastY = gp.y; lastA = gp.a; lastStartBtn = startBtn
        lastLeftBumper = lb; lastRightBumper = rb
        lastDpadLeft = gp.dpad_left; lastDpadRight = gp.dpad_right
        lastDpadUp = gp.dpad_up; lastDpadDown = gp.dpad_down

        // Force robot pose continuously in init so Dashboard shows starting position
        val sp = currentStartPose
        follower.setPose(sp)

        telemetry.addLine("=== UNIVERSAL AUTO CONFIGURATION ===")
        telemetry.addLine("Use Gamepad 1 to customize routine:")
        telemetry.addData("ALLIANCE (X=Blue, B=Red)", config.alliance.name)
        telemetry.addData("START POS (D-Pad L/R)", config.startPosition.name)
        telemetry.addData("PARK ONLY (Y to toggle)", if (config.parkOnly) "YES" else "NO")
        telemetry.addData("PICKUP (A to toggle)", config.pickupTarget.name)
        if (config.pickupTarget == PickupTarget.FLOWER) {
            val flowerDesc = when (config.selectedFlower) {
                1 -> "Flower #1 (Top Wall)"
                2 -> "Flower #2 (Right Wall)"
                3 -> "Flower #3 (Bottom Wall)"
                4 -> "Flower #4 (Left Wall)"
                else -> "Flower #${config.selectedFlower}"
            }
            telemetry.addData("SELECTED FLOWER (Start to cycle)", flowerDesc)
        }
        telemetry.addData("PARK ENTRY (LB/RB toggle)", config.parkTileSection.name)
        telemetry.addData("START DELAY (D-Pad U/D)", "${config.startDelaySeconds} seconds")
        
        telemetry.addLine()
        telemetry.addData("Calculated Start Pose", "(%.2f, %.2f, %.1f°)", sp.x(), sp.y(), Math.toDegrees(sp.heading()))
        
        val target = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        if (target != null && target.isValid) {
            telemetry.addData("AprilTag Preview", "Tag #${target.id} | Dist: %.1f\" | Offset: %.1f°", target.distanceInches, target.txDegrees)
        } else {
            telemetry.addData("AprilTag Preview", "Searching for alliance tags in range $validTagIds...")
        }
        
        telemetry.update()
    }

    override fun onStartCommand(): NextCommand {
        val isBlue = config.alliance == AllianceColor.BLUE
        val isOppositeStart = config.startPosition == StartPosition.BLUE_GARDEN
        val is45Start = config.startPosition == StartPosition.ANGLED_45
        val shootPose = if (isBlue) {
            if (isOppositeStart) paths.blueOppositeShootPose else paths.blueAprilTagStartPose
        } else {
            if (isOppositeStart) paths.redOppositeShootPose else paths.aprilTagStartPose
        }
        val oppositeShootPose = if (isBlue) {
            if (isOppositeStart) paths.blueAprilTagStartPose else paths.blueOppositeShootPose
        } else {
            if (isOppositeStart) paths.aprilTagStartPose else paths.redOppositeShootPose
        }
        
        val toOriginPaths = paths.shootToOriginCornerPaths(shootPose).map { followPath(follower, it) }
        val backToShootPaths = paths.originCornerToShootPaths(shootPose).map { followPath(follower, it) }
        val parkPaths = paths.createOrthogonalParkPath(
            fromPose = if (config.pickupTarget != PickupTarget.NONE) oppositeShootPose else shootPose,
            isBlueAlliance = isBlue,
            isOppositeAuto = isOppositeStart,
            useTopHalf = (config.parkTileSection == ParkTileSection.TOP_HALF)
        ).map { followPath(follower, it) }

        val launchVel = IntakeLauncherSubsystem.TARGET_VELOCITY

        val routine = mutableListOf<NextCommand>()

        // 1. Optional Start Delay
        if (config.startDelaySeconds > 0) {
            routine.add(instant { currentStep = "Waiting for start delay (${config.startDelaySeconds}s)..." })
            routine.add(delay(config.startDelaySeconds * 1000L))
        }

        // 2. Immediate Park-Only Abort
        if (config.parkOnly) {
            routine.add(instant { currentStep = "Park Only Mode: Executing parking sequences..." })
            routine.addAll(parkPaths)
            routine.add(instant { currentStep = "Autonomous Complete & Parked!" })
            return series(*routine.toTypedArray())
        }

        // 3. Pre-Alignment for 45 Degree Starts
        if (is45Start) {
            routine.add(instant { currentStep = "Aligning from 45-degree off wall..." })
            routine.addAll((if (isBlue) paths.blueAltInitialAlignPaths() else paths.redAltInitialAlignPaths()).map { followPath(follower, it) })
            val bypassPaths = if (isBlue) paths.blueAltToOppositePaths() else paths.redAltToOppositePaths()
            routine.addAll(bypassPaths.map { followPath(follower, it) })
            routine.add(instant { currentStep = "Alignment complete, ready to shoot." })
        }
        
        // 4. Pre-Alignment for Opposite Starts (Bypass Flower)
        if (isOppositeStart) {
            routine.add(instant { currentStep = "Bypassing flower: driving 7\" forward..." })
            val bypassPaths = if (isBlue) paths.blueOppositeBypassPaths() else paths.redOppositeBypassPaths()
            routine.addAll(bypassPaths.map { followPath(follower, it) })
        }

        // 5. Initial Launch Sequence (Standard or after alignment)
        routine.add(instant { currentStep = "1st Launch @ ${launchVel.toInt()} RPM..." })
        routine.add(LaunchRoutineCommand(
            robot = robot,
            durationMs = 4000L,
            targetVelocity = launchVel,
            minVelocity = launchVel - 15.0,
            velocitySupplier = { IntakeLauncherSubsystem.TARGET_VELOCITY },
            tagValidator = { true },
            onStatusUpdate = { currentStep = it },
            onStart = { currentStep = "Spinning up flywheels for 1st launch..." }
        ))

        // 6. Optional Pickup Cycle (Garden or Flower)
        if (config.pickupTarget == PickupTarget.GARDEN) {
            routine.add(instant {
                currentStep = "Driving through Tile 7 to origin corner..."
                robot.launcherMotor?.velocity = 0.0
                robot.intake?.power = 0.0
                robot.intake2?.power = 0.0
            })
            routine.addAll(toOriginPaths)
            
            routine.add(instant {
                currentStep = "At corner: running intake to collect pollen..."
                robot.intake?.power = 1.0
                robot.intake2?.power = -1.0
            })
            routine.add(delay(2000L))
            routine.add(instant {
                currentStep = "Intake complete! Returning to opposite shoot position..."
                robot.intake?.power = 0.0
                robot.intake2?.power = 0.0
            })
            
            routine.addAll(backToShootPaths)
            
            routine.add(instant {
                val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                if (tag != null && tag.isValid) {
                    currentStep = "Back at shoot position! Tag #${tag.id} confirmed. Launching 2nd load..."
                } else {
                    currentStep = "Back at shoot position! Checking AprilTag for 2nd load..."
                }
            })
            routine.add(LaunchRoutineCommand(
                robot = robot,
                durationMs = 4000L,
                targetVelocity = launchVel,
                minVelocity = launchVel - 15.0,
                velocitySupplier = {
                    val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    if (tag != null && tag.isValid) {
                        IntakeLauncherSubsystem.getDistanceScaledVelocity(IntakeLauncherSubsystem.TARGET_VELOCITY, tag.distanceInches)
                    } else {
                        IntakeLauncherSubsystem.TARGET_VELOCITY
                    }
                },
                tagValidator = {
                    val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    tag != null && tag.isValid
                },
                onStatusUpdate = { currentStep = it },
                onStart = { currentStep = "Spinning up flywheels & verifying AprilTag for 2nd launch..." }
            ))
        } else if (config.pickupTarget == PickupTarget.FLOWER) {
            val flowerNum = config.selectedFlower
            val toApproachPaths = paths.shootToFlowerApproachPaths(shootPose, flowerNum).map { followPath(follower, it) }
            val approachToScoopPath = followPath(follower, paths.flowerApproachToScoopPath(flowerNum))
            val scoopToReversePath = followPath(follower, paths.flowerScoopToReversePath(flowerNum))
            val returnToOppositeShootPaths = paths.flowerApproachToOppositeShootPaths(flowerNum, oppositeShootPose).map { followPath(follower, it) }

            // 1. Move to 12" approach position facing the flower
            routine.add(instant {
                currentStep = "Navigating to Flower #$flowerNum (12\" approach, facing forward)..."
                robot.launcherMotor?.velocity = 0.0
            })
            routine.addAll(toApproachPaths)

            // 2. Initiate scooper down
            routine.add(instant {
                currentStep = "Lowering scooper to grab flower..."
                intakeLauncher.setScooperDown()
            })
            routine.add(delay(500L))

            // 3. Drive forward with scooper down directly to flower
            routine.add(instant { currentStep = "Driving forward into Flower #$flowerNum with scooper down..." })
            routine.add(approachToScoopPath)
            routine.add(delay(500L))

            // 4. Reverse back 12" away from the flower
            routine.add(instant { currentStep = "Reversing back 12\" away from flower..." })
            routine.add(scoopToReversePath)

            // 5. Raise scooper
            routine.add(instant {
                currentStep = "Scoop complete! Raising scooper..."
                intakeLauncher.setScooperUp()
            })
            routine.add(delay(400L))

            // 6. Navigate to opposite shooting position from prior shoot position
            routine.add(instant { currentStep = "Transiting to opposite shooting position..." })
            routine.addAll(returnToOppositeShootPaths)

            // 7. Fire 2nd load from opposite shoot position
            routine.add(LaunchRoutineCommand(
                robot = robot,
                durationMs = 4000L,
                targetVelocity = launchVel,
                minVelocity = launchVel - 15.0,
                velocitySupplier = {
                    val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    if (tag != null && tag.isValid) {
                        IntakeLauncherSubsystem.getDistanceScaledVelocity(IntakeLauncherSubsystem.TARGET_VELOCITY, tag.distanceInches)
                    } else {
                        IntakeLauncherSubsystem.TARGET_VELOCITY
                    }
                },
                tagValidator = {
                    val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    tag != null && tag.isValid
                },
                onStatusUpdate = { currentStep = it },
                onStart = { currentStep = "At opposite shoot position: firing 2nd launch..." }
            ))
        }
        
        // 7. Park 
        routine.add(instant {
            currentStep = "All shooting complete! Parking..."
            robot.launcherMotor?.velocity = 0.0
        })
        routine.addAll(parkPaths)
        routine.add(instant { currentStep = "Autonomous Complete & Parked!" })

        return series(*routine.toTypedArray())
    }

    override fun onLoop() {
        follower.update()
        aimingSubsystem.update(null)
        val pose = follower.pose()
        val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)

        telemetry.addData("Auto Step", currentStep)
        telemetrySubsystem.publishAutoData(
            "Universal Auto [${config.alliance.name}, ${config.startPosition.name}]",
            currentStep,
            intakeLauncher,
            pose.x(),
            pose.y(),
            Math.toDegrees(pose.heading()),
            tag,
            tag != null && tag.isValid,
            robot.launcherMotor?.velocity ?: 0.0,
            robot.pollenLauncher?.velocity ?: 0.0,
            robot.nectarLauncherServo?.position ?: 0.0,
            robot.pollenLauncherServo?.position ?: 0.0
        )
    }
}
