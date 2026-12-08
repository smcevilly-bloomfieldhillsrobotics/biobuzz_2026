package org.firstinspires.ftc.teamcode.legacy

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.*
import java.util.OptionalDouble

/**
 * Universal Unified Autonomous OpMode.
 * Automatically detects whether the robot is placed at:
 * 1. Tile 2 (2nd from edge) at a 32.2° / 45° angle (X=26.82, Y=12.41, 32.2°)
 * 2. Tile 3 (3rd from edge) facing straight North at 90.0° (X=63.0, Y=9.0, 90.0°)
 * 3. Top Opposite Wall facing South at 270.0° (X=55.0, Y=125.0, 270.0°)
 *
 * Automatically launches elements at the appropriate target velocity (1550 RPM at 45°, 1450 RPM at 90°/270°),
 * executes the 4-ball reciprocating pulse sequence, and parks safely avoiding all flowers and metal bars.
 */
abstract class AprilTagBaseAutoOpMode : NextOpMode() {

    private val robot = RobotHardware()
    private lateinit var follower: Follower
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem

    private var currentStep = "Initializing Standard Autonomous"
    private val paths = PedroPaths()

    protected open val isBlueAlliance: Boolean = false
    protected open val isOppositeStart: Boolean = false
    
    // Command and timing states
    private var autoStartTimeMs = 0L
    private var aprilTagSearchStartTime = 0L
    private var lastSeenTagTimeMs = 0L
    private var tagConsistentlySeen = false

    abstract val validTagIds: IntRange

    private val currentStartPose: Pose
        get() = if (isBlueAlliance) {
            if (isOppositeStart) paths.blueAprilTagFinalPose else paths.blueAprilTagStartPose
        } else {
            if (isOppositeStart) paths.redTopStdStartPose else paths.aprilTagStartPose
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
                packet.put("X", pose.x())
                packet.put("Y", pose.y())
                packet.put("Heading (deg)", Math.toDegrees(pose.heading()))
                
                val fieldOverlay = packet.fieldOverlay()
                fieldOverlay.setStroke("#F59E0B")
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

        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)
        intakeLauncher = IntakeLauncherSubsystem(robot)
        telemetrySubsystem = TelemetrySubsystem(telemetry)

        follower.setPose(currentStartPose)
        telemetry.addData("Status", "Standard Autonomous Initialized.")
        telemetry.addData("Start Pose", "(%.2f, %.2f, %.1f°)", currentStartPose.x(), currentStartPose.y(), Math.toDegrees(currentStartPose.heading()))
        telemetry.update()
    }

    override fun onInitLoop() {
        aimingSubsystem.update(null)
        val rawTarget = aimingSubsystem.getBestAprilTag() // Unfiltered: see everything the camera sees

        // Maintain fixed start pose
        follower.setPose(currentStartPose)

        telemetry.addData("=== APRILTAG PREVIEW IN INIT ===", "")
        telemetry.addData("Limelight Status", if (aimingSubsystem.isInitialized) "Connected (Streaming)" else "Disconnected / Stalled")
        telemetry.addData("Allowed Alliance Range", validTagIds.toString())

        if (rawTarget != null && rawTarget.isValid) {
            val rawId = rawTarget.id
            val (clusterName, wallFace) = when (rawId) {
                in 30..33 -> Pair("RED SCORING CLUSTER", "TOP OPPOSITE WALL (278°/270°)")
                in 34..37 -> Pair("RED AUDIENCE CLUSTER", "BOTTOM ALLIANCE WALL (82°/90°)")
                in 38..41 -> Pair("BLUE AUDIENCE CLUSTER", "BOTTOM ALLIANCE WALL (98°/90°)")
                in 42..45 -> Pair("BLUE SCORING CLUSTER", "TOP OPPOSITE WALL (262°/270°)")
                else -> Pair("RAW/UNKNOWN TARGET", "UNKNOWN WALL")
            }

            val isOpposingTeam = if (isBlueAlliance) (rawId in 30..37) else (rawId in 38..45)
            val isAccepted = (rawId in validTagIds)

            telemetry.addData("Camera Raw Tag", "ID #$rawId ($clusterName)")
            telemetry.addData("Tag Distance / Offset", "%.1f in | %.2f°", rawTarget.distanceInches, rawTarget.txDegrees)
            telemetry.addData("Wall Location", wallFace)
            telemetry.addData("Orientation", if (rawTarget.isUpsideDown) "UPSIDE DOWN (Roll: %.1f°, Pitch: %.1f°)" else "UPRIGHT (Roll: %.1f°, Pitch: %.1f°)", rawTarget.rollDegrees, rawTarget.pitchDegrees)

            if (rawTarget.isUpsideDown) {
                telemetry.addData("Target Status", ">>> IGNORED (Tag is UPSIDE DOWN - will NOT trigger auto) <<<")
            } else if (isAccepted) {
                telemetry.addData("Target Status", ">>> ACCEPTED (Matches alliance target range $validTagIds) <<<")
            } else if (isOpposingTeam) {
                telemetry.addData("Target Status", ">>> IGNORED (Opposite team's AprilTag - will NOT trigger auto) <<<")
            } else {
                telemetry.addData("Target Status", ">>> FILTERED OUT (ID #$rawId is not in $validTagIds) <<<")
            }
        } else {
            telemetry.addData("Camera Raw Tag", "None Detected (Looking for $validTagIds)")
        }

        telemetry.addData("Fixed Start Pose", "(%.2f, %.2f, %.1f°)", currentStartPose.x(), currentStartPose.y(), Math.toDegrees(currentStartPose.heading()))
        telemetry.update()
    }

    override fun onStartCommand(): NextCommand {
        AutoTeleOpPreselector.armTransitionOnStop(
            this,
            if (isBlueAlliance) AllianceColor.BLUE else AllianceColor.RED
        )
        return series(
        instant { 
            autoStartTimeMs = System.currentTimeMillis()
            lastSeenTagTimeMs = 0L
            tagConsistentlySeen = false
            currentStep = if (isOppositeStart) "Bypassing flower: driving 7\" forward..." else "Searching for AprilTag for 2s before launch..."
        },
        // If Opposite Start: execute 2-step bypass around flower first (7" forward, then strafe to shooting position X)
        *(if (isOppositeStart) {
            val bypassPaths = if (isBlueAlliance) paths.blueOppositeBypassPaths() else paths.redOppositeBypassPaths()
            arrayOf(
                followPath(follower, bypassPaths[0]),
                instant { currentStep = "Aligning to shooting X position..." },
                followPath(follower, bypassPaths[1])
            )
        } else {
            emptyArray()
        }),
        instant {
            aprilTagSearchStartTime = System.currentTimeMillis()
            currentStep = if (isOppositeStart) "Waiting up to 23s & checking AprilTag..." else "Searching for AprilTag..."
        },
        // Search/Wait Command:
        // - Opposite Start: Waits up to 23s for partner to shoot & checks for primary AprilTags.
        // - Regular Standard Start: Launches immediately once AprilTag is confirmed (or after max 2s).
        object : NextCommand {
            override fun start() {
                aprilTagSearchStartTime = System.currentTimeMillis()
                tagConsistentlySeen = false
            }
            
            override fun execute() {
                val target = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                if (target != null && target.isValid && target.id in validTagIds && !target.isUpsideDown) {
                    lastSeenTagTimeMs = System.currentTimeMillis()
                    tagConsistentlySeen = true
                } else {
                    if (lastSeenTagTimeMs > 0L && System.currentTimeMillis() - lastSeenTagTimeMs > 1500L) {
                        tagConsistentlySeen = false
                    }
                }
            }
            
            override fun isFinished(): Boolean {
                val elapsed = System.currentTimeMillis() - aprilTagSearchStartTime
                val timeToPark = (System.currentTimeMillis() - autoStartTimeMs) >= 26500L

                return if (isOppositeStart) {
                    // Opposite start: Wait up to 23 seconds or until tag confirmed
                    (tagConsistentlySeen && elapsed >= 1000L) || elapsed >= 23000L || timeToPark
                } else {
                    // Regular standard start: shoot immediately once seen
                    (tagConsistentlySeen && elapsed >= 500L) || elapsed >= 2000L || timeToPark
                }
            }
            
            override fun end(interrupted: Boolean) {
                val target = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                if (target != null && target.isValid && target.id in validTagIds && !target.isUpsideDown) {
                    tagConsistentlySeen = true
                }
            }
        },
        // Main Execution: If tag confirmed, launch elements, drive to (0,0) corner, intake, return & shoot again
        object : NextCommand {
            private var activeCommand: NextCommand? = null
            private var started = false

            override fun start() {
                val launchVel = IntakeLauncherSubsystem.TARGET_VELOCITY

                activeCommand = if (tagConsistentlySeen) {
                    if (isOppositeStart) {
                        val shootPose = follower.pose()
                        val rawOriginPaths = paths.shootToOriginCornerPaths(shootPose, TraverseRoute.CORRIDOR)
                        val toOriginPaths = rawOriginPaths.mapIndexed { idx, p ->
                            followPath(
                                follower = follower,
                                path = p,
                                timeoutMs = if (idx == rawOriginPaths.lastIndex) UniversalAutoProgram.GARDEN_PLUNGE_TIMEOUT_MS else 6000L
                            )
                        }
                        val backToShootPaths = paths.originCornerToShootPaths(shootPose, TraverseRoute.CORRIDOR).map { followPath(follower, it) }

                        series(
                            // 1. Initial Launch Sequence (fixed TARGET_VELOCITY)
                            instant { currentStep = "AprilTag confirmed! Launching @ ${launchVel.toInt()} RPM..." },
                            LaunchRoutineCommand(
                                robot = robot,
                                durationMs = 5000L,
                                targetVelocity = launchVel,
                                minVelocity = launchVel - 15.0,
                                velocitySupplier = { IntakeLauncherSubsystem.TARGET_VELOCITY },
                                tagValidator = {
                                    val t = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                                    (t != null && t.isValid && t.id in validTagIds && !t.isUpsideDown) || tagConsistentlySeen
                                },
                                onStatusUpdate = { status -> currentStep = status },
                                onStart = { currentStep = "Spinning up flywheels to ${launchVel.toInt()} RPM..." }
                            ),

                            // 2. Drive from shooting position through Tile 7 to (0, 0) corner (270° angle throughout)
                            instant {
                                currentStep = "Driving through Tile 7 to (0, 0) corner @ 270°..."
                                intakeLauncher.stopIntake()
                                robot.launcherMotor?.velocity = 0.0
                                robot.pollenLauncher?.velocity = 0.0
                            },
                            *toOriginPaths.toTypedArray(),

                            // 3. Intake at (0, 0) Corner for 1.5 seconds
                            instant {
                                currentStep = "At (0, 0) corner: running intake to collect elements..."
                                intakeLauncher.runIntakeForward()
                            },
                            delay(1500L),
                            instant {
                                currentStep = "Intake complete! Preparing to return to shoot position..."
                                intakeLauncher.stopIntake()
                            },

                            // 4. Return from (0, 0) corner through Tile 7 back to shooting position @ 270°
                            instant { currentStep = "Returning through Tile 7 to shooting position @ 270°..." },
                            *backToShootPaths.toTypedArray(),

                            // 5. Second Launch Sequence (fixed TARGET_VELOCITY)
                            instant {
                                currentStep = "Back at shoot position! Second launch @ ${launchVel.toInt()} RPM..."
                            },
                            LaunchRoutineCommand(
                                robot = robot,
                                durationMs = 5000L,
                                targetVelocity = launchVel,
                                minVelocity = launchVel - 15.0,
                                velocitySupplier = { IntakeLauncherSubsystem.TARGET_VELOCITY },
                                tagValidator = { true },
                                onStatusUpdate = { status -> currentStep = status },
                                onStart = { currentStep = "Spinning up flywheels for 2nd launch..." }
                            )
                        )
                    } else {
                        // Standard Start: Shoot preload once, then proceed directly to park
                        series(
                            instant { currentStep = "AprilTag confirmed! Launching preload @ ${launchVel.toInt()} RPM..." },
                            LaunchRoutineCommand(
                                robot = robot,
                                durationMs = 5000L,
                                targetVelocity = launchVel,
                                minVelocity = launchVel - 15.0,
                                velocitySupplier = { IntakeLauncherSubsystem.TARGET_VELOCITY },
                                tagValidator = {
                                    val t = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                                    (t != null && t.isValid && t.id in validTagIds && !t.isUpsideDown) || tagConsistentlySeen
                                },
                                onStatusUpdate = { status -> currentStep = status },
                                onStart = { currentStep = "Spinning up flywheels to ${launchVel.toInt()} RPM..." }
                            ),
                            instant {
                                currentStep = "Preload launched! Shutting down flywheels."
                                robot.launcherMotor?.velocity = 0.0
                                robot.pollenLauncher?.velocity = 0.0
                            }
                        )
                    }
                } else {
                    instant { currentStep = "AprilTag NOT seen after wait! Skipping launch cycle and moving to park." }
                }
                activeCommand?.start()
                started = true
            }

            override fun execute() {
                if (started) {
                    activeCommand?.execute()
                }
            }

            override fun isFinished(): Boolean {
                val elapsed = System.currentTimeMillis() - autoStartTimeMs
                val timeToPark = elapsed >= 26500L // Ensure adequate time remaining to park before 30s auto ends
                return (started && (activeCommand?.isFinished() ?: true)) || timeToPark
            }

            override fun end(interrupted: Boolean) {
                activeCommand?.end(interrupted)
                // Positively shut down intake and flywheels so they never carry over into parking
                intakeLauncher.stopIntake()
                robot.nectarLauncher?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
                robot.leftLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
                robot.rightLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
            }
        },
        instant { 
            currentStep = "Moving to Park End Pose..." 
            robot.intake?.power = 0.0
            robot.nectarLauncher?.velocity = 0.0
            robot.pollenLauncher?.velocity = 0.0
        },
        object : NextCommand {
            private var activeCmd: NextCommand? = null

            override fun start() {
                val currentPose = follower.pose()
                val orthogonalPaths = paths.createOrthogonalParkPath(currentPose, isBlueAlliance, isOppositeStart)
                val pathCommands = orthogonalPaths.map { followPath(follower, it) }.toTypedArray()
                activeCmd = if (pathCommands.isNotEmpty()) {
                    series(*pathCommands)
                } else {
                    instant {}
                }
                activeCmd?.start()
            }

            override fun execute() {
                activeCmd?.execute()
            }

            override fun isFinished(): Boolean = activeCmd?.isFinished() ?: true

            override fun end(interrupted: Boolean) {
                activeCmd?.end(interrupted)
            }
        },
        instant { currentStep = "Park Complete! Universal Autonomous Routine Complete!" }
    )
    }

    override fun onLoop() {
        follower.update()
        aimingSubsystem.update(null)
        val pose = follower.pose()
        val target = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)

        val nectarVel = robot.nectarLauncher?.velocity ?: 0.0
        val pollenVel = robot.pollenLauncher?.velocity ?: 0.0
        val rightServoPos = robot.rightLauncherServo?.position ?: 0.0
        val leftServoPos = robot.leftLauncherServo?.position ?: 0.0

        telemetrySubsystem.publishAutoData(
            opModeName = "Universal AprilTag Autonomous",
            currentStep = currentStep,
            intakeLauncher = intakeLauncher,
            poseX = pose.x(),
            poseY = pose.y(),
            headingDeg = Math.toDegrees(pose.heading()),
            aprilTag = target,
            aprilTagFound = tagConsistentlySeen,
            nectarLauncherVel = nectarVel,
            pollenLauncherVel = pollenVel,
            rightServoPos = rightServoPos,
            leftServoPos = leftServoPos
        )
    }
}
