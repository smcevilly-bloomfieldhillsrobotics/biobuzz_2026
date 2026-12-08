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
 * Alternative Autonomous OpMode:
 * Starts 1 tile to the left of standard start (X=24 for Red, X=120 for Blue) at a 45° angle.
 * Searches for an AprilTag for 10 seconds:
 * - If AprilTag is detected: Shoots at Hive from the 45° start position, then parks.
 * - If AprilTag is NOT detected after 10s: Traverses to the opposite side, shoots, then parks.
 */
abstract class AprilTagAltBaseAutoOpMode : NextOpMode() {

    private val robot = RobotHardware()
    private lateinit var follower: Follower
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem

    private var currentStep = "Initializing Left 45° Auto"
    
    private val paths = PedroPaths()

    // Left start pose: 26.82, 12.41 @ 32.2° (Red) or 117.18, 12.41 @ 32.2° (Blue)
    protected open val isBlueAlliance: Boolean = false
    private val altStartPose: Pose get() = if (isBlueAlliance) paths.blueAltStartPose else paths.altStartPose
    
    // Command and timing states
    private var autoStartTimeMs = 0L
    private var aprilTagSearchStartTime = 0L
    private var aprilTagFound = false
    
    /**
     * Define the valid range of AprilTag IDs for this OpMode.
     */
    abstract val validTagIds: IntRange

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
                fieldOverlay.setStroke("#EC4899") // Pink for alternative 45° auto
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

        follower.setPose(altStartPose)
        telemetry.addData("Status", "Alternative Autonomous Initialized.")
        telemetry.addData("Fixed Start Pose", "(%.2f, %.2f, %.1f°)", altStartPose.x(), altStartPose.y(), Math.toDegrees(altStartPose.heading()))
        telemetry.update()
    }

    override fun onInitLoop() {
        aimingSubsystem.update(null)
        val target = aimingSubsystem.getBestAprilTag()

        // Keep start pose firmly fixed
        follower.setPose(altStartPose)

        if (target != null && target.isValid && target.id in 30..45) {
            val tagId = target.id
            val (clusterName, wallFace, allianceSide) = when (tagId) {
                in 30..33 -> Triple("RED SCORING CLUSTER", "TOP OPPOSITE WALL (Y=125\", 270°)", "RED ALLIANCE SIDE (Left)")
                in 34..37 -> Triple("RED AUDIENCE CLUSTER", "BOTTOM ALLIANCE WALL (Y=12\", 32.2°/90°)", "RED ALLIANCE SIDE (Left)")
                in 38..41 -> Triple("BLUE AUDIENCE CLUSTER", "BOTTOM ALLIANCE WALL (Y=12\", 32.2°/90°)", "BLUE ALLIANCE SIDE (Right)")
                in 42..45 -> Triple("BLUE SCORING CLUSTER", "TOP OPPOSITE WALL (Y=125\", 270°)", "BLUE ALLIANCE SIDE (Right)")
                else -> Triple("UNKNOWN CLUSTER", "UNKNOWN WALL", "UNKNOWN SIDE")
            }

            val tagIsBlue = tagId in 38..45
            val isOpposingTag = (tagIsBlue != isBlueAlliance)

            telemetry.addData("=== APRILTAG PREVIEW IN INIT ===", "")
            telemetry.addData("Detected Tag", "ID #$tagId ($clusterName)")
            telemetry.addData("Tag Distance", "%.1f in", target.distanceInches)
            telemetry.addData("Tag Angle (tx)", "%.2f°", target.txDegrees)
            telemetry.addData("Wall Location", wallFace)
            telemetry.addData("Field Side", allianceSide)
            telemetry.addData("Tag Relation", if (isOpposingTag) "OPPOSING COLOR TAG SEEN" else "OWN ALLIANCE TAG SEEN")
        } else {
            telemetry.addData("=== APRILTAG PREVIEW IN INIT ===", "Looking for AprilTag...")
        }
        telemetry.addData("Fixed Start Pose", "(%.2f, %.2f, %.1f°)", altStartPose.x(), altStartPose.y(), Math.toDegrees(altStartPose.heading()))
        telemetry.update()
    }

    override fun onStartCommand(): NextCommand = series(
        instant { 
            autoStartTimeMs = System.currentTimeMillis()
            currentStep = "Pulling off wall and aligning at 25° angle..."
            aprilTagFound = false
        },
        *(if (isBlueAlliance) paths.blueAltInitialAlignPaths() else paths.redAltInitialAlignPaths()).map { followPath(follower, it) }.toTypedArray(),
        instant {
            aprilTagSearchStartTime = System.currentTimeMillis()
            currentStep = "Waiting 10s for partner to shoot & checking Hive status..."
        },
        // Wait the full 10 seconds, monitoring whether the AprilTag remains intact / visible at the 10s mark
        object : NextCommand {
            override fun start() {
                aprilTagSearchStartTime = System.currentTimeMillis()
                aprilTagFound = false
            }
            
            override fun execute() {
                val target = aimingSubsystem.getBestAprilTag()
                // Update visibility state: true if tag is currently seen and valid
                aprilTagFound = (target != null && target.isValid && target.id in validTagIds)
            }
            
            override fun isFinished(): Boolean {
                val elapsed = System.currentTimeMillis() - aprilTagSearchStartTime
                val timeToPark = (System.currentTimeMillis() - autoStartTimeMs) >= 24000L
                // Strictly wait the full 10 seconds before making the shooting vs traverse decision
                return elapsed >= 10000L || timeToPark
            }
            
            override fun end(interrupted: Boolean) {
                // Final check at the 10s mark
                val target = aimingSubsystem.getBestAprilTag()
                aprilTagFound = (target != null && target.isValid && target.id in validTagIds)
            }
        },
        // Conditional branch based on whether tag is still visible after the 10s wait
        object : NextCommand {
            private var activeCommand: NextCommand? = null
            private var started = false

            override fun start() {
                val launchVel = IntakeLauncherSubsystem.TARGET_VELOCITY
                activeCommand = if (aprilTagFound) {
                    series(
                        instant { currentStep = "10s wait complete. Hive intact! Launching elements for 7s @ ${launchVel.toInt()} RPM..." },
                        LaunchRoutineCommand(
                            robot = robot,
                            durationMs = 7000L,
                            targetVelocity = launchVel,
                            minVelocity = launchVel - 15.0,
                            tagValidator = {
                                val t = aimingSubsystem.getBestAprilTag()
                                t != null && t.isValid && t.id in validTagIds
                            },
                            onStatusUpdate = { status -> currentStep = status },
                            onStart = { currentStep = "Spinning up flywheels to ${launchVel.toInt()} RPM..." }
                        )
                    )
                } else {
                    val oppositePaths = if (isBlueAlliance) paths.blueAltToOppositePaths() else paths.redAltToOppositePaths()
                    series(
                        instant { currentStep = "10s wait complete. Tag down/absent! Traversing to opposite side." },
                        followPath(follower, oppositePaths[0]),
                        followPath(follower, oppositePaths[1]),
                        instant { currentStep = "Driving to opposite side launch position." },
                        followPath(follower, oppositePaths[2]),
                        instant { currentStep = "Opposite side reached. Launching elements for 7s..." },
                        LaunchRoutineCommand(
                            robot = robot,
                            durationMs = 7000L,
                            targetVelocity = IntakeLauncherSubsystem.TARGET_VELOCITY,
                            minVelocity = IntakeLauncherSubsystem.MIN_VELOCITY,
                            tagValidator = {
                                val t = aimingSubsystem.getBestAprilTag()
                                t != null && t.isValid && t.id in validTagIds
                            },
                            onStatusUpdate = { status -> currentStep = status },
                            onStart = { currentStep = "Spinning up flywheels..." }
                        )
                    )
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
                val timeToPark = elapsed >= 24000L // 24s elapsed into 30s auto (6s remaining to park)
                return (started && (activeCommand?.isFinished() ?: true)) || timeToPark
            }

            override fun end(interrupted: Boolean) {
                activeCommand?.end(interrupted)
                // Positively shut down intake and flywheels so they never carry over into parking
                robot.intake?.power = 0.0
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
                val orthogonalPaths = paths.createOrthogonalParkPath(currentPose, isBlueAlliance)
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
        instant { currentStep = "Alt 45° Park Complete! Autonomous Routine Complete!" }
    )

    override fun onLoop() {
        follower.update()
        aimingSubsystem.update(null)
        val pose = follower.pose()
        val target = aimingSubsystem.getBestAprilTag()
        if (target != null && target.isValid && target.id in validTagIds) {
            aprilTagFound = true
        }

        val nectarVel = robot.nectarLauncher?.velocity ?: 0.0
        val pollenVel = robot.pollenLauncher?.velocity ?: 0.0
        val rightServoPos = robot.rightLauncherServo?.position ?: 0.0
        val leftServoPos = robot.leftLauncherServo?.position ?: 0.0

        telemetrySubsystem.publishAutoData(
            opModeName = "AprilTag Alt 45° Autonomous",
            currentStep = currentStep,
            intakeLauncher = intakeLauncher,
            poseX = pose.x(),
            poseY = pose.y(),
            headingDeg = Math.toDegrees(pose.heading()),
            aprilTag = target,
            aprilTagFound = aprilTagFound,
            nectarLauncherVel = nectarVel,
            pollenLauncherVel = pollenVel,
            rightServoPos = rightServoPos,
            leftServoPos = leftServoPos
        )
    }
}
