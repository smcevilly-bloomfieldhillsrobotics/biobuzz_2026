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
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.*
import java.util.OptionalDouble

/**
 * Red Alliance Alternative Autonomous:
 * 1. Starts at Red Standard Start (X=63, Y=9, heading=90°).
 * 2. Shoots initial preload of 5 balls at the South Hive face.
 * 3. Drives through Tile 7 to Tile 1 (0,0) corner (X=10.5, Y=10.5, heading=270°) and runs intake for 2s to collect closest Pollen balls.
 * 4. Returns through Tile 7 up to Tile 33 / Tile 3 (X=55, Y=128, heading=270°) facing toward the opposite North Hive face.
 * 5. Fires the second load into the opposite Hive face, then parks in Tile 25.
 */
import com.qualcomm.robotcore.eventloop.opmode.Disabled

@Disabled
@Autonomous(
    name = "Red Auto - Shoot -> Corner Intake -> Opposite Shoot",
    group = "Competition",
    preselectTeleOp = AutoTeleOpPreselector.RED_TELEOP_NAME
)
class RedIntakeOppositeShootAutoOpMode : NextOpMode() {

    private val robot = RobotHardware()
    private lateinit var follower: Follower
    private lateinit var aimingSubsystem: LimelightAimingSubsystem
    private lateinit var intakeLauncher: IntakeLauncherSubsystem
    private lateinit var telemetrySubsystem: TelemetrySubsystem

    private var currentStep = "Initializing Red Intake & Opposite Shoot Auto"
    private val paths = PedroPaths()
    private val validTagIds = 30..45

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

        intakeLauncher = IntakeLauncherSubsystem(robot)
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
                fieldOverlay.setStroke("#E91E63")
                fieldOverlay.setStrokeWidth(2)
                
                val drawX = pose.x() - 72.0
                val drawY = 72.0 - pose.y() 
                val drawHeading = pose.heading() - Math.PI / 2.0 

                fieldOverlay.strokeCircle(drawX, drawY, 9.0)
                val length = 12.0
                fieldOverlay.strokeLine(
                    drawX, drawY,
                    drawX + length * Math.cos(drawHeading),
                    drawY + length * Math.sin(drawHeading)
                )

                FtcDashboard.getInstance().sendTelemetryPacket(packet)
            }

        aimingSubsystem = LimelightAimingSubsystem(hardwareMap, robot.limelight)
        intakeLauncher = IntakeLauncherSubsystem(robot)
        telemetrySubsystem = TelemetrySubsystem(telemetry)

        follower.setPose(paths.aprilTagStartPose)
        telemetry.addData("Status", "Red Intake & Opposite Shoot Auto Initialized.")
        telemetry.addData("Start Pose", "(%.2f, %.2f, %.1f°)", paths.aprilTagStartPose.x(), paths.aprilTagStartPose.y(), Math.toDegrees(paths.aprilTagStartPose.heading()))
        telemetry.update()
    }

    override fun onInitLoop() {
        aimingSubsystem.update(null)
        follower.setPose(paths.aprilTagStartPose)
        val target = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)

        telemetry.addData("Status", "Ready for Match Start")
        if (target != null && target.isValid) {
            telemetry.addData("AprilTag Preview", "Tag #${target.id} | Dist: %.1f\" | Offset: %.1f°", target.distanceInches, target.txDegrees)
        } else {
            telemetry.addData("AprilTag Preview", "Searching for alliance tags...")
        }
        telemetry.update()
    }

    override fun onStartCommand(): NextCommand {
        val shootPose = follower.pose()
        val rawOriginPaths = paths.shootToOriginCornerPaths(shootPose, TraverseRoute.CORRIDOR)
        val toOriginPaths = rawOriginPaths.mapIndexed { idx, p ->
            followPath(
                follower = follower,
                path = p,
                timeoutMs = if (idx == rawOriginPaths.lastIndex) UniversalAutoProgram.GARDEN_PLUNGE_TIMEOUT_MS else 6000L
            )
        }
        val backToShootPaths = paths.originCornerToShootPaths(paths.redOppositeShootPose, TraverseRoute.CORRIDOR).map { followPath(follower, it) }
        val parkPaths = paths.createOrthogonalParkPath(paths.redOppositeShootPose, isBlueAlliance = false, useTopHalf = true).map { followPath(follower, it) }

        val launchVel = IntakeLauncherSubsystem.TARGET_VELOCITY

        return series(
            // 1. Initial Launch Sequence (South Hive Face)
            instant { currentStep = "1st Launch @ ${launchVel.toInt()} RPM..." },
            LaunchRoutineCommand(
                robot = robot,
                durationMs = 4000L,
                targetVelocity = launchVel,
                minVelocity = launchVel - 15.0,
                velocitySupplier = { IntakeLauncherSubsystem.TARGET_VELOCITY },
                tagValidator = { true },
                onStatusUpdate = { currentStep = it },
                onStart = { currentStep = "Spinning up flywheels for 1st launch..." }
            ),

            // 2. Drive through Tile 7 to (0,0) corner @ 270°
            instant {
                currentStep = "Driving through Tile 7 to (0,0) corner @ 270°..."
                robot.launcherMotor?.velocity = 0.0
                robot.intake?.power = 0.0
                robot.intake2?.power = 0.0
            },
            *toOriginPaths.toTypedArray(),

            // 3. Intake at (0,0) Corner for 1.5 seconds (Collects closest Pollen balls)
            instant {
                currentStep = "At (0,0) corner: running intake to collect pollen balls..."
                intakeLauncher.runIntakeForward()
            },
            delay(1500L),
            instant {
                currentStep = "Intake complete! Returning through Tile 7 to opposite shoot position..."
                intakeLauncher.stopIntake()
            },

            // 4. Return through Tile 7 to Tile 33 / opposite shooting pose (55, 128) facing North/Opposite Hive
            *backToShootPaths.toTypedArray(),

            // 5. Second Launch Sequence (Opposite North Hive Face) - check AprilTag before launching
            instant {
                val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                if (tag != null && tag.isValid) {
                    currentStep = "At opposite shoot position! Tag #${tag.id} confirmed. Launching 2nd load..."
                } else {
                    currentStep = "At opposite shoot position (55, 128)! Checking AprilTag for 2nd load..."
                }
            },
            LaunchRoutineCommand(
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
            ),

            // 6. Park in Tile 25
            instant {
                currentStep = "2nd launch complete! Parking in Tile 25..."
                robot.launcherMotor?.velocity = 0.0
            },
            *parkPaths.toTypedArray(),
            instant { currentStep = "Autonomous Complete & Parked!" }
        )
    }

    override fun onLoop() {
        follower.update()
        aimingSubsystem.update(null)
        val pose = follower.pose()
        val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)

        telemetry.addData("Auto Step", currentStep)
        telemetrySubsystem.publishAutoData(
            "Red Intake & Opposite Shoot Auto",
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
