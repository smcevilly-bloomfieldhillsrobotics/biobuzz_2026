package org.firstinspires.ftc.teamcode.legacy

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.pedropathing.follower.Follower
import com.pedropathing.revhub.localizers.PinpointConfig
import com.pedropathing.revhub.localizers.PinpointLocalizer
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit
import org.firstinspires.ftc.teamcode.nextftc.*
import java.util.OptionalDouble

/**
 * Blue Simple Autonomous:
 * Centered on Tile 5/6 seam (X=120.0), with rear against the bottom glass (Y=9.0, Heading=90°).
 * Moves directly into the Blue Park zone closer to Tile 6 (X=132.0, Y=20.0).
 * Preselects BioBuzz Mecanum Teleop (Pedro).
 */
import com.qualcomm.robotcore.eventloop.opmode.Disabled

@Disabled
@Autonomous(name = "Blue Simple", group = "Autonomous", preselectTeleOp = AutoTeleOpPreselector.BLUE_TELEOP_NAME)
class BlueSimpleAutoOpMode : NextOpMode() {

    private val robot = RobotHardware()
    private lateinit var follower: Follower
    private val paths = PedroPaths()
    private var currentStep = "Initializing Blue Simple"

    override fun onInit() {
        telemetry = MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)

        robot.initMecanumDrivetrain(hardwareMap)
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
        follower.setPose(paths.blueSimpleStartPose)

        telemetry.addData("Status", "Blue Simple Autonomous Initialized")
        telemetry.addData("Start Pose", "Centered on Tile 5/6 (120.0, 9.0, 90.0°)")
        telemetry.addData("Destination", "Tile 6 Blue Park (132.0, 20.0, 90.0°)")
        telemetry.update()
    }

    override fun onInitLoop() {
        follower.setPose(paths.blueSimpleStartPose)
        telemetry.addData("Status", "Ready. Press Play.")
        telemetry.addData("Start Pose", "(%.2f, %.2f, %.1f°)", paths.blueSimpleStartPose.x(), paths.blueSimpleStartPose.y(), Math.toDegrees(paths.blueSimpleStartPose.heading()))
        telemetry.update()
    }

    override fun onStartCommand(): NextCommand = series(
        instant { currentStep = "Driving to Blue Park (Tile 6)..." },
        followPath(follower, paths.blueSimpleParkPaths()[0]),
        instant { currentStep = "Sliding into Blue Park zone..." },
        followPath(follower, paths.blueSimpleParkPaths()[1]),
        instant { currentStep = "Park Complete! Routine Finished." }
    )

    override fun onLoop() {
        follower.update()
        val pose = follower.pose()
        telemetry.addData("Current Step", currentStep)
        telemetry.addData("Pose", "(%.2f, %.2f, %.1f°)", pose.x(), pose.y(), Math.toDegrees(pose.heading()))
        telemetry.update()
    }
}
