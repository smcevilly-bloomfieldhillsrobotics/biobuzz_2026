package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.pedropathing.follower.Follower
import com.pedropathing.math.Pose
import org.firstinspires.ftc.teamcode.nextftc.*

/**
 * Creates an automated sequence for TeleOp:
 * 1. Fires at AprilTag target with distance-scaled RPM.
 * 2. Drives through Tile 7 to the (0, 0) corner (10.5, 10.5) keeping 270° angle.
 * 3. Runs intake for 2 seconds at the corner.
 * 4. Drives back through Tile 7 to the shoot position at 270°.
 * 5. Re-measures distance from the AprilTag and fires second load.
 *
 * Can be canceled at any time by pressing Gamepad 1 'B' or moving drive sticks.
 */
object TeleopCornerIntakeShootCommand {

    fun create(
        follower: Follower,
        robot: RobotHardware,
        aimingSubsystem: LimelightAimingSubsystem,
        paths: PedroPaths,
        validTagIds: IntRange = 30..45,
        onStatusUpdate: ((String) -> Unit)? = null
    ): NextCommand {
        val shootPose = follower.pose()
        val toOriginPaths = paths.shootToOriginCornerPaths(shootPose, TraverseRoute.CORRIDOR).map { followPath(follower, it) }
        val backToShootPaths = paths.originCornerToShootPaths(shootPose, TraverseRoute.CORRIDOR).map { followPath(follower, it) }

        val bestTarget = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
        val distInches = bestTarget?.horizontalDistanceInches ?: 36.0
        val tagHeightInches = bestTarget?.avgTagHeightInches
        val nectarLaunchVel = IntakeLauncherSubsystem.getDistanceScaledVelocity(
            IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
            distInches,
            tagHeightInches
        )
        val pollenLaunchVel = IntakeLauncherSubsystem.getDistanceScaledVelocity(
            IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
            distInches,
            tagHeightInches
        )

        return series(
            // 1. Initial Launch Sequence (distance-scaled RPM per side)
            instant {
                onStatusUpdate?.invoke("TeleOp Auto: 1st Launch @ N:${nectarLaunchVel.toInt()} / P:${pollenLaunchVel.toInt()} (${distInches.toInt()}\")...")
            },
            LaunchRoutineCommand(
                robot = robot,
                durationMs = 4000L,
                targetVelocity = nectarLaunchVel,
                pollenTargetVelocity = pollenLaunchVel,
                minVelocity = null,
                pollenMinVelocity = null,
                velocitySupplier = {
                    val t = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    IntakeLauncherSubsystem.getDistanceScaledVelocity(
                        IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
                        t?.horizontalDistanceInches ?: distInches,
                        t?.avgTagHeightInches ?: tagHeightInches
                    )
                },
                pollenVelocitySupplier = {
                    val t = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    IntakeLauncherSubsystem.getDistanceScaledVelocity(
                        IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
                        t?.horizontalDistanceInches ?: distInches,
                        t?.avgTagHeightInches ?: tagHeightInches
                    )
                },
                tagValidator = { true },
                onStatusUpdate = onStatusUpdate,
                onStart = { onStatusUpdate?.invoke("Spinning up dual flywheels...") }
            ),

            // 2. Drive through Tile 7 to (0, 0) corner @ 270° with intake already running (servos closed)
            instant {
                onStatusUpdate?.invoke("TeleOp Auto: Driving to Garden corner with intake active...")
                robot.nectarLauncherServo?.position = IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION
                robot.pollenLauncherServo?.position = IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION
                robot.intake?.power = -1.0
                robot.intake2?.power = 1.0
                robot.nectarLauncher?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
            },
            *toOriginPaths.toTypedArray(),

            // 3. Finish intaking at (0, 0) Corner
            instant {
                onStatusUpdate?.invoke("TeleOp Auto: Collecting 4x Yellow Pollen in Garden...")
                robot.intake?.power = -1.0
                robot.intake2?.power = 1.0
            },
            delay(1200L),
            instant {
                onStatusUpdate?.invoke("TeleOp Auto: Intake done! Returning to shoot position...")
                robot.intake?.power = 0.0
                robot.intake2?.power = 0.0
            },

            // 4. Return through Tile 7 to shooting position @ 270°
            instant {
                onStatusUpdate?.invoke("TeleOp Auto: Returning through Tile 7 to shoot position @ 270°...")
            },
            *backToShootPaths.toTypedArray(),

            // 5. Second Launch Sequence (checks if AprilTag is seen for respective side)
            instant {
                val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                val secondDist = tag?.horizontalDistanceInches ?: distInches
                val secondNectarVel = IntakeLauncherSubsystem.getDistanceScaledVelocity(
                    IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
                    secondDist,
                    tag?.avgTagHeightInches ?: tagHeightInches
                )
                val secondPollenVel = IntakeLauncherSubsystem.getDistanceScaledVelocity(
                    IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
                    secondDist,
                    tag?.avgTagHeightInches ?: tagHeightInches
                )
                if (tag != null && tag.isValid) {
                    onStatusUpdate?.invoke("AprilTag confirmed! 2nd Launch @ N:${secondNectarVel.toInt()} / P:${secondPollenVel.toInt()} (${secondDist.toInt()}\")...")
                } else {
                    onStatusUpdate?.invoke("Checking AprilTag... attempting 2nd Launch @ N:${secondNectarVel.toInt()} / P:${secondPollenVel.toInt()}...")
                }
            },
            LaunchRoutineCommand(
                robot = robot,
                durationMs = 4000L,
                targetVelocity = nectarLaunchVel,
                pollenTargetVelocity = pollenLaunchVel,
                minVelocity = null,
                pollenMinVelocity = null,
                velocitySupplier = {
                    val t = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    IntakeLauncherSubsystem.getDistanceScaledVelocity(
                        IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
                        t?.horizontalDistanceInches ?: distInches,
                        t?.avgTagHeightInches ?: tagHeightInches
                    )
                },
                pollenVelocitySupplier = {
                    val t = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    IntakeLauncherSubsystem.getDistanceScaledVelocity(
                        IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
                        t?.horizontalDistanceInches ?: distInches,
                        t?.avgTagHeightInches ?: tagHeightInches
                    )
                },
                tagValidator = {
                    val tag = aimingSubsystem.getBestAprilTag(validTagIds, ignoreUpsideDown = true)
                    tag != null && tag.isValid
                },
                onStatusUpdate = onStatusUpdate,
                onStart = { onStatusUpdate?.invoke("Spinning up dual flywheels & verifying AprilTag for 2nd launch...") }
            ),
            instant {
                robot.intake?.power = 0.0
                robot.intake2?.power = 0.0
                robot.nectarLauncher?.velocity = 0.0
                robot.pollenLauncher?.velocity = 0.0
                onStatusUpdate?.invoke("TeleOp Auto Sequence Complete! Manual Control Restored.")
            }
        )
    }
}
