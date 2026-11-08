package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Autonomous

/**
 * Autonomous OpMode that checks for a Red AprilTag (IDs 31-37).
 */
@Autonomous(name = "Red Standard", group = "Autonomous", preselectTeleOp = "BioBuzz Mecanum Teleop (Pedro)")
class AprilTagRedAutoOpMode : AprilTagBaseAutoOpMode() {
    override val validTagIds: IntRange = 30..37
}