package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Autonomous

/**
 * Autonomous OpMode that checks for a Blue AprilTag (IDs 38-45).
 */
import com.qualcomm.robotcore.eventloop.opmode.Disabled

@Disabled
@Autonomous(name = "Blue Garden", group = "Autonomous", preselectTeleOp = AutoTeleOpPreselector.BLUE_TELEOP_NAME)
class AprilTagBlueAutoOpMode : AprilTagBaseAutoOpMode() {
    override val isBlueAlliance: Boolean = true
    override val validTagIds: IntRange = 38..45
}