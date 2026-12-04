package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Autonomous

/**
 * Blue Alternative Autonomous: Starts flush at Tile 36 (X=120, Y=135, 270°), pulls out 3" and turns 8°,
 * shoots at the Hive, and parks in Tile 12.
 */
import com.qualcomm.robotcore.eventloop.opmode.Disabled

@Disabled
@Autonomous(name = "Blue Alternative", group = "Autonomous", preselectTeleOp = AutoTeleOpPreselector.BLUE_TELEOP_NAME)
class AprilTagAltBlueAutoOpMode : AprilTagAltBaseAutoOpMode() {
    override val isBlueAlliance: Boolean = true
    override val validTagIds: IntRange = 38..45
}

