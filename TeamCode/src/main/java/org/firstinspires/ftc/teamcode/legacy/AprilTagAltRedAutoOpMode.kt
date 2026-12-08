package org.firstinspires.ftc.teamcode.legacy

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*

import com.qualcomm.robotcore.eventloop.opmode.Autonomous

/**
 * Red Alternative Autonomous: Starts flush at Tile 1 (X=24, Y=9, 90°), pulls out 3" and turns 8°,
 * shoots at the Hive, and parks in Tile 25.
 */
import com.qualcomm.robotcore.eventloop.opmode.Disabled

@Disabled
@Autonomous(name = "Red Alt", group = "Autonomous", preselectTeleOp = AutoTeleOpPreselector.RED_TELEOP_NAME)
class AprilTagAltRedAutoOpMode : AprilTagAltBaseAutoOpMode() {
    override val isBlueAlliance: Boolean = false
    override val validTagIds: IntRange = 30..37
}

