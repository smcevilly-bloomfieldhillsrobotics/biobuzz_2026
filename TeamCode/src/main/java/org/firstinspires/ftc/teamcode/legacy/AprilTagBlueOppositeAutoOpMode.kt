package org.firstinspires.ftc.teamcode.legacy

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*

import com.qualcomm.robotcore.eventloop.opmode.Autonomous

/**
 * Blue Opposite (Flipped Y) Standard Autonomous:
 * Starts at the Bottom Wall facing North (Tile 4: X=81, Y=9, 90°).
 * Waits up to 23 seconds for Blue alliance AprilTags (IDs 38-45).
 * If seen: launches elements at the Hive for 7s, then parks in Tile 12 (132, 50).
 * Completely ignores the opposite team's AprilTags (Red IDs 30-37).
 */
import com.qualcomm.robotcore.eventloop.opmode.Disabled

@Disabled
@Autonomous(name = "Red Garden - Blue Auto", group = "Autonomous", preselectTeleOp = AutoTeleOpPreselector.BLUE_TELEOP_NAME)
class AprilTagBlueOppositeAutoOpMode : AprilTagBaseAutoOpMode() {
    override val isBlueAlliance: Boolean = true
    override val isOppositeStart: Boolean = true
    override val validTagIds: IntRange = 38..45
}
