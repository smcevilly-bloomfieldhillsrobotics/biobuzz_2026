package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Autonomous

/**
 * Red Opposite (Flipped Y) Standard Autonomous:
 * Starts at the Top Wall facing South (Tile 33: X=55, Y=135, 270°).
 * Waits up to 23 seconds for Red alliance AprilTags (IDs 30-37).
 * If seen: launches elements at the Hive for 7s, then parks in Tile 25 (12, 94).
 * Completely ignores the opposite team's AprilTags (Blue IDs 38-45).
 */
import com.qualcomm.robotcore.eventloop.opmode.Disabled

@Disabled
@Autonomous(name = "Blue Garden - Red Auto", group = "Autonomous", preselectTeleOp = AutoTeleOpPreselector.RED_TELEOP_NAME)
class AprilTagRedOppositeAutoOpMode : AprilTagBaseAutoOpMode() {
    override val isBlueAlliance: Boolean = false
    override val isOppositeStart: Boolean = true
    override val validTagIds: IntRange = 30..37
}
