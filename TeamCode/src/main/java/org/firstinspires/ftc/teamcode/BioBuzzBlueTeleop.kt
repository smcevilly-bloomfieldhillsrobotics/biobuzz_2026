package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.TeleOp

/**
 * Blue Alliance TeleOp OpMode:
 * Exclusively recognizes Blue alliance AprilTags (IDs 38-45).
 * Strictly ignores upside-down tags and all Red alliance tags.
 * Auto-Aim (Hold LB/LT) locks onto Blue tags, or points toward (72, 72) when no tag is seen.
 */
@TeleOp(name = "BioBuzz Teleop - BLUE ALLIANCE", group = "Competition")
class BioBuzzBlueTeleop : BioBuzzBaseTeleop() {
    override val isBlueAlliance: Boolean = true
    override val allianceName: String = "BLUE ALLIANCE"
    override val validTagIds: IntRange = 38..45
}
