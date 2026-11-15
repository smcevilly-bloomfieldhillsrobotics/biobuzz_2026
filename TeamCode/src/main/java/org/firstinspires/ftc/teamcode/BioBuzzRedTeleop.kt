package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.TeleOp

/**
 * Red Alliance TeleOp OpMode:
 * Exclusively recognizes Red alliance AprilTags (IDs 30-37).
 * Strictly ignores upside-down tags and all Blue alliance tags.
 * Auto-Aim (Hold LB/LT) locks onto Red tags, or points toward (72, 72) when no tag is seen.
 */
@TeleOp(name = "BioBuzz Teleop - RED ALLIANCE", group = "Competition")
class BioBuzzRedTeleop : BioBuzzBaseTeleop() {
    override val isBlueAlliance: Boolean = false
    override val allianceName: String = "RED ALLIANCE"
    override val validTagIds: IntRange = 30..37
}
