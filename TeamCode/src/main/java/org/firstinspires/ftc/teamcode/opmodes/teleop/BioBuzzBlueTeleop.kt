package org.firstinspires.ftc.teamcode.opmodes.teleop

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.qualcomm.robotcore.eventloop.opmode.TeleOp

/**
 * Blue Alliance TeleOp OpMode:
 * Exclusively recognizes Blue alliance AprilTags (IDs 38-45).
 * Strictly ignores upside-down tags and all Red alliance tags.
 * Auto-Aim (Hold LT on Gamepad 1 or 2) locks onto Blue tags.
 */
@TeleOp(name = "BioBuzz Teleop - BLUE ALLIANCE", group = "Competition")
class BioBuzzBlueTeleop : BioBuzzBaseTeleop() {
    override val isBlueAlliance: Boolean = true
    override val allianceName: String = "BLUE ALLIANCE"
    override val validTagIds: IntRange = 38..45
}
