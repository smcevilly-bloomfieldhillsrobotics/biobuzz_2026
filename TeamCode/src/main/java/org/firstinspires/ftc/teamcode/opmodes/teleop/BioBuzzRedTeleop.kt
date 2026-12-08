package org.firstinspires.ftc.teamcode.opmodes.teleop

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.qualcomm.robotcore.eventloop.opmode.TeleOp

/**
 * Red Alliance TeleOp OpMode:
 * Exclusively recognizes Red alliance AprilTags (IDs 30-37).
 * Strictly ignores upside-down tags and all Blue alliance tags.
 * Auto-Aim (Hold LT on Gamepad 1 or 2) locks onto Red tags.
 */
@TeleOp(name = "BioBuzz Teleop - RED ALLIANCE", group = "Competition")
class BioBuzzRedTeleop : BioBuzzBaseTeleop() {
    override val isBlueAlliance: Boolean = false
    override val allianceName: String = "RED ALLIANCE"
    override val validTagIds: IntRange = 30..37
}
