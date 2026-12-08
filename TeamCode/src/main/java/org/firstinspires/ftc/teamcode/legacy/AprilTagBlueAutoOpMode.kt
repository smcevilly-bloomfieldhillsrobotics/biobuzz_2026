package org.firstinspires.ftc.teamcode.legacy

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*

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