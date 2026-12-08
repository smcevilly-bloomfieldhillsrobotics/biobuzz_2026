package org.firstinspires.ftc.teamcode.legacy

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*

import com.qualcomm.robotcore.eventloop.opmode.Autonomous

/**
 * Autonomous OpMode that checks for a Red AprilTag (IDs 31-37).
 */
import com.qualcomm.robotcore.eventloop.opmode.Disabled

@Disabled
@Autonomous(name = "Red Garden", group = "Autonomous", preselectTeleOp = AutoTeleOpPreselector.RED_TELEOP_NAME)
class AprilTagRedAutoOpMode : AprilTagBaseAutoOpMode() {
    override val validTagIds: IntRange = 30..37
}