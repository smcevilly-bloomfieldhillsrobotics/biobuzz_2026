package org.firstinspires.ftc.teamcode.opmodes.auto

import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.qualcomm.robotcore.eventloop.opmode.Autonomous

/**
 * Red Alliance Competition Autonomous:
 * Locks [AutoConfig.alliance] to [AllianceColor.RED] while retaining all D-Pad route/cycle
 * configuration options, and statically preselects `"BioBuzz Teleop - RED ALLIANCE"` on the
 * Driver Station at selection time.
 */
@Autonomous(
    name = AutoTeleOpPreselector.RED_AUTO_NAME,
    group = AutoTeleOpPreselector.COMPETITION_GROUP,
    preselectTeleOp = AutoTeleOpPreselector.RED_TELEOP_NAME
)
class UniversalRedAutoOpMode : UniversalAutoOpMode(AllianceColor.RED)
