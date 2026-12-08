package org.firstinspires.ftc.teamcode.opmodes.auto

import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.qualcomm.robotcore.eventloop.opmode.Autonomous

/**
 * Blue Alliance Competition Autonomous:
 * Locks [AutoConfig.alliance] to [AllianceColor.BLUE] while retaining all D-Pad route/cycle
 * configuration options, and statically preselects `"BioBuzz Teleop - BLUE ALLIANCE"` on the
 * Driver Station at selection time.
 */
@Autonomous(
    name = AutoTeleOpPreselector.BLUE_AUTO_NAME,
    group = AutoTeleOpPreselector.COMPETITION_GROUP,
    preselectTeleOp = AutoTeleOpPreselector.BLUE_TELEOP_NAME
)
class UniversalBlueAutoOpMode : UniversalAutoOpMode(AllianceColor.BLUE)
