package org.firstinspires.ftc.teamcode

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
