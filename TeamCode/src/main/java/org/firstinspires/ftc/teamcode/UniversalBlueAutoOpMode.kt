package org.firstinspires.ftc.teamcode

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
