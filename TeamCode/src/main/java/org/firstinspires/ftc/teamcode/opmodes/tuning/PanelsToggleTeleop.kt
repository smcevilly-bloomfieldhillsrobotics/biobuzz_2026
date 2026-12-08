package org.firstinspires.ftc.teamcode.opmodes.tuning

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp

/**
 * Utility TeleOp to easily toggle Panels Dashboard (http://192.168.43.1:8001) enabled/disabled.
 */
@TeleOp(name = "Panels Dashboard Toggle", group = "Panels")
class PanelsToggleTeleop : LinearOpMode() {

    override fun runOpMode() {
        telemetry.addData("Panels Status", if (CustomPanelsConfig.isPanelsDisabled) "DISABLED" else "ENABLED")
        telemetry.addData("Instruction", "Press A to Enable, B to Disable")
        telemetry.update()

        waitForStart()

        while (opModeIsActive()) {
            if (gamepad1.a) {
                CustomPanelsConfig.isPanelsDisabled = false
            } else if (gamepad1.b) {
                CustomPanelsConfig.isPanelsDisabled = true
            }

            telemetry.addData("Panels Dashboard", if (CustomPanelsConfig.isPanelsDisabled) "DISABLED" else "ENABLED")
            telemetry.addData("Controls", "Press A: Enable | Press B: Disable")
            telemetry.update()
            sleep(50)
        }
    }
}
