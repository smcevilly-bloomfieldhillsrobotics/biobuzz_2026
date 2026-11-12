package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.eventloop.opmode.Disabled
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp

/**
 * Utility TeleOp to easily toggle Panels Dashboard (http://192.168.43.1:8001) enabled/disabled.
 */
@Disabled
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
