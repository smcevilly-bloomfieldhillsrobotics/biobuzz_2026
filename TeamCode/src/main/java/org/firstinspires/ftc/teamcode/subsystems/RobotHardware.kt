/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode.subsystems

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.auto.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.pedropathing.revhub.drivetrains.Mecanum
import com.pedropathing.revhub.drivetrains.MecanumConfig
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver
import com.qualcomm.hardware.limelightvision.Limelight3A
import com.qualcomm.hardware.rev.RevBlinkinLedDriver
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit

/**
 * RobotHardware written in idiomatic Kotlin, featuring multi-name fallbacks 
 * for
 * motors, servos, Limelight, and GoBilda Pinpoint Odometry Computer.
 */
class RobotHardware {

    companion object {
        val FRONT_LEFT_DRIVE_NAMES = arrayOf("front_left_drive", "leftFront", "frontLeft", "motor0")
        val FRONT_RIGHT_DRIVE_NAMES = arrayOf("front_right_drive", "rightFront", "frontRight", "motor1")
        val BACK_LEFT_DRIVE_NAMES = arrayOf("back_left_drive", "leftRear", "backLeft", "motor2")
        val BACK_RIGHT_DRIVE_NAMES = arrayOf("back_right_drive", "rightRear", "backRight", "motor3")
        val INTAKE_NAMES = arrayOf("intake", "intake_motor", "intake1", "intake_1", "motor2")
        val INTAKE_2_NAMES = arrayOf("intake2", "intake_2", "intakeMotor2", "intake_motor_2", "motor5")
        // Nectar Launcher = Right Launcher (Motor 3 / Right)
        val NECTAR_LAUNCHER_NAMES = arrayOf("nectar_launcher", "nectarLauncher", "launcher", "launcher_motor", "motor3", "motor_3", "right_launcher", "rightLauncher")
        // Pollen Launcher = Left Launcher (Motor 4 / Left)
        val POLLEN_LAUNCHER_NAMES = arrayOf("pollen_launcher", "pollenLauncher", "launcher2", "launcher_motor_2", "motor4", "launcher_2", "left_launcher", "leftLauncher")
        val CAMERA_MOTOR_NAMES = arrayOf("camera_motor", "motor3", "motor_3", "cameraMotor", "pan_motor")
        val POLLEN_LAUNCHER_SERVO_NAMES = arrayOf("pollen_launcher_servo", "pollenLauncherServo", "left_launcher_servo", "leftLauncherServo", "left_intake_servo", "leftIntakeServo", "left_servo", "leftServo", "servo1", "servo3")
        val NECTAR_LAUNCHER_SERVO_NAMES = arrayOf("nectar_launcher_servo", "nectarLauncherServo", "right_launcher_servo", "rightLauncherServo", "right_intake_servo", "rightIntakeServo", "right_servo", "rightServo", "servo2", "servo4")
        val SCOOPER_SERVO_NAMES = arrayOf("scoop", "scooper", "scoop_servo", "scooper_servo", "scooperServo", "Scoop", "Scooper", "arm_servo", "armServo", "servo0", "servo5")
        val RGB_LIGHT_NAMES = arrayOf("light_aim", "lightAim", "rgb", "indicator", "light", "led", "blinkin")
        val BLINKIN_NAMES = arrayOf("light_aim", "lightAim", "blinkin", "blinkinLedDriver", "led", "lights", "rgb", "blinkin_led", "leds")
        val LIMELIGHT_NAMES = arrayOf("limelight", "limelight3a", "camera")
        val PINPOINT_NAMES = arrayOf("pinpoint", "odometry", "pinpoint_odom")
    }

    var frontLeftDrive: DcMotor? = null
    var frontRightDrive: DcMotor? = null
    var backLeftDrive: DcMotor? = null
    var backRightDrive: DcMotor? = null
    var intake: DcMotor? = null
    var intake2: DcMotor? = null
    var nectarLauncher: DcMotorEx? = null
    var pollenLauncher: DcMotorEx? = null
    var cameraMotor: DcMotor? = null
    var nectarLauncherServo: Servo? = null
    var pollenLauncherServo: Servo? = null
    var scooperServo: Servo? = null
    var aimLightServo: Servo? = null
    var blinkin: RevBlinkinLedDriver? = null

    // Single Unified Launcher aliases (Pollen motor is the canonical shared-shaft encoder)
    val launcherMotor: DcMotorEx? get() = pollenLauncher ?: nectarLauncher
    val launcher: DcMotorEx? get() = launcherMotor
    val launcher2: DcMotorEx? get() = nectarLauncher

    val launcherServo: Servo? get() = nectarLauncherServo ?: pollenLauncherServo
    val rightLauncherServo: Servo? get() = nectarLauncherServo
    val leftLauncherServo: Servo? get() = pollenLauncherServo
    val rightServo: Servo? get() = nectarLauncherServo
    val leftServo: Servo? get() = pollenLauncherServo
    var limelight: Limelight3A? = null
    var pinpoint: GoBildaPinpointDriver? = null

    fun init(hardwareMap: HardwareMap) {
        initAll(hardwareMap)
    }

    fun initAll(hardwareMap: HardwareMap) {
        initMecanumDrivetrain(hardwareMap)
        initIntakeAndLauncher(hardwareMap)
        initLimelight(hardwareMap)
        initPinpoint(hardwareMap)
    }

    fun initMecanumDrivetrain(hardwareMap: HardwareMap) {
        frontLeftDrive = tryGetMotor(hardwareMap, *FRONT_LEFT_DRIVE_NAMES)?.apply {
            direction = DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }

        frontRightDrive = tryGetMotor(hardwareMap, *FRONT_RIGHT_DRIVE_NAMES)?.apply {
            direction = DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }

        backLeftDrive = tryGetMotor(hardwareMap, *BACK_LEFT_DRIVE_NAMES)?.apply {
            direction = DcMotorSimple.Direction.REVERSE
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }

        backRightDrive = tryGetMotor(hardwareMap, *BACK_RIGHT_DRIVE_NAMES)?.apply {
            direction = DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }
    }

    /**
     * Centralized Pedro Pathing Mecanum Drivetrain factory.
     * Reuses motor instances, configurations, and directions defined in RobotHardware.
     */
    fun createPedroMecanum(hardwareMap: HardwareMap): Mecanum {
        if (frontLeftDrive == null || frontRightDrive == null || backLeftDrive == null || backRightDrive == null) {
            initMecanumDrivetrain(hardwareMap)
        }

        val flName = frontLeftDrive?.let { hardwareMap.getNamesOf(it).firstOrNull() } ?: FRONT_LEFT_DRIVE_NAMES[0]
        val frName = frontRightDrive?.let { hardwareMap.getNamesOf(it).firstOrNull() } ?: FRONT_RIGHT_DRIVE_NAMES[0]
        val blName = backLeftDrive?.let { hardwareMap.getNamesOf(it).firstOrNull() } ?: BACK_LEFT_DRIVE_NAMES[0]
        val brName = backRightDrive?.let { hardwareMap.getNamesOf(it).firstOrNull() } ?: BACK_RIGHT_DRIVE_NAMES[0]

        val config = MecanumConfig { c ->
            c.frontLeftName.set(flName)
            c.frontRightName.set(frName)
            c.backLeftName.set(blName)
            c.backRightName.set(brName)

            c.frontLeftDirection.set(frontLeftDrive?.direction ?: DcMotorSimple.Direction.FORWARD)
            c.frontRightDirection.set(frontRightDrive?.direction ?: DcMotorSimple.Direction.FORWARD)
            c.backLeftDirection.set(backLeftDrive?.direction ?: DcMotorSimple.Direction.REVERSE)
            c.backRightDirection.set(backRightDrive?.direction ?: DcMotorSimple.Direction.FORWARD)
        }

        return Mecanum(hardwareMap, config).apply {
            setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE)
        }
    }

    fun initIntakeAndLauncher(hardwareMap: HardwareMap, energizeServos: Boolean = true) {
        intake = tryGetMotor(hardwareMap, *INTAKE_NAMES)?.apply {
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }

        intake2 = tryGetMotor(hardwareMap, *INTAKE_2_NAMES)?.apply {
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }

        // Both launcher motors are mechanically coupled on the same flywheel shaft.
        // Run both in RUN_WITHOUT_ENCODER (FLOAT) so a single software velocity PIDF loop
        // driven solely by pollenLauncher's encoder sends identical power to both motors
        // without two REV Hub PIDF loops fighting each other.
        nectarLauncher = tryGetMotorEx(hardwareMap, *NECTAR_LAUNCHER_NAMES)?.apply {
            direction = DcMotorSimple.Direction.FORWARD
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }

        pollenLauncher = tryGetMotorEx(hardwareMap, *POLLEN_LAUNCHER_NAMES)?.apply {
            direction = DcMotorSimple.Direction.REVERSE
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.FLOAT
            mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
        }

        nectarLauncherServo = tryGetServo(hardwareMap, *NECTAR_LAUNCHER_SERVO_NAMES)
        pollenLauncherServo = tryGetServo(hardwareMap, *POLLEN_LAUNCHER_SERVO_NAMES)
        scooperServo = tryGetServo(hardwareMap, *SCOOPER_SERVO_NAMES)

        if (energizeServos) {
            energizeLauncherAndScooperServos()
        }

        // Initialize REV Digital / Servo-based Indicator Light (configured on servo port e.g. "light_aim")
        aimLightServo = tryGetServo(hardwareMap, *RGB_LIGHT_NAMES)

        // Initialize REV Blinkin LED Driver if configured as Blinkin
        for (name in BLINKIN_NAMES) {
            try {
                blinkin = hardwareMap[RevBlinkinLedDriver::class.java, name]?.apply {
                    setPattern(RevBlinkinLedDriver.BlinkinPattern.RED)
                }
                if (blinkin != null) break
            } catch (_: Exception) {}
        }
    }

    /**
     * Commands feeder and scooper servos to their safe rest/up positions.
     * Called during `INIT` in Autonomous, and deferred until `PLAY` (`onStartCommand`) in TeleOp
     * so automatic post-Auto TeleOp `INIT` causes zero servo movement during the transition period.
     */
    fun energizeLauncherAndScooperServos() {
        nectarLauncherServo?.position = 0.5
        pollenLauncherServo?.position = 0.15
        scooperServo?.position = 1.0
    }

    fun initLimelight(hardwareMap: HardwareMap) {
        cameraMotor = tryGetMotor(hardwareMap, *CAMERA_MOTOR_NAMES)?.apply {
            zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE
            mode = DcMotor.RunMode.RUN_USING_ENCODER
        }

        for (name in LIMELIGHT_NAMES) {
            try {
                limelight = hardwareMap[Limelight3A::class.java, name]
                if (limelight != null) {
                    limelight?.setPollRateHz(100)
                    limelight?.start()
                    limelight?.pipelineSwitch(0)
                    break
                }
            } catch (_: Exception) {
            }
        }
    }

    fun initPinpoint(hardwareMap: HardwareMap) {
        val pinpointNames = arrayOf(PedroConstants.PINPOINT_DEVICE_NAME) + PINPOINT_NAMES
        for (name in pinpointNames) {
            try {
                pinpoint = hardwareMap[GoBildaPinpointDriver::class.java, name]?.apply {
                    setOffsets(PedroConstants.X_POD_OFFSET_MM, PedroConstants.Y_POD_OFFSET_MM, DistanceUnit.MM)
                    if (PedroConstants.USE_CUSTOM_TICKS_PER_INCH) {
                        setEncoderResolution(PedroConstants.CUSTOM_TICKS_PER_INCH, DistanceUnit.INCH)
                    } else {
                        setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
                    }
                    setEncoderDirections(
                        PedroConstants.X_POD_DIRECTION,
                        PedroConstants.Y_POD_DIRECTION,
                    )
                }
                if (pinpoint != null) break
            } catch (_: Exception) {
            }
        }
    }

    private fun tryGetMotor(hardwareMap: HardwareMap, vararg names: String): DcMotor? {
        for (name in names) {
            try {
                val motor = hardwareMap[DcMotor::class.java, name]
                if (motor != null) return motor
            } catch (_: Exception) {
            }
        }
        return null
    }

    private fun tryGetMotorEx(hardwareMap: HardwareMap, vararg names: String): DcMotorEx? {
        for (name in names) {
            try {
                val motor = hardwareMap[DcMotorEx::class.java, name]
                if (motor != null) return motor
            } catch (_: Exception) {
            }
        }
        return null
    }

    private fun tryGetServo(hardwareMap: HardwareMap, vararg names: String): Servo? {
        for (name in names) {
            try {
                val servo = hardwareMap[Servo::class.java, name]
                if (servo != null) return servo
            } catch (_: Exception) {
            }
        }
        // Case-insensitive fallback through hardwareMap device mapping
        try {
            for (entry in hardwareMap.servo) {
                val deviceName = hardwareMap.getNamesOf(entry).firstOrNull() ?: ""
                for (target in names) {
                    if (deviceName.equals(target, ignoreCase = true)) {
                        return entry
                    }
                }
            }
        } catch (_: Exception) {
        }
        return null
    }

    private fun tryGetCRServo(hardwareMap: HardwareMap, vararg names: String): CRServo? {
        for (name in names) {
            try {
                val servo = hardwareMap[CRServo::class.java, name]
                if (servo != null) return servo
            } catch (_: Exception) {
            }
        }
        return null
    }
}
