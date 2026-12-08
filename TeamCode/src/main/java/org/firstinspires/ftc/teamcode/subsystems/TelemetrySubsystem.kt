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

import com.acmerobotics.dashboard.FtcDashboard
import com.acmerobotics.dashboard.config.Config
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry
import com.acmerobotics.dashboard.telemetry.TelemetryPacket
import org.firstinspires.ftc.robotcore.external.Telemetry
import java.util.Locale
import kotlin.math.abs
import kotlin.math.hypot

@Config
class TelemetrySubsystem(telemetry: Telemetry) {

    private val telemetry: Telemetry = if (telemetry is MultipleTelemetry) {
        telemetry
    } else {
        MultipleTelemetry(telemetry, FtcDashboard.getInstance().telemetry)
    }

    companion object {
        @JvmField var LIMELIGHT_IP = "http://limelight.local:5800"
        @JvmField var PANELS_PROXY_URL = "http://192.168.43.1:5801"
        /** Minimum interval between Driver Station & Dashboard telemetry refreshes (40ms = 25Hz). */
        @JvmField var TELEMETRY_INTERVAL_MS = 40L
    }

    fun publishBioBuzzTeleopData(
        fieldCentric: Boolean,
        intakeLauncher: IntakeLauncherSubsystem,
        odometry: OdometrySubsystem,
        aprilTag: LimelightAimingSubsystem.AprilTagTarget?,
        flPower: Double,
        frPower: Double,
        blPower: Double,
        brPower: Double,
        nectarLauncherVel: Double,
        pollenLauncherVel: Double,
        rightServoPos: Double = 0.0,
        leftServoPos: Double = 0.0,
        effectiveDistanceInches: Double? = null
    ) {
        val activeDistance = effectiveDistanceInches ?: aprilTag?.horizontalDistanceInches
        val activeTagHeight = aprilTag?.avgTagHeightInches
        val distForScale = if (activeDistance != null && activeDistance > 0.0) activeDistance else 0.0
        val targetNectarVel = if (intakeLauncher.currentNectarTargetVelocity > 0.0) {
            intakeLauncher.currentNectarTargetVelocity
        } else {
            IntakeLauncherSubsystem.getDistanceScaledVelocity(
                IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
                distForScale,
                activeTagHeight
            )
        }
        val targetPollenVel = if (intakeLauncher.currentPollenTargetVelocity > 0.0) {
            intakeLauncher.currentPollenTargetVelocity
        } else {
            IntakeLauncherSubsystem.getDistanceScaledVelocity(
                IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
                distForScale,
                activeTagHeight
            )
        }

        val packet = TelemetryPacket()
        packet.put("Drive Mode", if (fieldCentric) "Field-Centric" else "Robot-Centric")
        packet.put("Launcher Velocity", nectarLauncherVel)
        packet.put("Launcher Target", targetNectarVel)
        packet.put("Nectar (Right) Velocity", nectarLauncherVel)
        packet.put("Nectar (Right) Target", targetNectarVel)
        packet.put("Pollen (Left) Velocity", pollenLauncherVel)
        packet.put("Pollen (Left) Target", targetPollenVel)
        packet.put("Intake Power", intakeLauncher.intakePower)
        packet.put("FL Power", flPower)
        packet.put("FR Power", frPower)
        packet.put("BL Power", blPower)
        packet.put("BR Power", brPower)

        packet.put("Right Servo Pos", rightServoPos)
        packet.put("Left Servo Pos", leftServoPos)

        if (aprilTag != null && aprilTag.isValid) {
            packet.put("AprilTag ID", aprilTag.id)
            packet.put("AprilTag Distance (in)", aprilTag.distanceInches)
            packet.put("AprilTag 3D Dist (in)", aprilTag.distanceInches)
            packet.put("AprilTag Horiz Dist (in)", aprilTag.horizontalDistanceInches)
            packet.put("Hive Cell State", aprilTag.hiveState.name)
            aprilTag.mt1HorizontalDistanceInches?.let { packet.put("MT1 Horiz Dist (in)", it) }
            aprilTag.mt1HiveTiltDegrees?.let { packet.put("MT1 Hive Tilt (deg)", it) }
            aprilTag.avgTagHeightInches?.let {
                packet.put("AprilTag Floor Height (in)", it)
            }
            packet.put("AprilTag Offset (°)", aprilTag.txDegrees)
        }

        packet.put("Launcher P", IntakeLauncherSubsystem.NECTAR_P)
        packet.put("Launcher I", IntakeLauncherSubsystem.NECTAR_I)
        packet.put("Launcher D", IntakeLauncherSubsystem.NECTAR_D)
        packet.put("Launcher F", IntakeLauncherSubsystem.NECTAR_F)
        packet.put("Nectar P", IntakeLauncherSubsystem.NECTAR_P)
        packet.put("Nectar I", IntakeLauncherSubsystem.NECTAR_I)
        packet.put("Nectar D", IntakeLauncherSubsystem.NECTAR_D)
        packet.put("Nectar F", IntakeLauncherSubsystem.NECTAR_F)
        packet.put("Pollen P", IntakeLauncherSubsystem.POLLEN_P)
        packet.put("Pollen I", IntakeLauncherSubsystem.POLLEN_I)
        packet.put("Pollen D", IntakeLauncherSubsystem.POLLEN_D)
        packet.put("Pollen F", IntakeLauncherSubsystem.POLLEN_F)

        odometry.writeOverlayToPacket(packet)
        FtcDashboard.getInstance().sendTelemetryPacket(packet)

        telemetry.addData("--- BioBuzz Mecanum Teleop (Pedro) ---", "")
        telemetry.addData("Drive Mode", "Robot-Centric (Fixed)")
        telemetry.addData("Motors (FL, FR, BL, BR)", "%.2f, %.2f, %.2f, %.2f", flPower, frPower, blPower, brPower)
        telemetry.addData("Controls", "LT (GP1/GP2): Auto-Aim | A: Spin Up | RT: Shoot | RB: Intake | LB: Reverse/Unjam")
        telemetry.addData("Nectar Launcher (Right)", "%.1f ticks/sec (Target: %.0f | Latch: %s)", nectarLauncherVel, targetNectarVel, if (intakeLauncher.isNectarFiringLatched) "OPEN" else "REST")
        telemetry.addData("Pollen Launcher (Left)", "%.1f ticks/sec (Target: %.0f | Latch: %s)", pollenLauncherVel, targetPollenVel, if (intakeLauncher.isPollenFiringLatched) "OPEN" else "REST")
        addLauncherPidfTelemetryLines()
        telemetry.addData("Right Servo Pos", "%.2f (Rest: %.2f, Launch: %.2f)", rightServoPos, IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION, IntakeLauncherSubsystem.RIGHT_SERVO_LAUNCH_POSITION)
        telemetry.addData("Left Servo Pos", "%.2f (Rest: %.2f, Launch: %.2f)", leftServoPos, IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION, IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION)
        val scooperHwConnected = intakeLauncher.robot.scooperServo != null
        val lightHwConnected = intakeLauncher.robot.aimLightServo != null
        telemetry.addData(
            "Scooper Pos",
            "%.2f (Up: %.2f, Down: %.2f) [%s]",
            intakeLauncher.scooperPosition,
            IntakeLauncherSubsystem.SCOOPER_UP_POSITION,
            IntakeLauncherSubsystem.SCOOPER_DOWN_POSITION,
            if (scooperHwConnected) "OK" else "NOT FOUND IN CONFIG!"
        )
        telemetry.addData(
            "RGB Aim Light",
            "Pos: %.3f [%s]",
            intakeLauncher.robot.aimLightServo?.position ?: 0.0,
            if (lightHwConnected) "OK" else "NOT FOUND IN CONFIG ('light_aim')!"
        )
        telemetry.addData("Intake Power", "%.2f", intakeLauncher.intakePower)

        if (activeDistance != null && activeDistance > 0.0) {
            val tagStr = if (aprilTag != null && aprilTag.id >= 0) "#${aprilTag.id}" else "Lock"
            val offsetStr = if (aprilTag != null) String.format(Locale.US, "%.1f°", aprilTag.txDegrees) else "N/A"
            val stateStr = aprilTag?.hiveState?.name ?: "TIPPED_UP"
            val slant3dStr = if (aprilTag != null && aprilTag.distanceInches > 0.0) {
                String.format(Locale.US, "%.1f in", aprilTag.distanceInches)
            } else {
                "N/A"
            }
            telemetry.addData(
                "Limelight Target",
                "%s [%s] | 3D Dist: %s | Horiz Dist: %.1f in | Offset: %s",
                tagStr,
                stateStr,
                slant3dStr,
                activeDistance,
                offsetStr
            )
        } else {
            telemetry.addData("Limelight Target", "No Target Detected")
        }

        telemetry.addData("--- Odometry (Pinpoint / Pedro) ---", "")
        telemetry.addData("X Position (in)", "%.2f", odometry.posX)
        telemetry.addData("Y Position (in)", "%.2f", odometry.posY)
        telemetry.addData("Heading (deg)", "%.2f", odometry.heading)
        telemetry.update()
    }

    fun publishAutoData(
        opModeName: String,
        currentStep: String,
        intakeLauncher: IntakeLauncherSubsystem,
        poseX: Double,
        poseY: Double,
        headingDeg: Double,
        aprilTag: LimelightAimingSubsystem.AprilTagTarget?,
        aprilTagFound: Boolean,
        nectarLauncherVel: Double,
        pollenLauncherVel: Double,
        rightServoPos: Double = 0.0,
        leftServoPos: Double = 0.0
    ) {
        val distForAutoScale = if (aprilTag != null && aprilTag.horizontalDistanceInches > 0.0) {
            aprilTag.horizontalDistanceInches
        } else 0.0
        val targetNectarVel = if (intakeLauncher.currentNectarTargetVelocity > 0.0) {
            intakeLauncher.currentNectarTargetVelocity
        } else {
            IntakeLauncherSubsystem.getDistanceScaledVelocity(
                IntakeLauncherSubsystem.NECTAR_TARGET_VELOCITY,
                distForAutoScale,
                aprilTag?.avgTagHeightInches
            )
        }
        val targetPollenVel = if (intakeLauncher.currentPollenTargetVelocity > 0.0) {
            intakeLauncher.currentPollenTargetVelocity
        } else {
            IntakeLauncherSubsystem.getDistanceScaledVelocity(
                IntakeLauncherSubsystem.POLLEN_TARGET_VELOCITY,
                distForAutoScale,
                aprilTag?.avgTagHeightInches
            )
        }

        val nectarAtSpeed = nectarLauncherVel >= (targetNectarVel - IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS)
        val pollenAtSpeed = pollenLauncherVel >= (targetPollenVel - IntakeLauncherSubsystem.MIN_VELOCITY_TOLERANCE_TICKS)
        val launcherAtSpeed = nectarAtSpeed && pollenAtSpeed

        val packet = TelemetryPacket()
        packet.put("Step", currentStep)
        packet.put("X", poseX)
        packet.put("Y", poseY)
        packet.put("Heading (deg)", headingDeg)
        packet.put("AprilTag Found", aprilTagFound)
        packet.put("Launcher Velocity", nectarLauncherVel)
        packet.put("Launcher Target", targetNectarVel)
        packet.put("Nectar (Right) Velocity", nectarLauncherVel)
        packet.put("Nectar (Right) Target", targetNectarVel)
        packet.put("Pollen (Left) Velocity", pollenLauncherVel)
        packet.put("Pollen (Left) Target", targetPollenVel)
        packet.put("Launcher At Speed", launcherAtSpeed)
        packet.put("Right Servo Pos", rightServoPos)
        packet.put("Left Servo Pos", leftServoPos)
        packet.put("Intake Power", intakeLauncher.intakePower)

        if (aprilTag != null && aprilTag.isValid) {
            packet.put("AprilTag ID", aprilTag.id)
            packet.put("AprilTag Distance (in)", aprilTag.distanceInches)
            packet.put("AprilTag Offset (°)", aprilTag.txDegrees)
            val distToHive = hypot(72.0 - poseX, 72.0 - poseY)
            packet.put("Dist to Hive Center (in)", distToHive)
        }

        val fieldOverlay = packet.fieldOverlay()
        fieldOverlay.setStroke("#F59E0B")
        fieldOverlay.setStrokeWidth(2)
        
        // FTC Dashboard coordinates: (0,0) is center, +X goes UP, +Y goes LEFT
        // Pedro Pathing coordinates: (0,0) is bottom-left, +X goes UP, +Y goes RIGHT
        // We need to map Pedro (X, Y) to FTC Dashboard (-Y + 72, X - 72)
        val drawX = poseX - 72.0
        val drawY = 72.0 - poseY
        val drawHeading = Math.toRadians(headingDeg) - Math.PI / 2.0 

        fieldOverlay.strokeCircle(drawX, drawY, 9.0)
        
        val length = 12.0
        fieldOverlay.strokeLine(
            drawX,
            drawY,
            drawX + length * Math.cos(drawHeading),
            drawY + length * Math.sin(drawHeading)
        )

        FtcDashboard.getInstance().sendTelemetryPacket(packet)

        telemetry.addData("--- $opModeName ---", "")
        telemetry.addData("Step", currentStep)
        telemetry.addData("X Position (in)", "%.2f", poseX)
        telemetry.addData("Y Position (in)", "%.2f", poseY)
        telemetry.addData("Heading (deg)", "%.2f", headingDeg)
        telemetry.addData("AprilTag Found", aprilTagFound)
        
        telemetry.addData(
            "Nectar (Right) / Pollen (Left)",
            "N: %.0f/%.0f [%s] | P: %.0f/%.0f [%s]",
            nectarLauncherVel, targetNectarVel, if (nectarAtSpeed) "READY" else "SPIN",
            pollenLauncherVel, targetPollenVel, if (pollenAtSpeed) "READY" else "SPIN"
        )
        addLauncherPidfTelemetryLines()
        telemetry.addData("Right Servo Pos", "%.2f (Rest: %.2f, Launch: %.2f)", rightServoPos, IntakeLauncherSubsystem.RIGHT_SERVO_REST_POSITION, IntakeLauncherSubsystem.RIGHT_SERVO_LAUNCH_POSITION)
        telemetry.addData("Left Servo Pos", "%.2f (Rest: %.2f, Launch: %.2f)", leftServoPos, IntakeLauncherSubsystem.LEFT_SERVO_REST_POSITION, IntakeLauncherSubsystem.LEFT_SERVO_LAUNCH_POSITION)
        val scooperHwConnected = intakeLauncher.robot.scooperServo != null
        val lightHwConnected = intakeLauncher.robot.aimLightServo != null
        telemetry.addData(
            "Scooper Pos",
            "%.2f (Up: %.2f, Down: %.2f) [%s]",
            intakeLauncher.scooperPosition,
            IntakeLauncherSubsystem.SCOOPER_UP_POSITION,
            IntakeLauncherSubsystem.SCOOPER_DOWN_POSITION,
            if (scooperHwConnected) "OK" else "NOT FOUND IN CONFIG!"
        )
        telemetry.addData(
            "RGB Aim Light",
            "Pos: %.3f [%s]",
            intakeLauncher.robot.aimLightServo?.position ?: 0.0,
            if (lightHwConnected) "OK" else "NOT FOUND IN CONFIG ('light_aim')!"
        )
        telemetry.addData("Intake Power", "%.2f", intakeLauncher.intakePower)

        if (aprilTag != null && aprilTag.isValid) {
            val tagStr = if (aprilTag.id >= 0) "#${aprilTag.id}" else "Lock"
            val distToHive = hypot(72.0 - poseX, 72.0 - poseY)
            telemetry.addData("Limelight AprilTag", "%s | Distance: %.1f in | Offset: %.1f°", tagStr, aprilTag.distanceInches, aprilTag.txDegrees)
            telemetry.addData("Dist to Hive Center", "%.1f inches", distToHive)
        } else {
            telemetry.addData("Limelight AprilTag", "No AprilTag Target Detected")
        }

        telemetry.update()
    }

    fun publishInitStatus(isInitialized: Boolean) {
        telemetry.addData("Camera Init Status", if (isInitialized) "SUCCESS (Connected)" else "FAILED")
        telemetry.addData("Stream URL", LIMELIGHT_IP)
        telemetry.update()
    }

    fun publishLoopData(aimingSubsystem: LimelightAimingSubsystem) {
        val packet = TelemetryPacket()
        packet.put("Panels Limelight Proxy Port", PANELS_PROXY_URL)
        packet.put("Stream URL", "$LIMELIGHT_IP/stream.mjpg")

        val initialized = aimingSubsystem.isInitialized
        telemetry.addData("1. Camera Initialized", if (initialized) "YES" else "NO")
        packet.put("Camera Initialized", if (initialized) 1 else 0)

        if (!initialized) {
            telemetry.addData("Error", "Limelight is NOT plugged in or not responding!")
            telemetry.update()
            FtcDashboard.getInstance().sendTelemetryPacket(packet)
            return
        }

        aimingSubsystem.limelight?.status?.let { status ->
            telemetry.addData("LL FPS", "%d", status.fps.toInt())
            telemetry.addData("LL CPU Usage", "%.1f%%", status.cpu)
            packet.put("LL FPS", status.fps.toInt())
            packet.put("LL CPU %", status.cpu)
        }

        val target = aimingSubsystem.getBestAprilTag()
        if (target != null && target.isValid) {
            telemetry.addData("2. Target Status", "Tag #${target.id} DETECTED")
            telemetry.addData("Offset (tx)", "%.2f deg", target.txDegrees)
            telemetry.addData("Distance", "%.1f in", target.distanceInches)

            packet.put("Target Status", "Tag #${target.id} DETECTED")
            packet.put("AprilTag ID", target.id)
            packet.put("AprilTag Offset (°)", target.txDegrees)
            packet.put("AprilTag Distance (in)", target.distanceInches)
        } else {
            telemetry.addData("2. Target Status", "No Target Detected")
            packet.put("Target Status", "SEARCHING")
        }

        FtcDashboard.getInstance().sendTelemetryPacket(packet)
        telemetry.update()
    }

    private fun addLauncherPidfTelemetryLines() {
        val samePidf =
            abs(IntakeLauncherSubsystem.NECTAR_P - IntakeLauncherSubsystem.POLLEN_P) < 1e-3 &&
                abs(IntakeLauncherSubsystem.NECTAR_I - IntakeLauncherSubsystem.POLLEN_I) < 1e-4 &&
                abs(IntakeLauncherSubsystem.NECTAR_D - IntakeLauncherSubsystem.POLLEN_D) < 1e-4 &&
                abs(IntakeLauncherSubsystem.NECTAR_F - IntakeLauncherSubsystem.POLLEN_F) < 1e-3

        if (samePidf) {
            telemetry.addData(
                "Launcher PIDF (Both)",
                "P: %.1f | I: %.2f | D: %.2f | F: %.2f",
                IntakeLauncherSubsystem.NECTAR_P,
                IntakeLauncherSubsystem.NECTAR_I,
                IntakeLauncherSubsystem.NECTAR_D,
                IntakeLauncherSubsystem.NECTAR_F
            )
        } else {
            telemetry.addData(
                "Nectar PIDF (Right)",
                "P: %.1f | I: %.2f | D: %.2f | F: %.2f",
                IntakeLauncherSubsystem.NECTAR_P,
                IntakeLauncherSubsystem.NECTAR_I,
                IntakeLauncherSubsystem.NECTAR_D,
                IntakeLauncherSubsystem.NECTAR_F
            )
            telemetry.addData(
                "Pollen PIDF (Left)",
                "P: %.1f | I: %.2f | D: %.2f | F: %.2f",
                IntakeLauncherSubsystem.POLLEN_P,
                IntakeLauncherSubsystem.POLLEN_I,
                IntakeLauncherSubsystem.POLLEN_D,
                IntakeLauncherSubsystem.POLLEN_F
            )
        }
    }
}
