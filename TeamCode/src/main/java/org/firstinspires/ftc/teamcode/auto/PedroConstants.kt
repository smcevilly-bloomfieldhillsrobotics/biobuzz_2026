package org.firstinspires.ftc.teamcode.auto

import org.firstinspires.ftc.teamcode.opmodes.auto.*
import org.firstinspires.ftc.teamcode.opmodes.teleop.*
import org.firstinspires.ftc.teamcode.opmodes.tuning.*
import org.firstinspires.ftc.teamcode.subsystems.*
import org.firstinspires.ftc.teamcode.vision.*
import org.firstinspires.ftc.teamcode.legacy.*

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection

/**
 * Pedro Pathing 3.0 Centralized Tuning Constants for Mecanum Drivetrain & Pinpoint Odometry.
 * Tunable live via FTC Dashboard (http://192.168.43.1:8080/dash).
 */
@Config
object PedroConstants {

    // --- Robot Dimensions & Chassis Geometry ---
    @JvmField var ROBOT_WIDTH_INCHES = 17.5   // Lateral width: 17.5" (half-width = 8.75")
    @JvmField var ROBOT_LENGTH_INCHES = 16.75 // Longitudinal length: 16.75" (half-length = 8.375")
    @JvmField var TRACK_WIDTH_INCHES = 16.0
    @JvmField var WHEEL_BASE_INCHES = 12.283
    @JvmField var MAX_FORWARD_VELOCITY = 75.0 // in/sec (measured from Forward Tuner)
    @JvmField var MAX_STRAFE_VELOCITY = 65.0 // in/sec (measured from Lateral Tuner)
    @JvmField var MAX_ANGULAR_VELOCITY = 3.14 // rad/sec (measured from Turn Tuner)

    // --- Pinpoint Odometry Configuration ---
    @JvmField var PINPOINT_DEVICE_NAME = "odometry"
    
    // Encoder Pod Directions
    @JvmField var X_POD_DIRECTION = EncoderDirection.REVERSED
    @JvmField var Y_POD_DIRECTION = EncoderDirection.FORWARD

    // Custom Odometry Encoder Resolution / Ticks Per Unit
    // Common Pod Presets:
    // - goBILDA 4-Bar Pod: ~336.878 ticks/inch (13.2629 ticks/mm)
    // - goBILDA Swingarm Pod: ~505.317 ticks/inch (19.8944 ticks/mm)
    // - REV Through-Bore (35mm wheel): ~1892.42 ticks/inch
    // - REV Through-Bore (48mm wheel): ~1380.89 ticks/inch
    // Formula to adjust: New Ticks = Current Ticks * (Odometry Reported Distance / Actual Measured Distance)
    @JvmField var USE_CUSTOM_TICKS_PER_INCH = true
    @JvmField var CUSTOM_TICKS_PER_INCH = 505.317

    // Pinpoint Odometry Pod Offsets (Single canonical source of truth in inches & mm):
    // X Pod (Forward pod): +8.00" (+203.20 mm) left of chassis centerline
    // Y Pod (Strafe pod):  -1.75" (-44.45 mm) rear of chassis centerline
    @JvmField var X_POD_OFFSET_INCHES = 8.0
    @JvmField var Y_POD_OFFSET_INCHES = -1.75
    @JvmField var X_POD_OFFSET_MM = 203.2
    @JvmField var Y_POD_OFFSET_MM = -44.45

    // Pinpoint Computer physical mounting position on chassis:
    @JvmField var PINPOINT_MOUNT_X_INCHES = 0.5  // 0.5" left of center line
    @JvmField var PINPOINT_MOUNT_Y_INCHES = -7.5 // 7.5" rear of center (flush with back of 17" chassis)

    // --- Path Follower PIDF Feedback Gains ---
    @JvmField var TRANSLATIONAL_P = 0.065
    @JvmField var TRANSLATIONAL_I = 0.000
    @JvmField var TRANSLATIONAL_D = 0.005

    @JvmField var HEADING_P = 0.700
    @JvmField var HEADING_I = 0.000
    @JvmField var HEADING_D = 0.040

    // Autonomous driving power limit (full 1.0 authority for maximum straightaway speed)
    @JvmField var MAX_AUTO_POWER = 1.0
}
