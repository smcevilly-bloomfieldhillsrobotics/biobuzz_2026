package org.firstinspires.ftc.teamcode

import com.acmerobotics.dashboard.config.Config
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection

/**
 * Pedro Pathing 3.0 Centralized Tuning Constants for Mecanum Drivetrain & Pinpoint Odometry.
 * Tunable live via FTC Dashboard (http://192.168.43.1:8080/dash).
 */
@Config
object PedroConstants {

    // --- Robot Dimensions & Chassis Geometry ---
    @JvmField var ROBOT_WIDTH_INCHES = 17.75  // Lateral width: 17.75" (half-width = 8.875")
    @JvmField var ROBOT_LENGTH_INCHES = 16.5  // Longitudinal length: 16.5" (half-length = 8.25")
    @JvmField var TRACK_WIDTH_INCHES = 15.0
    @JvmField var WHEEL_BASE_INCHES = 13.5
    @JvmField var MAX_FORWARD_VELOCITY = 75.0 // in/sec (measured from Forward Tuner)
    @JvmField var MAX_STRAFE_VELOCITY = 65.0 // in/sec (measured from Lateral Tuner)
    @JvmField var MAX_ANGULAR_VELOCITY = 3.14 // rad/sec (measured from Turn Tuner)

    // --- Pinpoint Odometry Configuration ---
    @JvmField var PINPOINT_DEVICE_NAME = "odometry"
    
    // Encoder Pod Directions
    @JvmField var X_POD_DIRECTION = EncoderDirection.REVERSED
    @JvmField var Y_POD_DIRECTION = EncoderDirection.FORWARD

    // Custom Odometry Encoder Resolution / Ticks Per Unit
    // Default goBILDA 4-Bar Pod resolution is ~336.878 ticks/inch (13.2629 ticks/mm)
    @JvmField var USE_CUSTOM_TICKS_PER_INCH = false
    @JvmField var CUSTOM_TICKS_PER_INCH = 336.878

    // Pinpoint Odometry Pod Offsets (Measured from physical robot layout)
    // Robot is 17.75" wide by 16.5" long.
    // In goBILDA Pinpoint conventions:
    // X Pod Offset = lateral distance perpendicular to forward direction (+left / -right) = +8.0 inches (+203.2 mm)
    // Y Pod Offset = longitudinal distance perpendicular to strafe direction (+front / -rear) = -1.5 inches (-38.1 mm)
    @JvmField var X_POD_OFFSET_INCHES = 8.0
    @JvmField var Y_POD_OFFSET_INCHES = -1.5
    @JvmField var X_POD_OFFSET_MM = 203.2 // +203.2 mm (8.0" left of center)
    @JvmField var Y_POD_OFFSET_MM = -38.1 // -38.1 mm (1.5" back from center)

    // Pinpoint Computer physical mounting position on chassis:
    @JvmField var PINPOINT_MOUNT_X_INCHES = 0.0  // Center laterally (X = 0)
    @JvmField var PINPOINT_MOUNT_Y_INCHES = -7.0 // Near rear of frame (Frame rear is Y = -8.25")

    // --- Path Follower PIDF Feedback Gains ---
    @JvmField var TRANSLATIONAL_P = 0.065
    @JvmField var TRANSLATIONAL_I = 0.000
    @JvmField var TRANSLATIONAL_D = 0.005

    @JvmField var HEADING_P = 0.700
    @JvmField var HEADING_I = 0.000
    @JvmField var HEADING_D = 0.040

    // Autonomous driving power limit (increased for fast, crisp movements)
    @JvmField var MAX_AUTO_POWER = 0.85
}
