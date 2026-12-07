package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/**
 * Pure Java @Config class.
 * FTC Dashboard's reflection and WebSocket deserialization natively supports
 * public static non-final Java fields without Kotlin companion object or bytecode metadata issues.
 */
@Config
public class LauncherConfig {
    public static double TARGET_VELOCITY = 1450.0;
    public static double BASE_DISTANCE_INCHES = 56.0;
    public static double VELOCITY_STEP_TICKS = 25.0;
    public static double DISTANCE_SCALE_STEP_INCHES = 10.0;
    public static boolean USE_TIP_HEIGHT_BOOST = true;
    public static double FLAT_HIVE_TAG_HEIGHT_INCHES = 42.32;
    public static double TIP_HEIGHT_DEADBAND_INCHES = 0.75;
    public static double TIP_HEIGHT_VELOCITY_SLOPE_TICKS_PER_IN = 12.0;
    public static double P = 300.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 13.54;
    public static double SERVO_REST_POS = 0.50;
    public static double SERVO_LAUNCH_POS = 0.15;
    public static double INTAKE_FORWARD_POWER = 1.0;
    public static double SHOOTING_INTAKE_POWER = 0.55;
}
