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
    public static double P = 300.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 13.54;
    public static double SERVO_REST_POS = 0.50;
    public static double SERVO_LAUNCH_POS = 0.15;
}
