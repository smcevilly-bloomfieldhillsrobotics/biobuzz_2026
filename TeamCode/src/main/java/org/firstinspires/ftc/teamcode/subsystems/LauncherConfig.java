package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

/**
 * Pure Java @Config class.
 * FTC Dashboard's reflection and WebSocket deserialization natively supports
 * public static non-final Java fields without Kotlin companion object or bytecode metadata issues.
 */
@Config
public class LauncherConfig {
    public static double TARGET_VELOCITY = 1462.26;
    /** Right launcher motor (Nectar) base target velocity @ 56.0" into TIPPED_UP Hive */
    public static double NECTAR_TARGET_VELOCITY = 1462.26;
    /** Left launcher motor (Pollen) base target velocity @ 56.0" into TIPPED_UP Hive */
    public static double POLLEN_TARGET_VELOCITY = 1462.26;
    public static double BASE_DISTANCE_INCHES = 56.0;
    public static double VELOCITY_STEP_TICKS = 22.40;
    public static double DISTANCE_SCALE_STEP_INCHES = 10.0;
    public static double TIPPED_UP_TAG_HEIGHT_INCHES = 49.0;
    public static double TIPPED_DOWN_TAG_HEIGHT_INCHES = 35.5;
    public static double TIPPED_DOWN_VELOCITY_OFFSET_TICKS = 0.0;
    public static double P = 300.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 13.54;
    /** Independent Right-side (Nectar) motor velocity PIDF coefficients */
    public static double NECTAR_P = 300.0;
    public static double NECTAR_I = 0.0;
    public static double NECTAR_D = 0.0;
    public static double NECTAR_F = 13.54;
    /** Independent Left-side (Pollen) motor velocity PIDF coefficients */
    public static double POLLEN_P = 300.0;
    public static double POLLEN_I = 0.0;
    public static double POLLEN_D = 0.0;
    public static double POLLEN_F = 13.54;
    public static double SERVO_REST_POS = 0.50;
    public static double SERVO_LAUNCH_POS = 0.15;
    public static double INTAKE_FORWARD_POWER = 1.0;
    public static double SHOOTING_INTAKE_POWER = 1.0;
}
