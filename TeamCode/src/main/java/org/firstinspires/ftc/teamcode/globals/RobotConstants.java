package org.firstinspires.ftc.teamcode.globals;

import com.acmerobotics.dashboard.config.Config;

@Config
public class RobotConstants {
    // Intake and Out take
    public static final double IN_POWER = 1;
    public static final double OUT_POWER = -1;
    //Gate
    public static final double GATE_OPEN = 0.34;
    public static final double GATE_CLOSED = 0.46;
    //Butterfly
    public static final double DEPLOY_BUTTERFLY1 = 0.24;
    public static final double IDLE_BUTTERFLY1 = 0.45;
    public static final double DEPLOY_BUTTERFLY2 = 0.125;
    public static final double IDLE_BUTTERFLY2 = 0;
    // Shooter (SHOOTER_VELOCITY is the fixed fallback used before the robot is localized)
    public static final double SHOOTER_VELOCITY = 1420;
    public static final double P = 76.5;
    public static final double I = 0;
    public static final double D = 0;
    public static final double F = 50;
    public static double NOMINAL_VOLTAGE = 10.51;   // battery voltage P and F were tuned at
    // Flywheel regression: velocity = INTERCEPT + SLOPE * distance (non-final so Dashboard can tune them)
    public static double FLYWHEEL_VEL_INTERCEPT = 1125.02;
    public static double FLYWHEEL_VEL_SLOPE = 6.4219;
    public static double FLYWHEEL_MIN_VELOCITY = 1300;
    public static double FLYWHEEL_MAX_VELOCITY = 1800;
    public static double FLYWHEEL_TRIM_STEP = 10;   // tps per trim press
    // Hood
    public static final double HOOD_POSITION = 0.43;
    // Turret
    public static double TURRET_CENTER_POS = 0.65;   // facing straight ahead
    public static double TURRET_BACK_POS = 0.27;     // facing backward, reached by turning LEFT
    public static double TURRET_MIN_POS = 0.145;     // furthest LEFT
    public static double TURRET_MAX_POS = 0.775;     // furthest RIGHT
    public static boolean TURRET_SERVO2_MIRRORED = false;
    public static boolean TURRET_SERVO3_MIRRORED = false;
    public static double TURRET_OFFSET_FORWARD = 0.0;
    public static double TURRET_OFFSET_LEFT = 0.0;
    // Field (inches, (0,0) = bottom-left corner)
    public static double FIELD_SIZE = 141.5;
    public static double ROBOT_LENGTH = 18.0;        // front-to-back
    public static double ROBOT_WIDTH = 18.0;         // side-to-side
    public static double CORNER_HEADING = 90.0;      // degrees, blue relocalize (bottom-right corner)
    public static double RED_CORNER_HEADING = 270.0; // degrees, red relocalize (top-left corner, facing down the field)
    // Blue hive
    public static double BLUE_HIVE_TOP_X = 87.5;
    public static double BLUE_HIVE_TOP_Y = 84.25;
    public static double BLUE_HIVE_BOTTOM_X = 87.5;
    public static double BLUE_HIVE_BOTTOM_Y = 57.25;
    // Red hive (estimated from the field picture - verify on the field)
    public static double RED_HIVE_TOP_X = 60.0;
    public static double RED_HIVE_TOP_Y = 86.0;
    public static double RED_HIVE_BOTTOM_X = 60.0;
    public static double RED_HIVE_BOTTOM_Y = 60.0;
    // Shoot on the move (both alliances): aim at hive - robot velocity * flight time
    public static boolean SOTM_ENABLED = true;
    public static double SOTM_FLIGHT_TIME = 0.8;   // seconds
    // Pinpoint
    public static double X_POD_OFFSET = 2.014597644956093;
    public static double Y_POD_OFFSET = -5.210694440706509;
}