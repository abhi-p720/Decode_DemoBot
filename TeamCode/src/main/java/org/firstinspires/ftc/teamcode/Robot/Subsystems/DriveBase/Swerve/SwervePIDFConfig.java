package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Swerve;

import com.acmerobotics.dashboard.config.Config;

/**
 * Live-tunable steering PIDF gains, one set per swerve pod. Edit these from FTC Dashboard
 * (http://192.168.43.1:8080/dash on the robot, or localhost in the sim) while an opmode is
 * running and {@link SwerveManager} pushes them into the pods every loop.
 *
 * Seeded with the values that were previously hard-coded in SwerveManager.init().
 */
@Config
public class SwervePIDFConfig {

    public static double TOLERANCE = 0.02;

    // Front Left
    public static double FL_P = 0.50;
    public static double FL_I = 0.0;
    public static double FL_D = 0.0;
    public static double FL_F = 0.0;

    // Front Right
    public static double FR_P = 0.55;
    public static double FR_I = 0.0;
    public static double FR_D = 0.0;
    public static double FR_F = 0.0;

    // Back Left
    public static double BL_P = 0.55;
    public static double BL_I = 0.0;
    public static double BL_D = 0.0;
    public static double BL_F = 0.0;

    // Back Right
    public static double BR_P = 0.50;
    public static double BR_I = 0.0;
    public static double BR_D = 0.0;
    public static double BR_F = 0.0;
}
