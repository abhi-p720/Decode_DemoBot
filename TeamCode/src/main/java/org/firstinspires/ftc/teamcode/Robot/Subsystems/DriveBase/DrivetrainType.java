package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Swerve.SwerveDriveLogic;

/**
 * The drivetrains the driver can pick from during init. {@link #create()} builds a
 * fresh, un-initialized instance of the chosen drivetrain.
 */
public enum DrivetrainType {
    SWERVE,
    TANK,
    MECANUM;

    public Drivetrain create() {
        switch (this) {
            case TANK:
                return new TankDrive();
            case MECANUM:
                return new MecanumDrive();
            case SWERVE:
            default:
                return new SwerveDriveLogic();
        }
    }
}
