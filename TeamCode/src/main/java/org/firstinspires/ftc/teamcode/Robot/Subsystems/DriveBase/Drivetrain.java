package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.HardwareMap;

public interface Drivetrain {
    void init(HardwareMap hw);
    void loop();
    void updateGamePadCords(double x, double y, double r);
    void updateRobotHeading(double heading);
}
