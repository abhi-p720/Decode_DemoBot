package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.SwerveDriveLogic;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry.PinpointOdometry;

public class Robot {

    private Gamepad gamepad1;
    private Gamepad gamepad2;
    public SwerveDriveLogic drive = new SwerveDriveLogic();
    public PinpointOdometry odometry;
    public Robot()
    {

    }

    public void init(Gamepad g1, Gamepad g2, HardwareMap hw, PinpointOdometry odometry)
    {
        drive.init(hw);
        this.odometry = odometry;
        gamepad1 = g1;
        gamepad2 = g2;
    }

    public void loop()
    {
        odometry.loop();
        drive.updateGamePadCords(gamepad1.left_stick_x,
                    -gamepad1.left_stick_y,
                    gamepad1.right_stick_x);

        drive.loop();
    }

}
