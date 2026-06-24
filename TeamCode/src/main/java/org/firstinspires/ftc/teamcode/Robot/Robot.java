package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Drivetrain;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.DrivetrainType;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry.DriverHubOdo;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry.PinpointOdometry;

public class Robot {

    private Gamepad gamepad1;
    private Gamepad gamepad2;
    private HardwareMap hardwareMap;
    private DrivetrainType selectedType = DrivetrainType.SWERVE;
    public Drivetrain drive = null;
    public PinpointOdometry odometry;
    public DriverHubOdo dHubOdo;

    public void init(Gamepad g1, Gamepad g2, HardwareMap hw, PinpointOdometry odometry, DriverHubOdo odo)
    {
        this.hardwareMap = hw;
        this.odometry = odometry;
        dHubOdo = odo;
        gamepad1 = g1;
        gamepad2 = g2;
    }
    public DrivetrainType initLoop()
    {
        if (gamepad1.y) selectedType = DrivetrainType.SWERVE;
        else if (gamepad1.x) selectedType = DrivetrainType.TANK;
        else if (gamepad1.b) selectedType = DrivetrainType.MECANUM;
        return selectedType;
    }

    public DrivetrainType getSelectedType()
    {
        return selectedType;
    }

    public void start()
    {
        drive = selectedType.create();
        drive.init(hardwareMap);
    }

    public void loop()
    {
        dHubOdo.loop();
        drive.updateGamePadCords(gamepad1.left_stick_x,
                    -gamepad1.left_stick_y,
                    gamepad1.right_stick_x);

        drive.loop();
    }

    public void updateRobotHeading(double cachedYaw)
    {
        drive.updateRobotHeading(cachedYaw);
    }

}
