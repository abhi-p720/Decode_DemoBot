package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Drivetrain;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.DrivetrainType;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry.DriverHubOdo;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry.PinpointOdometry;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooting.Flywheel;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooting.Transfer;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooting.Turret;

public class Robot {

    private Gamepad gamepad1;
    private Gamepad gamepad2;
    private HardwareMap hardwareMap;

    //-------------------DRIVETRAIN-------------------------//
    private DrivetrainType selectedType = DrivetrainType.SWERVE;
    public Drivetrain drive = null;

    //----------------------SUBSYSTEMS------------------------//
    private Flywheel flywheel = new Flywheel();
    public Turret turret = new Turret();
    public Transfer transfer = new Transfer();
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
        flywheel.init(hardwareMap);
        turret.init(hardwareMap);
        transfer.init(hardwareMap);
    }

    public void loop() {
        dHubOdo.loop();
        updateGamepadVal();
        drive.loop();
        flywheel.loop();
        turret.loop();
        transfer.loop();
    }

    public void updateGamepadVal()
    {
        drive.updateGamePadCords(gamepad1.left_stick_x,
                -gamepad1.left_stick_y,
                gamepad1.right_stick_x);
        turret.setSpeed(gamepad1.right_trigger - gamepad1.left_trigger);
        if(gamepad1.aWasPressed()) transfer.nextState();
        if(gamepad1.bWasPressed()) transfer.shoot();
        if(gamepad1.x) transfer.continueIntaking();
    }

    public void updateRobotHeading(double cachedYaw)
    {
        drive.updateRobotHeading(cachedYaw);
    }

}
