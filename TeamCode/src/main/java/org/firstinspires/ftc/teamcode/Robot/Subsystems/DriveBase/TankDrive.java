package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class TankDrive extends SwerveDriveLogic {

    private double x = 0;
    private double y = 0;
    private double r = 0;
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    public void init(HardwareMap hw)
    {
        frontLeft = hw.get(DcMotor.class, "LeftFront");
        frontRight = hw.get(DcMotor.class, "RightFront");
        backLeft = hw.get(DcMotor.class, "LeftRear");
        backRight = hw.get(DcMotor.class, "RightRear");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    public void loop()
    {
        frontLeft.setPower(y+r);
        backLeft.setPower(y+r);
        frontRight.setPower(y-r);
        backRight.setPower(y-r);
    }

    public void updateGamePadCords(double x, double y, double r)
    {
            this.x = x;
            this.y = y;
            this.r = r;
    }

    public void updateRobotHeading(double heading)
    {

    }
}
