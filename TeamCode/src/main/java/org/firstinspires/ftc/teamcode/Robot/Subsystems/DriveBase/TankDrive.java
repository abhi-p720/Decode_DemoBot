package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class TankDrive implements Drivetrain {

    private double y = 0;
    private double r = 0;
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    public static double rotMult = 0.5;

    public void init(HardwareMap hw)
    {
        frontLeft = hw.get(DcMotor.class, "LeftFront");
        frontRight = hw.get(DcMotor.class, "RightFront");
        backLeft = hw.get(DcMotor.class, "LeftRear");
        backRight = hw.get(DcMotor.class, "RightRear");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
//        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    public void loop()
    {
        frontLeft.setPower(y+(r*rotMult));
        backLeft.setPower(y+(r*rotMult));
        frontRight.setPower(y-(r*rotMult));
        backRight.setPower(y-(r*rotMult));
    }

    public void updateGamePadCords(double x, double y, double r)
    {
            this.y = y;
            this.r = r;
    }

    public void updateRobotHeading(double heading)
    {

    }
}
