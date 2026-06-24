package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Standard robot-centric mecanum drive. x = strafe, y = forward, r = rotate.
 * NOTE: motor directions below are a sensible default and may need flipping
 * once tested on the real robot.
 */
public class MecanumDrive implements Drivetrain {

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
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void loop()
    {
        frontLeft.setPower(y + x + r);
        frontRight.setPower(y - x - r);
        backLeft.setPower( y - x + r);
        backRight.setPower(y + x - r);
    }

    public void updateGamePadCords(double x, double y, double r)
    {
        this.x = x;
        this.y = y;
        this.r = r;
    }

    public void updateRobotHeading(double heading)
    {
        // Robot-centric for now; field-centric can be added later using heading.
    }
}
