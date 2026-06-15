package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Robot.Utils.FTCLibPIDFController;

public class SwervePod {
    private DcMotor driveMotor  = null;
    private AnalogInput axonEncoder;
    private CRServo servo;
    private String podName;
    private double power = 0;
    private FTCLibPIDFController pidfController = null;
    private double offset = 0;

    public void init(HardwareMap hw,
                     String podName,
                     String motorName,
                     String servoName,
                     String encoderName,
                     boolean reversed,
                     double offset)
    {
        driveMotor = hw.get(DcMotorEx.class, motorName);
        servo = hw.get(CRServo.class, servoName);
        axonEncoder = hw.get(AnalogInput.class, encoderName);
        this.podName = podName;

        if(reversed) driveMotor.setDirection(DcMotorSimple.Direction.REVERSE);
//        driveMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.offset = offset;
    }
    public void initPIDF(double kp, double ki, double kd, double kf, double tolerance)
    {
        pidfController = new FTCLibPIDFController(kp,ki,kd,kf);
        pidfController.setTolerance(tolerance);
    }

    public double getAngleRadians()
    {
        return Math.toRadians((110.52152 * axonEncoder.getVoltage()) + offset);
    }

    public void turnToAngle(double targetAngleRadians)
    {
        power = pidfController.calculate(getAngleRadians(), targetAngleRadians);
        servo.setPower(power);
    }

    public void setPower(double power)
    {
        driveMotor.setPower(power);
    }

    public double getPower()
    {return power;}

}
