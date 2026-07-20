package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Swerve;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Robot.Utils.SwervePIDF;

public class SwervePod {
    private DcMotor driveMotor = null;
    private AnalogInput axonEncoder;
    private CRServo servo;
    private double power = 0;
    private double lastServoPower = Double.NaN;   // guards redundant CRServo writes (esp. 0 at rest)
    private double cachedAngle = 0;
    private SwervePIDF pidfController = null;
    private double offset = 0;

    public void init(HardwareMap hw,
                     String motorName,
                     String servoName,
                     String encoderName,
                     boolean reversed,
                     double offset)
    {
        driveMotor = hw.get(DcMotorEx.class, motorName);
        servo = hw.get(CRServo.class, servoName);
        axonEncoder = hw.get(AnalogInput.class, encoderName);

        if (reversed) driveMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        this.offset = offset;
    }

    public void initPIDF(double kp, double ki, double kd, double kf, double tolerance)
    {
        pidfController = new SwervePIDF(kp, ki, kd, kf);
        pidfController.setTolerance(tolerance);
    }

    // Push new gains into the existing controller (for live tuning via FTC Dashboard).
    public void setPIDF(double kp, double ki, double kd, double kf, double tolerance)
    {
        pidfController.setPIDF(kp, ki, kd, kf);
        pidfController.setTolerance(tolerance);
    }

    // Read the ADC once and cache. Call this before turnToAngle and getAngleRadians.
    public void refreshAngle()
    {
        cachedAngle = Math.toRadians((110.52152 * axonEncoder.getVoltage()) + offset);
    }

    public double getAngleRadians()
    {
        return cachedAngle;
    }

    public void turnToAngle(double targetAngleRadians)
    {
        power = pidfController.calculate(cachedAngle, targetAngleRadians);
        if (power != lastServoPower) {
            servo.setPower(power);
            lastServoPower = power;
        }
    }

    public void setPower(double power)
    {
        driveMotor.setPower(power);
    }

    public double getPower() { return power; }
}
