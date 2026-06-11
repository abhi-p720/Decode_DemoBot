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

    public void init(HardwareMap hw,
                     String podName,
                     String motorName,
                     String servoName,
                     String encoderName,
                     boolean reversed)
    {
        driveMotor = hw.get(DcMotorEx.class, motorName);
        servo = hw.get(CRServo.class, servoName);
        axonEncoder = hw.get(AnalogInput.class, encoderName);
        this.podName = podName;

        if(reversed) driveMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    public void initPIDF(double kp, double ki, double kd, double kf, double tolerance)
    {
        pidfController = new FTCLibPIDFController(kp,ki,kd,kf);
        pidfController.setTolerance(tolerance);
    }

    public double getAngleRadians()
    {
        //:TODO Instead of doing an if, have an offset var
        if(podName.equals("FL"))
        {
            //y= -48.07649x + 68.89361
            return Math.toRadians((110.52152 * axonEncoder.getVoltage()) -217.0643);
        }
        else if (podName.equals("FR"))
        {
            //y = -46.18934x + 96.5973
            return Math.toRadians((110.52152 * axonEncoder.getVoltage()) -168.9874);

        }
        else if(podName.equals("BL"))
        {
            //y = 49.01919x - 105.06446
            return Math.toRadians((110.52152 * axonEncoder.getVoltage()) -176.2818);

        }
        else if(podName.equals("BR"))
        {
            //y = -110.52152x + 108.45845
            return Math.toRadians((110.52152 * axonEncoder.getVoltage()) -103.66915);
        }
        else return 0;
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
