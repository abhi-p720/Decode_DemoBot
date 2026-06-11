package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;

public class SwerveManager {

    private SwervePod frontLeft  = new SwervePod();
    private SwervePod frontRight = new SwervePod();
    private SwervePod backLeft = new SwervePod();
    private SwervePod backRight = new SwervePod();

    private double targetAngle = 0;
    private double targetAngleFL = 0;
    private double targetAngleFR = 0;
    private double targetAngleBL = 0;
    private double targetAngleBR = 0;
    private double motorPower = 0;

    public SwerveManager() {

    }

    public void init(HardwareMap hw) {
        frontLeft.init(hw,"FL", "LeftFront", "LeftFrontServo", "LeftFrontEncoder", true);
        frontRight.init(hw,"FR", "RightFront",  "RightFrontServo", "RightFrontEncoder", true);
        backLeft.init(hw,"BL", "LeftRear",  "LeftRearServo", "LeftRearEncoder", false);
        backRight.init(hw,"BR", "RightRear",  "RightRearServo", "RightRearEncoder", false);

        frontRight.initPIDF(0.6,0,0,0, 0.012); //good needs
        frontLeft.initPIDF(0.6,0,0,0, 0.012);
        backRight.initPIDF(0.6,0, 0,0, 0.012);
        backLeft.initPIDF(0.6,0,0,0, 0.012); //good needs
    }

    public void loop()
    {
        frontLeft.turnToAngle(targetAngleFL);
        frontRight.turnToAngle(targetAngleFR);
        backLeft.turnToAngle(targetAngleBL);
        backRight.turnToAngle(targetAngleBR);

//        frontLeft.turnToAngle(targetAngle);
//        frontRight.turnToAngle(targetAngle);
//        backLeft.turnToAngle(targetAngle);
//        backRight.turnToAngle(targetAngle);

        frontLeft.setPower(motorPower);
        frontRight.setPower(motorPower);
        backRight.setPower(motorPower);
        backLeft.setPower(motorPower);
    }

    public void updateTargetAngle(double newAngle)
    {
        targetAngle = newAngle;
    }
    public void updateTargetAngleAll(double FL, double FR, double BL, double BR)
    {
        targetAngleFL = FL;
        targetAngleFR = FR;
        targetAngleBL = BL;
        targetAngleBR = BR;
    }

    public void updateTargetAngleAll(ArrayList<Double> Angles)
    {
        targetAngleFL = Angles.get(0);
        targetAngleFR = Angles.get(1);
        targetAngleBL = Angles.get(2);
        targetAngleBR = Angles.get(3);
    }

    public void updateTargetAngleFL(double newAngle)
    {
        targetAngleFL = newAngle;
    }
    public void updateTargetAngleFR(double newAngle)
    {
        targetAngleFR = newAngle;
    }
    public void updateTargetAngleBL(double newAngle)
    {
        targetAngleBL = newAngle;
    }
    public void updateTargetAngleBR(double newAngle)
    {
        targetAngleBR = newAngle;
    }

    public void updatePower(double power)
    {
        motorPower = power;
    }
    public double getEncoderVoltageFL() {return frontLeft.getAngleRadians();}
    public double getEncoderVoltageFR() {return frontRight.getAngleRadians();}
    public double getEncoderVoltageBL() {return backLeft.getAngleRadians();}
    public double getEncoderVoltageBR() {return backRight.getAngleRadians();}

    public double getServoPowerFL() {return frontLeft.getPower();}
    public double getServoPowerFR() {return frontRight.getPower();}
    public double getServoPowerBL() {return backLeft.getPower();}
    public double getServoPowerBR() {return backRight.getPower();}

    public double getTargetAngle()
    {
        return Math.toDegrees(targetAngleBL);
    }

}
