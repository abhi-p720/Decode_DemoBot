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
    private double FLmotorPower = 0;
    private double FRmotorPower = 0;
    private double BLmotorPower = 0;
    private double BRmotorPower = 0;

    public SwerveManager() {

    }

    public void init(HardwareMap hw) {
        frontLeft.init(hw,"FL", "LeftFront", "LeftFrontServo",
                "LeftFrontEncoder", true, -217.0643);
        frontRight.init(hw,"FR", "RightFront",  "RightFrontServo",
                "RightFrontEncoder", true, -168.9874);
        backLeft.init(hw,"BL", "LeftRear",  "LeftRearServo",
                "LeftRearEncoder", false, -176.2818);
        backRight.init(hw,"BR", "RightRear",  "RightRearServo",
                "RightRearEncoder", false, -103.66915);

        frontRight.initPIDF(0.6,0,0,0, 0.006); //good needs
        frontLeft.initPIDF(0.6,0,0,0, 0.006);
        backRight.initPIDF(0.6,0, 0,0, 0.006);
        backLeft.initPIDF(0.6,0,0,0, 0.006); //good needs
    }

    public void loop()
    {
        frontLeft.turnToAngle(targetAngleFL);
        frontRight.turnToAngle(targetAngleFR);
        backLeft.turnToAngle(targetAngleBL);
        backRight.turnToAngle(targetAngleBR);

        frontLeft.setPower(FLmotorPower);
        frontRight.setPower(FRmotorPower);
        backLeft.setPower(BLmotorPower);
        backRight.setPower(BRmotorPower);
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

    public void updatePower(double power, ArrayList<Boolean> isReversed)
    {
        FLmotorPower = power;
        if(isReversed.get(0)) FLmotorPower *=-1;

        FRmotorPower = power;
        if(isReversed.get(1)) FRmotorPower *=-1;

        BLmotorPower = power;
        if(isReversed.get(2)) BLmotorPower *=-1;

        BRmotorPower = power;
        if(isReversed.get(3)) BRmotorPower *=-1;
    }
    public void updatePower(ArrayList<Double> power, ArrayList<Boolean> isReversed)
    {
        FLmotorPower = power.get(0);
        if(isReversed.get(0)) FLmotorPower *=-1;

        FRmotorPower = power.get(1);
        if(isReversed.get(1)) FRmotorPower *=-1;

        BLmotorPower = power.get(2);
        if(isReversed.get(2)) BLmotorPower *=-1;

        BRmotorPower = power.get(3);
        if(isReversed.get(3)) BRmotorPower *=-1;
    }

    public void resetPower()
    {
        FLmotorPower = 0;
        FRmotorPower = 0;
        BLmotorPower = 0;
        BRmotorPower = 0;
    }
    public double getAngleRadiansFL() {return frontLeft.getAngleRadians();}
    public double getAngleRadiansFR() {return frontRight.getAngleRadians();}
    public double getAngleRadiansBL() {return backLeft.getAngleRadians();}
    public double getAngleRadiansBR() {return backRight.getAngleRadians();}

    public double getServoPowerFL() {return frontLeft.getPower();}
    public double getServoPowerFR() {return frontRight.getPower();}
    public double getServoPowerBL() {return backLeft.getPower();}
    public double getServoPowerBR() {return backRight.getPower();}

    public double getTargetAngle()
    {
        return Math.toDegrees(targetAngleBL);
    }

}
