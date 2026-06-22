package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.HardwareMap;

public class SwerveManager {

    private final SwervePod frontLeft  = new SwervePod();
    private final SwervePod frontRight = new SwervePod();
    private final SwervePod backLeft   = new SwervePod();
    private final SwervePod backRight  = new SwervePod();

    private double targetAngleFL = 0;
    private double targetAngleFR = 0;
    private double targetAngleBL = 0;
    private double targetAngleBR = 0;
    private double FLmotorPower  = 0;
    private double FRmotorPower  = 0;
    private double BLmotorPower  = 0;
    private double BRmotorPower  = 0;

    public void init(HardwareMap hw) {
        frontLeft.init(hw, "LeftFront", "LeftFrontServo",
                "LeftFrontEncoder", true, -217.0643);
        frontRight.init(hw, "RightFront", "RightFrontServo",
                "RightFrontEncoder", true, -168.9874);
        backLeft.init(hw, "LeftRear", "LeftRearServo",
                "LeftRearEncoder", false, -176.2818);
        backRight.init(hw, "RightRear", "RightRearServo",
                "RightRearEncoder", false, -103.66915);

        frontRight.initPIDF(0.55, 0, 0, 0, 0.02);
        frontLeft.initPIDF(0.50, 0, 0, 0, 0.02);
        backRight.initPIDF(0.50, 0, 0, 0, 0.02);
        backLeft.initPIDF(0.55, 0, 0, 0, 0.02);
    }

    // Read all four encoders once. Call before getAngleRadians* and loop().
    public void refreshAngles()
    {
        frontLeft.refreshAngle();
        frontRight.refreshAngle();
        backLeft.refreshAngle();
        backRight.refreshAngle();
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

    public void updatePower(double[] power, boolean[] isReversed)
    {
        FLmotorPower = isReversed[0] ? -power[0] : power[0];
        FRmotorPower = isReversed[1] ? -power[1] : power[1];
        BLmotorPower = isReversed[2] ? -power[2] : power[2];
        BRmotorPower = isReversed[3] ? -power[3] : power[3];
    }

    public void resetPower()
    {
        FLmotorPower = 0;
        FRmotorPower = 0;
        BLmotorPower = 0;
        BRmotorPower = 0;
    }

    public double getAngleRadiansFL() { return frontLeft.getAngleRadians(); }
    public double getAngleRadiansFR() { return frontRight.getAngleRadians(); }
    public double getAngleRadiansBL() { return backLeft.getAngleRadians(); }
    public double getAngleRadiansBR() { return backRight.getAngleRadians(); }

    public double getServoPowerFL() { return frontLeft.getPower(); }
    public double getServoPowerFR() { return frontRight.getPower(); }
    public double getServoPowerBL() { return backLeft.getPower(); }
    public double getServoPowerBR() { return backRight.getPower(); }
}
