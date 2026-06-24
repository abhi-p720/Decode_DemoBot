package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Swerve;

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

        // Initial gains come from the dashboard config; loop() keeps them live afterward.
        frontLeft.initPIDF(SwervePIDFConfig.FL_P, SwervePIDFConfig.FL_I,
                SwervePIDFConfig.FL_D, SwervePIDFConfig.FL_F, SwervePIDFConfig.TOLERANCE);
        frontRight.initPIDF(SwervePIDFConfig.FR_P, SwervePIDFConfig.FR_I,
                SwervePIDFConfig.FR_D, SwervePIDFConfig.FR_F, SwervePIDFConfig.TOLERANCE);
        backLeft.initPIDF(SwervePIDFConfig.BL_P, SwervePIDFConfig.BL_I,
                SwervePIDFConfig.BL_D, SwervePIDFConfig.BL_F, SwervePIDFConfig.TOLERANCE);
        backRight.initPIDF(SwervePIDFConfig.BR_P, SwervePIDFConfig.BR_I,
                SwervePIDFConfig.BR_D, SwervePIDFConfig.BR_F, SwervePIDFConfig.TOLERANCE);
    }

    // Read all four encoders once. Call before getAngleRadians* and loop().
    public void refreshAngles()
    {
        frontLeft.refreshAngle();
        frontRight.refreshAngle();
        backLeft.refreshAngle();
        backRight.refreshAngle();
    }

    // Pull the latest dashboard-tuned gains into each pod. Cheap; runs every loop.
    private void applyTunedPIDF()
    {
        frontLeft.setPIDF(SwervePIDFConfig.FL_P, SwervePIDFConfig.FL_I,
                SwervePIDFConfig.FL_D, SwervePIDFConfig.FL_F, SwervePIDFConfig.TOLERANCE);
        frontRight.setPIDF(SwervePIDFConfig.FR_P, SwervePIDFConfig.FR_I,
                SwervePIDFConfig.FR_D, SwervePIDFConfig.FR_F, SwervePIDFConfig.TOLERANCE);
        backLeft.setPIDF(SwervePIDFConfig.BL_P, SwervePIDFConfig.BL_I,
                SwervePIDFConfig.BL_D, SwervePIDFConfig.BL_F, SwervePIDFConfig.TOLERANCE);
        backRight.setPIDF(SwervePIDFConfig.BR_P, SwervePIDFConfig.BR_I,
                SwervePIDFConfig.BR_D, SwervePIDFConfig.BR_F, SwervePIDFConfig.TOLERANCE);
    }

    public void loop()
    {
        applyTunedPIDF();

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
