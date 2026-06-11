package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.opencv.core.Mat;

public class SwerveDriveLogic {
    //0 degrees forwaed, 90 degrees right, -90 degrees left, (-)180 degrees backwards
    private double angle = 0;
    private double power =0;
    private double x = 0;
    private double y = 0;
    private double r =0;
    private double isReversed = 1;
    private double currentAngleOfPods = 0;

    public SwerveManager swerveManager = new SwerveManager();
    public SwerveDriveLogic()
    {

    }

    public void init(HardwareMap hw)
    {
        swerveManager.init(hw);
    }

    public void updateGamePadCords(double x, double y, double r)
    {
        this.x = x;
        this.y = y;
        this.r = r;
    }

    public void loop()
    {
        double flX=x,flY=y,frX=x,frY=y,blX=x,blY=y,brX=x,brY=y;
        if(Math.abs(x)> 0.1 || Math.abs(y)> 0.1 || Math.abs(r) > 0.1) {
             flX -= r;
             flY -= r;

             frX -= r;
             frY += r;

             blX += r;
             blY -= r;

             brX += r;
             brY += r;

            // Use the magnitude of each pod's full vector as its power — this
            // naturally combines translation and rotation with no conflicts.
            double flAngle = Math.atan2(flX, flY);
            double flPower = Math.sqrt(flX * flX + flY * flY) ;
            if (flAngle > Math.PI / 2)  { flAngle -= Math.PI; flPower = -flPower; }
            else if (flAngle < -Math.PI / 2) { flAngle += Math.PI; flPower = -flPower; }

            double frAngle = Math.atan2(frX, frY);
            double frPower = Math.sqrt(frX * frX + frY * frY) ;
            if (frAngle > Math.PI / 2)  { frAngle -= Math.PI; frPower = -frPower; }
            else if (frAngle < -Math.PI / 2) { frAngle += Math.PI; frPower = -frPower; }

            double blAngle = Math.atan2(blX, blY);
            double blPower = Math.sqrt(blX * blX + blY * blY);
            if (blAngle > Math.PI / 2)  { blAngle -= Math.PI; blPower = -blPower; }
            else if (blAngle < -Math.PI / 2) { blAngle += Math.PI; blPower = -blPower; }

            double brAngle = Math.atan2(brX, brY);
            double brPower = Math.sqrt(brX * brX + brY * brY) ;
            if (brAngle > Math.PI / 2)  { brAngle -= Math.PI; brPower = -brPower; }
            else if (brAngle < -Math.PI / 2) { brAngle += Math.PI; brPower = -brPower; }

            currentAngleOfPods = flAngle;
            angle = flAngle;
            power = flPower;

            swerveManager.updateTargetAngleFL(flAngle);
            swerveManager.updateTargetAngleFR(frAngle);
            swerveManager.updateTargetAngleBL(blAngle);
            swerveManager.updateTargetAngleBR(brAngle);
            swerveManager.updatePowerFL(flPower);
            swerveManager.updatePowerFR(frPower);
            swerveManager.updatePowerBL(blPower);
            swerveManager.updatePowerBR(brPower);
        }
        else
        {
            power = 0;
            swerveManager.updateTargetAngleFL(0);
            swerveManager.updateTargetAngleFR(0);
            swerveManager.updateTargetAngleBL(0);
            swerveManager.updateTargetAngleBR(0);
            swerveManager.updatePowerFL(0);
            swerveManager.updatePowerFR(0);
            swerveManager.updatePowerBL(0);
            swerveManager.updatePowerBR(0);
        }
            swerveManager.loop();
    }

    public double getX()
    {return x;}

    public double getY()
    {return y;}

    public double getPower()
    {
        return power;
    }

    public boolean isReversed()
    {
        return isReversed == -1;
    }

    public double currAngle()
    {
        return currentAngleOfPods;
    }
    public double getTargetAngleDegrees() {return Math.toDegrees(angle);}

}
