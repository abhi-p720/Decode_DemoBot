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
            isReversed = 1; //1 not reversed, -1 reversed
            angle = Math.atan2(x, y);
             flX+=r;
             flY+= r;

             frX+= r;
             frY-= r;

             blX-= r;
             blY+= r;

             brX-= r;
             brY-= r;


            if(angle > Math.PI/2)
            {
                angle -= Math.PI;
                isReversed = -1;
            }
            else if(angle < -Math.PI/2 )
            {
                angle += Math.PI;
                isReversed = -1;
            }

            currentAngleOfPods = angle;
            power = (Math.sqrt((x * x) + (y * y))*0.4 * isReversed)+(r*0.5);
//            swerveManager.updateTargetAngle(angle);
            swerveManager.updateTargetAngleFL(Math.atan2(flX, flY));
            swerveManager.updateTargetAngleFR(Math.atan2(frX, frY));
            swerveManager.updateTargetAngleBL(Math.atan2(blX, blY));
            swerveManager.updateTargetAngleBR(Math.atan2(brX, brY));
        }
        else
        {
            power = 0;
            swerveManager.updateTargetAngle(0);
//            swerveManager.updateTargetAngleFL(0);
//            swerveManager.updateTargetAngleFR(0);
//            swerveManager.updateTargetAngleBL(0);
//            swerveManager.updateTargetAngleBR(0);
        }
            swerveManager.updatePower(power);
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
