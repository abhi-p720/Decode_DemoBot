package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.opencv.core.Mat;

import java.util.ArrayList;

public class SwerveDriveLogic {
    //0 degrees forwaed, 90 degrees right, -90 degrees left, (-)180 degrees backwards
    private double angle = 0;
    private double power =0;
    private double x = 0;
    private double y = 0;
    private double r =0;
//    private double isReversed = 1;
    private double currentAngleOfPods = 0;
    private ArrayList<Double> newAngles = new ArrayList<Double>();
    private ArrayList<Double> oldAngles = new ArrayList<Double>();
    private ArrayList<Boolean> isReversed = new ArrayList<Boolean>();

    public SwerveManager swerveManager = new SwerveManager();
    public SwerveDriveLogic()
    {

    }

    public void init(HardwareMap hw)
    {
        swerveManager.init(hw);
        for (int i =0; i < newAngles.size(); i++)
        {
            oldAngles.set(i,0.0);
            isReversed.add(i, false);
        }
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
//            isReversed = 1; //1 not reversed, -1 reversed
            angle = Math.atan2(x, y);
             flX+=r;
             flY+= r;

             frX+= r;
             frY-= r;

             blX-= r;
             blY+= r;

             brX-= r;
             brY-= r;

            newAngles.set(0, Math.atan2(flX, flY)); //fl
            newAngles.set(1, Math.atan2(frX, frY)); //fr
            newAngles.set(2, Math.atan2(blX, blY)); //bl
            newAngles.set(3, Math.atan2(brX, brY)); //br

            currentAngleOfPods = angle;
            power = (Math.sqrt((x * x) + (y * y))*0.4) + (Math.abs(r) * 0.4);
            swerveManager.updateTargetAngleAll(newAngles);

            oldAngles.set(0,newAngles.get(0));
            oldAngles.set(1,newAngles.get(1));
            oldAngles.set(2,newAngles.get(2));
            oldAngles.set(3,newAngles.get(3));
        }
        else
        {
            power = 0;
            swerveManager.updateTargetAngle(0);
        }
            swerveManager.updatePower(power);
            swerveManager.loop();
    }

    public void returnNearestAngle()
    {
        for (int i =0; i < newAngles.size(); i++)
        {
            double angleToGo = newAngles.get(i);
            double oldAngle = oldAngles.get(i);
            if(Math.abs(Math.abs(angleToGo) - Math.abs(oldAngle)) < Math.toRadians(50))
            {

            }
            else
            {
                newAngles.set(i, angleToGo + Math.PI);
                isReversed.set(i, !isReversed.get(i));
            }
        }
    }

//     if(angle > Math.PI/2)
    //            {
//                angle -= Math.PI;
//                isReversed = -1;
//            }
//            else if(angle < -Math.PI/2 )
//            {
//                angle += Math.PI;
//                isReversed = -1;
//            }
    public double getX()
    {return x;}

    public double getY()
    {return y;}

    public double getPower()
    {
        return power;
    }
    public double currAngle()
    {
        return currentAngleOfPods;
    }
    public double getTargetAngleDegrees() {return Math.toDegrees(angle);}

}
