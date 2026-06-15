package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.HardwareMap;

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
    private double robotHeading = 0;
    private ArrayList<Double> AngleToGoTo = new ArrayList<Double>();
    private ArrayList<Double> currentAngles = new ArrayList<Double>();
    private ArrayList<Boolean> isReversed = new ArrayList<Boolean>();
    public SwerveManager swerveManager = new SwerveManager();
    private double diff;
    private double nearestAngleAll;
    public SwerveDriveLogic()
    {

    }

    public void init(HardwareMap hw)
    {
        swerveManager.init(hw);
        for (int i =0; i < 4; i++)
        {
            currentAngles.add(0.0);
            AngleToGoTo.add(0.0);
            isReversed.add( false);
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

            currentAngles.set(0,swerveManager.getEncoderVoltageFL());
            currentAngles.set(1,swerveManager.getEncoderVoltageFR());
            currentAngles.set(2,swerveManager.getEncoderVoltageBL());
            currentAngles.set(3,swerveManager.getEncoderVoltageBR());

            AngleToGoTo.set(0, Math.atan2(flX, flY)); //fl
            AngleToGoTo.set(1, Math.atan2(frX, frY)); //fr
            AngleToGoTo.set(2, Math.atan2(blX, blY)); //bl
            AngleToGoTo.set(3, Math.atan2(brX, brY)); //br

            currentAngleOfPods = angle;
            power = (Math.sqrt((x * x) + (y * y))) + (Math.abs(r));

            returnNearestAngle();
            swerveManager.updateTargetAngleAll(AngleToGoTo);
            swerveManager.updatePower(power, isReversed);
        }
        else {
            swerveManager.updateTargetAngle(0);
            swerveManager.resetPower();
//            for (int i =0; i < 4; i++) {
//                isReversed.set(i, false);
//            }
        }
            swerveManager.loop();
    }

    public void init_loop()
    {
        swerveManager.updateTargetAngleAll(0,0,0,0);
        swerveManager.loop();
    }
    public void returnNearestAngle()
    {
        for (int i = 0; i < AngleToGoTo.size(); i++)
        {
            //get the current nearest angle we want to go to
            //compare it to the angle the gamepad wants to go to
            //if that angle is flipped compared to the nearest angle then reverse the motor
            //otherwise just keep it normal

            double currentAngle = currentAngles.get(i);
            double angleToGo = AngleToGoTo.get(i);
            diff = Math.IEEEremainder(angleToGo-currentAngle, 2 * Math.PI);
            double nearestAngle;
            if(Math.abs(diff)> Math.PI / 2)
            {
                nearestAngle = Math.IEEEremainder(angleToGo + Math.PI, 2 * Math.PI);
                isReversed.set(i, true);
            }
            else {
                nearestAngle = angleToGo;
                isReversed.set(i, false);
            }
            nearestAngleAll = nearestAngle;
            AngleToGoTo.set(i, nearestAngle);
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

    public void updateRobotHeading(double newHeading)
    {
        robotHeading = newHeading;
    }
    public double getX()
    {return x;}

    public double getY()
    {return y;}

    public double getPower()
    {
        return power;
    }

    public double getDiff()
    {
        return Math.toDegrees(diff);
    }
    public double getNearestAngleAll()
    {
        return Math.toDegrees(nearestAngleAll);
    }
    public double currAngle()
    {
        return currentAngleOfPods;
    }
    public double getTargetAngleDegrees() {return Math.toDegrees(angle);}

}
