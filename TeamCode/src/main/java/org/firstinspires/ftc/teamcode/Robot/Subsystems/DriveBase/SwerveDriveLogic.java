package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;

public class SwerveDriveLogic {
    //0 degrees forwaed, 90 degrees right, -90 degrees left, (-)180 degrees backwards
    private double angle = 0;
    private double power =0;
    private double x = 0;
    private double y = 0;
    private double r =0;
    private double currentAngleOfPods = 0;
    private double robotHeading = 0;
    private ArrayList<Double> AngleToGoTo = new ArrayList<Double>();
    private ArrayList<Double> currentAngles = new ArrayList<Double>();
    private ArrayList<Boolean> isReversed = new ArrayList<Boolean>();
    private ArrayList<Double> motorPowers = new ArrayList<Double>();
    private ArrayList<Double> servoAngleDifferences = new ArrayList<Double>();
    private ArrayList<Double> temporaryServoAngleDifferences = new ArrayList<Double>();
    private ElapsedTime timeSinceInput = new ElapsedTime();
    public SwerveManager swerveManager = new SwerveManager();

    public void init(HardwareMap hw)
    {
        swerveManager.init(hw);
        timeSinceInput.reset();
        for (int i =0; i < 4; i++)
        {
            currentAngles.add(0.0);
            AngleToGoTo.add(0.0);
            isReversed.add(false);
            temporaryServoAngleDifferences.add(0.0);
            servoAngleDifferences.add(0.0);
            motorPowers.add(0.0);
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
        // Rotate the translation input by the negative of the robot's heading so
        // the driver always pushes "forward" relative to the field, not the robot.
        double cos = Math.cos(-robotHeading);
        double sin = Math.sin(-robotHeading);
        double fcX = x * cos - y * sin;
        double fcY = x * sin + y * cos;

        double flX=fcX,flY=fcY,frX=fcX,frY=fcY,blX=fcX,blY=fcY,brX=fcX,brY=fcY;
        if(Math.abs(x)> 0.1 || Math.abs(y)> 0.1 || Math.abs(r) > 0.1) {
            angle = Math.atan2(fcX, fcY);
             flX+=r;
             flY+= r;

             frX+= r;
             frY-= r;

             blX-= r;
             blY+= r;

             brX-= r;
             brY-= r;

            currentAngles.set(0,swerveManager.getAngleRadiansFL());
            currentAngles.set(1,swerveManager.getAngleRadiansFR());
            currentAngles.set(2,swerveManager.getAngleRadiansBL());
            currentAngles.set(3,swerveManager.getAngleRadiansBR());

            AngleToGoTo.set(0, Math.atan2(flX, flY)); //fl
            AngleToGoTo.set(1, Math.atan2(frX, frY)); //fr
            AngleToGoTo.set(2, Math.atan2(blX, blY)); //bl
            AngleToGoTo.set(3, Math.atan2(brX, brY)); //br

            returnNearestAngle();
            swerveManager.updateTargetAngleAll(AngleToGoTo);
            swerveManager.updatePower(motorPowers, isReversed);
        }
        else
        {
            swerveManager.resetPower();
            timeSinceInput.reset();
        }

        swerveManager.loop();
    }

    public void setPower()
    {
        power = (Math.pow(x,2) + Math.pow(y,2) + Math.pow(r, 2));
        for(int i = 0; i < AngleToGoTo.size(); i++)
        {
            motorPowers.set(i, Math.abs(Math.cos(servoAngleDifferences.get(i)) * power));
        }
    }

    public void init_loop()
    {
        swerveManager.updateTargetAngleAll(0,0,0,0);
        swerveManager.loop();
    }
    public void returnNearestAngle()
    {
        for(int i = 0; i < AngleToGoTo.size(); i++)
        {
            double currentAngle = currentAngles.get(i);
            double angleToGo = AngleToGoTo.get(i);
            double diff = Math.IEEEremainder(angleToGo - currentAngle, 2 * Math.PI);
            double nearestAngle;
            if(Math.abs(diff) > Math.PI /2)
            {
                nearestAngle = Math.IEEEremainder(angleToGo + Math.PI, 2 * Math.PI);
                isReversed.set(i, true);
            }
            else
            {
                nearestAngle = angleToGo;
                isReversed.set(i,false);
            }
            temporaryServoAngleDifferences.set(i, Math.abs(diff));
            AngleToGoTo.set(i, nearestAngle);
        }
        setServoAngleDifferences();
    }

    public void setServoAngleDifferences()
    {
        for(int i = 0; i < AngleToGoTo.size(); i++)
        {
            servoAngleDifferences.set(i, temporaryServoAngleDifferences.get(i));
        }
        setPower();
    }
    public void updateRobotHeading(double newHeading)
    {
        robotHeading = Math.toRadians(newHeading);
    }
    public double getX() {return x;}
    public double getY() {return y;}
    public double getPower() {return power;}
    public double currAngle() {return currentAngleOfPods;}
    public double getTargetAngleDegrees() {return Math.toDegrees(angle);}

}
