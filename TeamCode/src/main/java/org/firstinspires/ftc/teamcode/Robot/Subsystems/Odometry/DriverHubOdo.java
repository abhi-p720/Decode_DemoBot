package org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry;

import com.qualcomm.hardware.bosch.BHI260IMU;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.teamcode.Robot.Robot;

public class DriverHubOdo {

    Robot robot = null;
    BHI260IMU imu = null;

    public void init(HardwareMap hw, Robot robot)
    {
        this.robot = robot;
        imu = hw.get(BHI260IMU.class, "imu");
        imu.resetYaw();
    }

    public void loop()
    {
        setAngle();
    }

    public void setAngle()
    {
        robot.drive.updateRobotHeading(imu.getRobotYawPitchRollAngles().getYaw());
    }
    public double getAngle()
    {
        return imu.getRobotYawPitchRollAngles().getYaw();
    }

}
