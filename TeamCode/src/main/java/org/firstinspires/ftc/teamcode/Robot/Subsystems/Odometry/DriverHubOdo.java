package org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry;

import com.qualcomm.hardware.bosch.BHI260IMU;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot.Robot;

public class DriverHubOdo {

    Robot robot = null;
    BHI260IMU imu = null;
    private double cachedYaw = 0;

    public void init(HardwareMap hw, Robot robot)
    {
        this.robot = robot;
        imu = hw.get(BHI260IMU.class, "imu");
        imu.resetYaw();
    }

    public void loop()
    {
        cachedYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        robot.drive.updateRobotHeading(cachedYaw);
    }

    public double getAngle()
    {
        return cachedYaw;
    }
}
