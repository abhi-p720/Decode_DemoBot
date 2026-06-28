package org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooting;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Config
public class Flywheel {

    public static double vel = 600;
    public DcMotorEx flywheelMotorUp = null;
    public DcMotorEx flywheelMotorDown = null;

    public void init(HardwareMap hw)
    {
        flywheelMotorUp = hw.get(DcMotorEx.class, "flywheel_top");
        flywheelMotorDown = hw.get(DcMotorEx.class, "flywheel_bottom");
        flywheelMotorDown.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void loop()
    {
        flywheelMotorUp.setVelocity(vel);
        flywheelMotorDown.setVelocity(vel);
    }
}
