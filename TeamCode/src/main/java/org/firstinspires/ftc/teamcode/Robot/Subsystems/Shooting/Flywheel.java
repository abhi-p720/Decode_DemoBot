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

    // Last velocity actually pushed to the hub. setVelocity is a hub write every call, so we only
    // resend when the target changes (e.g. edited live from the dashboard). NaN forces the first write.
    private double lastVel = Double.NaN;

    public void init(HardwareMap hw)
    {
        flywheelMotorUp = hw.get(DcMotorEx.class, "flywheel_top");
        flywheelMotorDown = hw.get(DcMotorEx.class, "flywheel_bottom");
        flywheelMotorDown.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void loop()
    {
        if (vel != lastVel) {
            flywheelMotorUp.setVelocity(vel);
            flywheelMotorDown.setVelocity(vel);
            lastVel = vel;
        }
    }

    public void updateShooterVelocity(boolean increase)
    {
        if(increase)
        {
            vel += 100;
        }
        else
            vel -= 100;
    }
}
