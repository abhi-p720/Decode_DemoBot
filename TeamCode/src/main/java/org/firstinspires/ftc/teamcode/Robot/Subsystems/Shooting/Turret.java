package org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooting;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Turret {

    public DcMotorEx turret = null;
    private double speed = 0;

    // Encoder ticks. Operating range is +/- TRAVEL_LIMIT; power tapers to zero across the last
    // SLOWDOWN_ZONE ticks so the turret eases into its stop instead of slamming it. Past HARD_LIMIT
    // (a safety margin outside the range, e.g. bumped by hand) it actively drives back in.
    private static final double TRAVEL_LIMIT  = 500;
    private static final double SLOWDOWN_ZONE = 150;
    private static final double HARD_LIMIT    = 650;
    private static final double MANUAL_SCALE  = 0.4;   // driver authority over raw stick
    private static final double RETURN_POWER  = 0.3;   // recovery drive when past the hard limit

    private double lastPower = Double.NaN;

    public void init(HardwareMap hw)
    {
        turret = hw.get(DcMotorEx.class, "turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void loop() {
        double pos = getTurretPosition();
        double cmd = speed * MANUAL_SCALE;

        if (pos > HARD_LIMIT) {
            cmd = -RETURN_POWER;                       // overtravelled +; pull back
        } else if (pos < -HARD_LIMIT) {
            cmd = RETURN_POWER;                        // overtravelled -; pull back
        } else if (cmd > 0 && pos > TRAVEL_LIMIT - SLOWDOWN_ZONE) {
            cmd *= clamp01((TRAVEL_LIMIT - pos) / SLOWDOWN_ZONE);   // ease into the + limit
        } else if (cmd < 0 && pos < -TRAVEL_LIMIT + SLOWDOWN_ZONE) {
            cmd *= clamp01((TRAVEL_LIMIT + pos) / SLOWDOWN_ZONE);   // ease into the - limit
        }
        // Note: driving *away* from a limit is never tapered, so recovery is always full-speed.

        setPower(cmd);
    }

    private void setPower(double power)
    {
        if (power != lastPower) {
            turret.setPower(power);
            lastPower = power;
        }
    }

    public void setSpeed(double speedTarget)
    {
        speed = speedTarget;
    }

    public double getTurretPosition()
    {
        return turret.getCurrentPosition();
    }

    private static double clamp01(double v)
    {
        return v < 0 ? 0 : (v > 1 ? 1 : v);
    }
}
