package org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooting;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Turret {

    public DcMotorEx turret = null;
    private double speed = 0;
    public void init(HardwareMap hw)
    {
       turret = hw.get(DcMotorEx.class, "turret");
       turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
       turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void loop() {
        double pos = getTurretPosition();
        if ((speed >= 0 && pos < 500) || (speed < 0 && pos > -500)) {
            turret.setPower(speed*0.4);
        } else
        {
            turret.setPower(0);
            if(pos < -650)
                turret.setPower(0.3);
            if(pos > 650)
                turret.setPower(-0.3);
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
}
