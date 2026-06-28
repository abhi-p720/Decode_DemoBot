package org.firstinspires.ftc.teamcode.Robot.Subsystems.Shooting;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Transfer {
    private DcMotorEx intake = null;
    private Servo transferServo = null;
    private double transferOpen = 0.195;
    private double transferClosed = 0.335;
    private ElapsedTime timer = new ElapsedTime();
    private enum TransferState
    {
        STOPPED,
        INTAKING,
        SHOOTING
    }

    public void nextState()
    {
        do {
            TransferState[] states = TransferState.values();
            transferState = states[(transferState.ordinal() + 1) % states.length];
        } while (transferState == TransferState.SHOOTING);
    }

    public void shoot()
    {
        transferState = TransferState.SHOOTING;
    }
    public void continueIntaking()
    {
        transferState = TransferState.INTAKING;
    }

    private TransferState transferState = TransferState.STOPPED;

    public void init(HardwareMap hw)
    {
        intake = hw.get(DcMotorEx.class, "intake");
        transferServo = hw.get(Servo.class, "gate");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void loop()
    {
        switch(transferState)
            {
                case INTAKING:
                    intake.setPower(1);
                    transferServo.setPosition(transferClosed);
                    if(getIntakeVoltage() > 6)
                    {if(timer.seconds() > 2) transferState = TransferState.STOPPED;}
                    break;
                case STOPPED:
                    intake.setPower(0);
                    transferServo.setPosition(transferClosed);
                    timer.reset();
                    break;
                case SHOOTING:
                    intake.setPower(1);
                    transferServo.setPosition(transferOpen);
                    if(timer.seconds() > 2) transferState = TransferState.STOPPED;
                    break;
            }
    }

    public double getIntakeVoltage()
    {
        return intake.getCurrent(CurrentUnit.AMPS);
    }

}
