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

    private static final double INTAKE_STALL_AMPS = 6.0;
    private static final double STALL_DEBOUNCE_S  = 0.1; //how long the stalling amp has to stay for it to stop
    private static final double SHOOT_TIME_S      = 2.0;   // how long the gate stays open to clear the shot

    private final ElapsedTime stateTimer = new ElapsedTime();  // time spent in the current state
    private final ElapsedTime stallTimer = new ElapsedTime();  // time intake current has been continuously high

    // Cache the last commanded outputs so we don't re-issue identical hub writes every loop.
    private double lastIntakePower = Double.NaN;
    private double lastServoPos    = Double.NaN;

    private enum TransferState
    {
        STOPPED,
        INTAKING,
        SHOOTING
    }

    private TransferState transferState = TransferState.STOPPED;

    private void setState(TransferState s)
    {
        if (s != transferState) {
            transferState = s;
            stateTimer.reset();
            stallTimer.reset();
        }
    }

    public void nextState()
    {
        TransferState[] states = TransferState.values();
        TransferState next = transferState;
        do {
            next = states[(next.ordinal() + 1) % states.length];
        } while (next == TransferState.SHOOTING);   
        setState(next);
    }

    public void shoot()
    {
        setState(TransferState.SHOOTING);
    }

    public void continueIntaking()
    {
        setState(TransferState.INTAKING);
    }

    public void init(HardwareMap hw)
    {
        intake = hw.get(DcMotorEx.class, "intake");
        transferServo = hw.get(Servo.class, "gate");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void loop()
    {
        switch (transferState)
        {
            case INTAKING:
                setIntakePower(1);
                setServo(transferClosed);
                if (getIntakeCurrent() < INTAKE_STALL_AMPS) {
                    stallTimer.reset();
                } else if (stallTimer.seconds() > STALL_DEBOUNCE_S) {
                    setState(TransferState.STOPPED);
                }
                break;
            case STOPPED:
                setIntakePower(0);
                setServo(transferClosed);
                break;
            case SHOOTING:
                setIntakePower(1);
                setServo(transferOpen);
                if (stateTimer.seconds() > SHOOT_TIME_S) {
                    setState(TransferState.STOPPED);
                }
                break;
        }
    }

    private void setIntakePower(double power)
    {
        if (power != lastIntakePower) {
            intake.setPower(power);
            lastIntakePower = power;
        }
    }

    private void setServo(double pos)
    {
        if (pos != lastServoPos) {
            transferServo.setPosition(pos);
            lastServoPos = pos;
        }
    }
    public double getIntakeCurrent()
    {
        return intake.getCurrent(CurrentUnit.AMPS);
    }
}
