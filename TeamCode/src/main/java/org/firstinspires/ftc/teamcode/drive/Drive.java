package org.firstinspires.ftc.teamcode.drive;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Drive {

    private DcMotor frontLeft  = null;
    private DcMotor frontRight = null;
    private DcMotor backLeft   = null;
    private DcMotor backRight  = null;

    private double leftStickX = 0;
    private double leftStickY = 0;
    private double rightStickX = 0;

    private double sensitivity = 0.1;

    private Gamepad gamepad1;

    public Drive() {

    }

    public void init(HardwareMap hardwareMap, Gamepad g1) {

        gamepad1 = g1;
        frontLeft  = hardwareMap.get(DcMotor.class, "LeftFront");
        frontRight = hardwareMap.get(DcMotor.class, "RightFront");
        backLeft   = hardwareMap.get(DcMotor.class, "LeftRear");
        backRight  = hardwareMap.get(DcMotor.class, "RightRear");

//        // Reverse left-side motors so forward power drives the robot forward
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

//        // Brake when power is zero instead of coasting
//        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void loop() {
        leftStickX = gamepad1.left_stick_x;
        leftStickY = -gamepad1.left_stick_y;
        rightStickX = gamepad1.right_stick_x;

        if (gamepad1.dpad_down)
        {
            if(sensitivity > 0.1)
            {
                sensitivity-= 0.1;
            }
        }

        if(gamepad1.dpad_up)
        {
            if(sensitivity < 1)
            {
                sensitivity+= 0.1;
            }
        }
        //Drive
        frontLeft.setPower((leftStickY + gamepad1.right_stick_x)*sensitivity);
        frontRight.setPower((leftStickY - gamepad1.right_stick_x)*sensitivity);
        backLeft.setPower((leftStickY + gamepad1.right_stick_x)*sensitivity);
        backRight.setPower((leftStickY - gamepad1.right_stick_x)*sensitivity);
    }

    public double getLeftStickX()
    {
        return leftStickX;
    }

    public double getLeftStickY()
    {
        return leftStickY;
    }
    public double getRightStickX()
    {
        return rightStickX;
    }
    public double getFL()
    {
        return frontLeft.getPower();
    }
    public double getFR()
    {
        return frontRight.getPower();
    }
    public double getRL()
    {
        return backLeft.getPower();
    }
    public double getRR()
    {
        return backRight.getPower();
    }




}
