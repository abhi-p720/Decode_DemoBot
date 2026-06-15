package org.firstinspires.ftc.teamcode.Robot.Telemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot.Robot;

public class TelemetryManager {

    Telemetry telemetry;
    Robot robot = null;

    public void init(Telemetry t, Robot robot)
    {
        telemetry = t;
        this.robot = robot;
    }

    public void update()
    {
        telemetry.addData("Angle", robot.drive.getTargetAngleDegrees());
        telemetry.addData("Power", robot.drive.getPower());
        telemetry.addData("X", robot.drive.getX());
        telemetry.addData("Y", robot.drive.getY());
        telemetry.addData("FL Voltage", Math.toDegrees(robot.drive.swerveManager.getEncoderVoltageFL()));
        telemetry.addData("FR Voltage", Math.toDegrees(robot.drive.swerveManager.getEncoderVoltageFR()));
        telemetry.addData("BL Voltage", Math.toDegrees(robot.drive.swerveManager.getEncoderVoltageBL()));
        telemetry.addData("BR Voltage", Math.toDegrees(robot.drive.swerveManager.getEncoderVoltageBR()));
        telemetry.addData("FL Power", robot.drive.swerveManager.getServoPowerFL());
        telemetry.addData("FR Power", robot.drive.swerveManager.getServoPowerFR());
        telemetry.addData("BL Power", robot.drive.swerveManager.getServoPowerBL());
        telemetry.addData("BR Power", robot.drive.swerveManager.getServoPowerBR());
        telemetry.addData("Angles the Pods are going to", robot.drive.swerveManager.getTargetAngle());
//        telemetry.addData("Is Reversed", robot.drive.isReversed());
        telemetry.addData("Current Angle", robot.drive.currAngle());
        telemetry.update();
    }

    public void teleOpUpdate()
    {
        telemetry.addData("Angle", robot.drive.getTargetAngleDegrees());
        telemetry.addData("Power", robot.drive.getPower());
        telemetry.addData("X", robot.drive.getX());
        telemetry.addData("Y", robot.drive.getY());
        telemetry.addData("FL Voltage", Math.toDegrees(robot.drive.swerveManager.getEncoderVoltageFL()));
        telemetry.addData("FR Voltage", Math.toDegrees(robot.drive.swerveManager.getEncoderVoltageFR()));
        telemetry.addData("BL Voltage", Math.toDegrees(robot.drive.swerveManager.getEncoderVoltageBL()));
        telemetry.addData("BR Voltage", Math.toDegrees(robot.drive.swerveManager.getEncoderVoltageBR()));
        telemetry.addData("FL Power", robot.drive.swerveManager.getServoPowerFL());
        telemetry.addData("FR Power", robot.drive.swerveManager.getServoPowerFR());
        telemetry.addData("BL Power", robot.drive.swerveManager.getServoPowerBL());
        telemetry.addData("BR Power", robot.drive.swerveManager.getServoPowerBR());
        telemetry.addData("Angles the Pods are going to", robot.drive.swerveManager.getTargetAngle());
//        telemetry.addData("Is Reversed", robot.drive.isReversed());
        telemetry.addData("Current Angle", robot.drive.currAngle());
        telemetry.addData("Heading angle (DEGREES)", robot.odometry.getPinpointPose().getHeading(AngleUnit.DEGREES));
        telemetry.addData("Heading Diff", robot.drive.getDiff());
        telemetry.addData("Nearest Angle", robot.drive.getNearestAngleAll());
        telemetry.update();
    }
}
