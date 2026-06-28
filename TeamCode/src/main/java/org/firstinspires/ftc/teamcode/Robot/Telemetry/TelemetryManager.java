package org.firstinspires.ftc.teamcode.Robot.Telemetry;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Swerve.SwerveDriveLogic;

public class TelemetryManager {

    Telemetry telemetry;
    Robot robot = null;

    public void init(Telemetry t, Robot robot)
    {
        // Mirror everything to both the Driver Station and FTC Dashboard.
        telemetry = new MultipleTelemetry(t, FtcDashboard.getInstance().getTelemetry());
        this.robot = robot;
    }

    public void update()
    {
        addSwerveTelemetry();
        telemetry.update();
    }

    public void teleOpUpdate()
    {
        addSwerveTelemetry();
        telemetry.addData("Heading angle (DEGREES)", robot.dHubOdo.getAngle());
        telemetry.addData("turret pos", robot.turret.getTurretPosition());
        telemetry.addData("Intake Current", robot.transfer.getIntakeVoltage());
        telemetry.update();
    }

    // The detailed swerve readouts only apply when a swerve drivetrain is selected.
    private void addSwerveTelemetry()
    {
        telemetry.addData("Drivetrain", robot.getSelectedType());
        if (!(robot.drive instanceof SwerveDriveLogic)) return;

        SwerveDriveLogic swerve = (SwerveDriveLogic) robot.drive;
        telemetry.addData("Angle", swerve.getTargetAngleDegrees());
        telemetry.addData("Power", swerve.getPower());
        telemetry.addData("X", swerve.getX());
        telemetry.addData("Y", swerve.getY());
        telemetry.addData("FL Voltage", Math.toDegrees(swerve.swerveManager.getAngleRadiansFL()));
        telemetry.addData("FR Voltage", Math.toDegrees(swerve.swerveManager.getAngleRadiansFR()));
        telemetry.addData("BL Voltage", Math.toDegrees(swerve.swerveManager.getAngleRadiansBL()));
        telemetry.addData("BR Voltage", Math.toDegrees(swerve.swerveManager.getAngleRadiansBR()));
        telemetry.addData("FL Power", swerve.swerveManager.getServoPowerFL());
        telemetry.addData("FR Power", swerve.swerveManager.getServoPowerFR());
        telemetry.addData("BL Power", swerve.swerveManager.getServoPowerBL());
        telemetry.addData("BR Power", swerve.swerveManager.getServoPowerBR());

    }
}
