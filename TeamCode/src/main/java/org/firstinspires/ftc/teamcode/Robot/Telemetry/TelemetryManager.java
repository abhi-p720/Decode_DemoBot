package org.firstinspires.ftc.teamcode.Robot.Telemetry;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Swerve.SwerveDriveLogic;
import org.firstinspires.ftc.teamcode.Robot.Utils.LoopTimer;

public class TelemetryManager {

    Telemetry telemetry;
    Robot robot = null;
    private final LoopTimer loopTimer = new LoopTimer();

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
        // Measure the full loop period once per iteration, before we build this frame's telemetry.
        loopTimer.update();

        addSwerveTelemetry();
        addLoopStats();
        telemetry.addData("Heading angle (DEGREES)", robot.dHubOdo.getAngle());
        telemetry.addData("turret pos", robot.turret.getTurretPosition());
        telemetry.addData("Intake Current", robot.transfer.getIntakeCurrent());
        telemetry.update();
    }

    // Loop-time benchmark. "Best" is the lowest loop time (fastest loop) seen this run -- the
    // headline number for comparing baseline vs. Photon. Best/worst/avg together show the spread.
    private void addLoopStats()
    {
        telemetry.addData("Loop BEST (ms)", "%.2f", loopTimer.getBestMs());
        telemetry.addData("Loop now (ms)",  "%.2f", loopTimer.getLastMs());
        telemetry.addData("Loop worst (ms)", "%.2f", loopTimer.getWorstMs());
        telemetry.addData("Loop Hz (now / avg / best)", "%.0f / %.0f / %.0f",
                loopTimer.getLastHz(), loopTimer.getAvgHz(), loopTimer.getBestHz());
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
