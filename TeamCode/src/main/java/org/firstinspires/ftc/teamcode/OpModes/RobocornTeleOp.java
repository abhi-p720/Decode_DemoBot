package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry.DriverHubOdo;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry.PinpointOdometry;
import org.firstinspires.ftc.teamcode.Robot.Telemetry.TelemetryManager;

@TeleOp(name = "Robocorn TeleOp", group = "TeleOp")
public class RobocornTeleOp extends OpMode {

    private ElapsedTime runtime = new ElapsedTime();
    Robot robot = new Robot();
    TelemetryManager telemetryManager = new TelemetryManager();
    public PinpointOdometry odometry = new PinpointOdometry();

    public DriverHubOdo dHubOdo = new DriverHubOdo();
    @Override
    public void init()
    {
        odometry.init(hardwareMap, robot);
        dHubOdo.init(hardwareMap,robot);
        robot.init(gamepad1, gamepad2, hardwareMap, odometry, dHubOdo);
        telemetryManager.init(telemetry, robot);
    }

    @Override
    public void init_loop()
    {
        telemetry.addLine("Select drivetrain on gamepad1:");
        telemetry.addLine("  Y = Swerve   X = Tank   B = Mecanum");
        telemetry.addData("Selected", robot.initLoop());
        telemetry.update();
    }

    @Override
    public void start() {
        robot.start();
        runtime.reset();
    }

    @Override
    public void loop() {
        robot.loop();
        telemetryManager.teleOpUpdate();
    }

    @Override
    public void stop() {

    }
}
