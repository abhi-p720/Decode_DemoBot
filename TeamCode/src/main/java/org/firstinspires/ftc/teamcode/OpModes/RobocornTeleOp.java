package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.Robot;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry.DriverHubOdo;
import org.firstinspires.ftc.teamcode.Robot.Subsystems.Odometry.PinpointOdometry;
import org.firstinspires.ftc.teamcode.Robot.Telemetry.TelemetryManager;

// ===================== PHOTON (currently OFF) =====================
// The loop-time benchmark below ("Loop BEST (ms)" in telemetry) works right now, with or without
// Photon -- run it first to capture your BASELINE numbers.
//
// To turn Photon ON later you must do TWO things:
//   1. Enable the Photon dependency in build.dependencies.gradle. Its JitPack build is currently
//      broken, so this means vendoring the PhotonCore source as a local module first (see the note
//      there). Once that resolves, uncomment the import + @Photon annotation below.
//   2. Redeploy and compare "Loop BEST (ms)" against your baseline -- lower = faster.
// Also: when Photon is ON, back out the manual bulk caching in Robot.java (Photon manages bulk
// reads itself), otherwise the two fight over when the cache is cleared.
// import com.outoftheboxrobotics.photoncore.Photon;
// =================================================================

// @Photon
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
//        telemetryManager.init(telemetry, robot);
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
//        telemetryManager.teleOpUpdate();
    }

    @Override
    public void stop() {

    }
}
