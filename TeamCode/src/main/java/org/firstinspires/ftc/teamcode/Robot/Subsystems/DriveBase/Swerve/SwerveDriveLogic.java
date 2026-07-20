package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Swerve;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase.Drivetrain;

/**
 * Field-centric swerve drive.
 *
 * Each module's target is derived from proper swerve inverse kinematics: the wheel's velocity is
 * the sum of the translation vector and the rotation vector (omega x r) at that corner. The module
 * heading is the direction of that combined vector and the drive power is its magnitude. This is
 * what lets the outer wheels spin faster than the inner wheels during a combined translate+turn --
 * the previous implementation gave every wheel the same power, so the modules fought each other and
 * scrubbed instead of tracking a clean arc.
 *
 * Assumes a square-ish base (equal track width and wheelbase). For a rectangular base the rotation
 * contribution in X vs Y would need to be scaled by the half-width / half-length; expose that as a
 * constant here if the base is measurably non-square.
 */
public class SwerveDriveLogic implements Drivetrain {
    private double angle = 0;
    private double power = 0;
    private double x = 0;
    private double y = 0;
    private double r = 0;
    private double robotHeading = 0;

    private final double[] angleToGoTo     = new double[4];
    private final double[] prevAngleToGoTo = new double[4];
    private final double[] currentAngles   = new double[4];
    private final boolean[] isReversed     = new boolean[4];
    private final double[] motorPowers     = new double[4];
    private final double[] servoAngleDiffs = new double[4];   // remaining steering error (rad), 0..pi/2
    private final double[] moduleVx        = new double[4];   // per-module velocity, robot X
    private final double[] moduleVy        = new double[4];   // per-module velocity, robot Y
    private final double[] moduleSpeeds    = new double[4];   // |velocity| = raw wheel speed
    private final ElapsedTime timeSinceInput = new ElapsedTime();
    private double rampTime = 0.6;   // s to ramp from rest to full command (acceleration curve)

    // Ignore stick noise below this magnitude so the pods hold their last heading at rest.
    private static final double INPUT_DEADBAND = 0.1;

    // --- Toggles / shaping ---
    private boolean normalizePower    = false;
    private boolean jitterSuppression = false;
    private double  jitterThreshold   = Math.toRadians(2);
    // Response curve on the stick magnitude (direction preserved). 1 = linear, 2 = squared (fine
    // low-speed control, matches the old x^2 / r^2 feel), higher = even gentler off-center.
    private double  driveExponent     = 2.0;

    public SwerveManager swerveManager = new SwerveManager();

    public void init(HardwareMap hw)
    {
        swerveManager.init(hw);
        timeSinceInput.reset();
        setNormalizePower(true);
        setJitterSuppression(true);
    }

    public void init_loop()
    {
        swerveManager.updateTargetAngleAll(0, 0, 0, 0);
        swerveManager.loop();
    }

    public void updateRobotHeading(double newHeading)
    {
        robotHeading = newHeading;
    }

    public void updateGamePadCords(double x, double y, double r)
    {
        this.x = x;
        this.y = y;
        this.r = r;
    }

    public void loop()
    {
        swerveManager.refreshAngles();

        // Field-centric: rotate the field-relative stick vector into the robot frame by -heading.
        double cos = Math.cos(-robotHeading);
        double sin = Math.sin(-robotHeading);
        double fcX = x * cos - y * sin;
        double fcY = x * sin + y * cos;

        if (Math.abs(x) > INPUT_DEADBAND || Math.abs(y) > INPUT_DEADBAND || Math.abs(r) > INPUT_DEADBAND) {
            angle = Math.atan2(fcX, fcY);

            currentAngles[0] = swerveManager.getAngleRadiansFL();
            currentAngles[1] = swerveManager.getAngleRadiansFR();
            currentAngles[2] = swerveManager.getAngleRadiansBL();
            currentAngles[3] = swerveManager.getAngleRadiansBR();

            // --- input shaping: keep direction, curve the magnitude for finesse near center ---
            double transMag = Math.hypot(fcX, fcY);
            double shapedTrans = Math.pow(Math.min(transMag, 1.0), driveExponent);
            double sx = transMag > 1e-6 ? fcX / transMag * shapedTrans : 0.0;
            double sy = transMag > 1e-6 ? fcY / transMag * shapedTrans : 0.0;
            double sr = Math.copySign(Math.pow(Math.min(Math.abs(r), 1.0), driveExponent), r);

            // --- inverse kinematics: wheel velocity = translation + rotation at each corner ---
            moduleVx[0] = sx + sr;  moduleVy[0] = sy + sr;   // FL
            moduleVx[1] = sx + sr;  moduleVy[1] = sy - sr;   // FR
            moduleVx[2] = sx - sr;  moduleVy[2] = sy + sr;   // BL
            moduleVx[3] = sx - sr;  moduleVy[3] = sy - sr;   // BR

            for (int i = 0; i < 4; i++) {
                double candidate = Math.atan2(moduleVx[i], moduleVy[i]);
                if (jitterSuppression) {
                    double delta = Math.abs(Math.IEEEremainder(candidate - prevAngleToGoTo[i], 2 * Math.PI));
                    if (delta < jitterThreshold) candidate = prevAngleToGoTo[i];
                }
                angleToGoTo[i] = candidate;
                prevAngleToGoTo[i] = candidate;
                moduleSpeeds[i] = Math.hypot(moduleVx[i], moduleVy[i]);
            }

            returnNearestAngle();
            swerveManager.updateTargetAngleAll(angleToGoTo[0], angleToGoTo[1], angleToGoTo[2], angleToGoTo[3]);
            swerveManager.updatePower(motorPowers, isReversed);
        } else {
            swerveManager.resetPower();
            timeSinceInput.reset();
        }

        swerveManager.loop();
    }

    private void setPower()
    {
        double t = timeSinceInput.seconds();
        double ramp = (t >= rampTime) ? 1.0 : 0.5 * (1.0 - Math.cos(Math.PI * t / rampTime));

        double maxSpeed = 0;
        for (int i = 0; i < 4; i++) {
            if (moduleSpeeds[i] > maxSpeed) maxSpeed = moduleSpeeds[i];
        }
        // Desaturation: if any module wants > 1.0 scale the whole set down so ratios are preserved.
        double norm = (normalizePower && maxSpeed > 1.0) ? 1.0 / maxSpeed : 1.0;

        double maxCmd = 0;
        for (int i = 0; i < 4; i++) {
            double cmd = moduleSpeeds[i] * norm;
            // Throttle drive power by how far the pod still has to steer: full power only once
            // it's pointed the right way, so it never scrubs sideways while rotating into place.
            cmd *= Math.max(0.0, Math.cos(servoAngleDiffs[i]));
            cmd *= ramp;                    // smooth acceleration from rest -> less current spike / tipping
            if (cmd > 1.0) cmd = 1.0;
            else if (cmd < 0.0) cmd = 0.0;
            motorPowers[i] = cmd;
            if (cmd > maxCmd) maxCmd = cmd;
        }
        power = maxCmd;
    }

    private void returnNearestAngle()
    {
        for (int i = 0; i < 4; i++) {
            double diff = Math.IEEEremainder(angleToGoTo[i] - currentAngles[i], 2 * Math.PI);
            if (Math.abs(diff) > Math.PI / 2) {
                // Faster to spin the wheel backward than to steer > 90 deg: flip target and drive sign.
                angleToGoTo[i] = Math.IEEEremainder(angleToGoTo[i] + Math.PI, 2 * Math.PI);
                isReversed[i] = true;
                servoAngleDiffs[i] = Math.PI - Math.abs(diff);   // true remaining error after the flip
            } else {
                isReversed[i] = false;
                servoAngleDiffs[i] = Math.abs(diff);
            }
        }
        setPower();
    }

    public void setNormalizePower(boolean enabled) { normalizePower = enabled; }
    public void setJitterSuppression(boolean enabled) { jitterSuppression = enabled; }
    public void setDriveExponent(double e) { driveExponent = Math.max(1.0, e); }
    public double getX()                 { return x; }
    public double getY()                 { return y; }
    public double getPower()             { return power; }
    public double getTargetAngleDegrees() { return Math.toDegrees(angle); }
}
