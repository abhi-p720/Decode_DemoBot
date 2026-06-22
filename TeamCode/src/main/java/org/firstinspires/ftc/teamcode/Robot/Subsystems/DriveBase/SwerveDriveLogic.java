package org.firstinspires.ftc.teamcode.Robot.Subsystems.DriveBase;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class SwerveDriveLogic {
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
    private final double[] servoAngleDiffs = new double[4];
    private final double[] newAngles       = new double[4];

    private final ElapsedTime timeSinceInput = new ElapsedTime();
    private double rampTime = 0.7;

    // --- Toggles ---
    private boolean normalizePower            = false;
    private boolean podAlignmentGate          = false;
    private double  podAlignmentGateThreshold = Math.toRadians(30);
    private boolean jitterSuppression         = false;
    private double  jitterThreshold           = Math.toRadians(2);
    private boolean expoEnabled               = false;
    private double  expoFactor                = 0.3;   // 0 = linear, 1 = full cubic

    public SwerveManager swerveManager = new SwerveManager();

    public void init(HardwareMap hw)
    {
        swerveManager.init(hw);
        timeSinceInput.reset();
        setNormalizePower(true);
        setJitterSuppression(true);
    }

    // Expo curve: blends linear and cubic for fine low-speed control.
    private double applyExpo(double v) {
        return expoFactor * v * v * v + (1.0 - expoFactor) * v;
    }

    public void updateGamePadCords(double x, double y, double r)
    {
        if (expoEnabled) {
            this.x = applyExpo(x);
            this.y = applyExpo(y);
            this.r = applyExpo(r);
        } else {
            this.x = x;
            this.y = y;
            this.r = r;
        }
    }

    public void loop()
    {
        // Single ADC read per pod — used by both currentAngles and turnToAngle below.
        swerveManager.refreshAngles();

        double cos = Math.cos(-robotHeading);
        double sin = Math.sin(-robotHeading);
        double fcX = x * cos - y * sin;
        double fcY = x * sin + y * cos;

        if (Math.abs(x) > 0.1 || Math.abs(y) > 0.1 || Math.abs(r) > 0.1) {
            angle = Math.atan2(fcX, fcY);

            currentAngles[0] = swerveManager.getAngleRadiansFL();
            currentAngles[1] = swerveManager.getAngleRadiansFR();
            currentAngles[2] = swerveManager.getAngleRadiansBL();
            currentAngles[3] = swerveManager.getAngleRadiansBR();

            newAngles[0] = Math.atan2(fcX + r, fcY + r);
            newAngles[1] = Math.atan2(fcX + r, fcY - r);
            newAngles[2] = Math.atan2(fcX - r, fcY + r);
            newAngles[3] = Math.atan2(fcX - r, fcY - r);

            for (int i = 0; i < 4; i++) {
                double candidate = newAngles[i];
                if (jitterSuppression) {
                    double delta = Math.abs(Math.IEEEremainder(candidate - prevAngleToGoTo[i], 2 * Math.PI));
                    if (delta < jitterThreshold) candidate = prevAngleToGoTo[i];
                }
                angleToGoTo[i] = candidate;
                prevAngleToGoTo[i] = candidate;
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
        double translationPower = Math.min(x*x + y*y, 1.0);

        double t = timeSinceInput.seconds();
        double ramp = (t >= rampTime) ? 1.0 : 0.5 * (1.0 - Math.cos(Math.PI * t / rampTime));

        double rampedTranslation = translationPower * ramp;
        double rotationPower = r * r;
        power = Math.min(rampedTranslation + rotationPower, 1.0);

        double maxPower = 0;
        for (int i = 0; i < 4; i++) {
            double angleDiff = servoAngleDiffs[i];

            if (podAlignmentGate && angleDiff > podAlignmentGateThreshold) {
                motorPowers[i] = 0.0;
                continue;
            }

            double mp = Math.abs(Math.cos(angleDiff) * rampedTranslation) + rotationPower;
            if (mp > 1.0) mp = 1.0;
            motorPowers[i] = mp;
            if (mp > maxPower) maxPower = mp;
        }

        if (normalizePower && maxPower > 0) {
            double scale = Math.min(power, 1.0) / maxPower;
            for (int i = 0; i < 4; i++) {
                double scaled = motorPowers[i] * scale;
                motorPowers[i] = scaled > 1.0 ? 1.0 : scaled;
            }
        }
    }

    private void returnNearestAngle()
    {
        for (int i = 0; i < 4; i++) {
            double diff = Math.IEEEremainder(angleToGoTo[i] - currentAngles[i], 2 * Math.PI);
            if (Math.abs(diff) > Math.PI / 2) {
                angleToGoTo[i] = Math.IEEEremainder(angleToGoTo[i] + Math.PI, 2 * Math.PI);
                isReversed[i] = true;
            } else {
                isReversed[i] = false;
            }
            servoAngleDiffs[i] = Math.abs(diff);
        }
        setPower();
    }

    public void setRampTime(double seconds)       { rampTime = seconds; }
    public void setNormalizePower(boolean enabled) { normalizePower = enabled; }
    public void setPodAlignmentGate(boolean enabled) { podAlignmentGate = enabled; }
    public void setPodAlignmentGateThreshold(double degrees) { podAlignmentGateThreshold = Math.toRadians(degrees); }
    public void setJitterSuppression(boolean enabled) { jitterSuppression = enabled; }
    public void setJitterThreshold(double degrees) { jitterThreshold = Math.toRadians(degrees); }

    /** Expo curve blends linear and cubic input. Factor 0 = fully linear, 1 = fully cubic.
     *  A value around 0.3 gives fine low-speed control while keeping full-speed unchanged. */
    public void setExpo(boolean enabled)       { expoEnabled = enabled; }
    public void setExpoFactor(double factor)   { expoFactor = Math.max(0, Math.min(1, factor)); }

    public void init_loop()
    {
        swerveManager.updateTargetAngleAll(0, 0, 0, 0);
        swerveManager.loop();
    }

    public void updateRobotHeading(double newHeading)
    {
        robotHeading = Math.toRadians(newHeading);
    }

    public double getX()                 { return x; }
    public double getY()                 { return y; }
    public double getPower()             { return power; }
    public double getTargetAngleDegrees() { return Math.toDegrees(angle); }
}
