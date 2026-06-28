package org.firstinspires.ftc.teamcode.Robot.Utils;

/**
 * Dead-simple PIDF built specifically for swerve steering (an absolute-angle CRServo loop).
 *
 * Design choices that keep it simple AND correct:
 *  - Everything is angle-wrapped, so crossing the 0/360 encoder seam never produces a fake jump.
 *  - The derivative is just the change in measured angle per loop (no timers, no dt division) -- a
 *    CRServo is velocity-commanded, so per-loop velocity feedback is exactly what damps it.
 *  - A small rest deadband stops the servo once it's close enough, so it can't buzz at the target.
 *  - One optional low-pass on the derivative tames analog-encoder noise; leave it default.
 *
 * Sign convention: error = wrap(measured - target). This matches the old controller, so the
 * existing servo directions / reversed flags still work unchanged.
 */
public class SwervePIDF {

    private double kP, kI, kD, kF;
    private double tolerance = 0.03;        // radians; inside this we stop the servo
    private double derivSmoothing = 0.6;    // 0 = raw derivative, ->1 = smoother (more lag)

    private double integral = 0;
    private double prevMeasured = 0;
    private double prevNanos = 0;
    private double smoothedDeriv = 0;
    private boolean hasPrev = false;

    // Smallest loop time (s) we'll divide by, so a jittery short loop can't blow the velocity up.
    private static final double MIN_DT = 1e-3;
    // Max believable steering velocity (rad/s). Clamps out aliasing/garbage so a single bad sample
    // can't flip D's sign and fling the pod.
    private static final double MAX_DERIV = 40.0;
    // Hard cap on the D term's contribution to the output. A CRServo is velocity-commanded, so an
    // oversized D term feeds back on itself and spins the pod in circles; this bounds its authority.
    private static final double D_TERM_CAP = 0.6;

    public SwervePIDF(double kP, double kI, double kD, double kF) {
        setPIDF(kP, kI, kD, kF);
    }

    public void setPIDF(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    public void setTolerance(double tolerance) {
        this.tolerance = tolerance;
    }

    /** 0 = raw derivative (noisiest), closer to 1 = smoother but laggier. Default 0.6. */
    public void setDerivativeSmoothing(double s) {
        derivSmoothing = Math.max(0, Math.min(0.95, s));
    }

    public void reset() {
        integral = 0;
        smoothedDeriv = 0;
        prevNanos = 0;
        hasPrev = false;
    }

    /**
     * @param measured current pod angle (radians)
     * @param target   desired pod angle (radians)
     * @return servo power in [-1, 1]
     */
    public double calculate(double measured, double target) {
        double error = wrap(measured - target);   // (pv - sp), wrapped to [-pi, pi]

        // Loop time and the wrap-safe change in measured angle since last call. Computed every
        // call (even when parked) so the velocity scale stays correct. wrap() on the delta stops
        // the 0/2*pi encoder seam from looking like a giant jump.
        double now = (double) System.nanoTime() / 1e9;
        double dt = hasPrev ? (now - prevNanos) : 0.0;
        double dMeasured = hasPrev ? wrap(measured - prevMeasured) : 0.0;
        prevNanos = now;
        prevMeasured = measured;
        hasPrev = true;

        // Close enough: stop completely. Prevents a velocity-commanded servo from buzzing at rest.
        if (Math.abs(error) < tolerance) {
            integral = 0;
            smoothedDeriv = 0;
            return 0;
        }

        // Angular velocity of the measurement in rad/s (NOT per-loop -- dividing by dt is what
        // gives D real authority at sane gains). dt is floored so a tiny loop can't spike it.
        double rawDeriv = (dt > 1e-6) ? dMeasured / Math.max(dt, MIN_DT) : 0.0;
        rawDeriv = clamp(rawDeriv, -MAX_DERIV, MAX_DERIV);   // kill aliasing / garbage spikes
        smoothedDeriv = derivSmoothing * smoothedDeriv + (1 - derivSmoothing) * rawDeriv;

        integral += error;
        integral = clamp(integral, -1.0, 1.0);

        // Bound D's authority so it can damp but never dominate and run the pod away.
        double dTerm = clamp(kD * smoothedDeriv, -D_TERM_CAP, D_TERM_CAP);

        double output = kP * error
                      + kI * integral
                      + dTerm
                      + kF * Math.signum(error);

        return clamp(output, -1.0, 1.0);
    }

    private static double wrap(double angle) {
        return Math.IEEEremainder(angle, 2 * Math.PI);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
