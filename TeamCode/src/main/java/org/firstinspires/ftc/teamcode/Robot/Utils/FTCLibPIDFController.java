package org.firstinspires.ftc.teamcode.Robot.Utils;

/**
 * This is a PID controller (https://en.wikipedia.org/wiki/PID_controller)
 * for your robot. Internally, it performs all the calculations for you.
 * You need to tune your values to the appropriate amounts in order
 * to properly utilize these calculations.
 * <p>
 * The equation we will use is:
 * u(t) = kP * e(t) + kI * int(0,t)[e(t')dt'] + kD * e'(t) + kF
 * where e(t) = r(t) - y(t) and r(t) is the setpoint and y(t) is the
 * measured value. If we consider e(t) the positional error, then
 * int(0,t)[e(t')dt'] is the total error and e'(t) is the velocity error.
 */
public class FTCLibPIDFController {

    private double kP, kI, kD, kF;
    private double setPoint;
    private double measuredValue;
    private double minIntegral, maxIntegral;

    private double errorVal_p;
    private double errorVal_v;

    // Low-pass filter on the derivative term. The analog (Axon) encoder is noisy, and
    // differentiating raw noise / a tiny loop period makes D amplify jitter instead of
    // damping it. This EMA smooths the derivative so D is actually usable.
    // 0 = no filtering (raw, noisy); closer to 1 = heavier smoothing (more lag).
    private double derivFilter = 0.8;
    private double filteredDeriv = 0;

    // Smallest loop period (seconds) we'll divide by when computing the derivative. Guards
    // against timing jitter producing a tiny dt and an exploding velocity estimate.
    private static final double MIN_DT = 1e-3;

    private double totalError;
    private double prevErrorVal;
    private double prevMeasuredValue;

    private double errorTolerance_p = 0.05;
    private double errorTolerance_v = Double.POSITIVE_INFINITY;

    private double lastTimeStamp;
    private double period;

    /**
     * The base constructor for the PIDF controller
     */
    public FTCLibPIDFController(double kp, double ki, double kd, double kf) {
        this(kp, ki, kd, kf, 0, 0);
    }

    /**
     * This is the full constructor for the PIDF controller. Our PIDF controller
     * includes a feed-forward value which is useful for fighting friction and gravity.
     * Our errorVal represents the return of e(t) and prevErrorVal is the previous error.
     *
     * @param sp The setpoint of the pid control loop.
     * @param pv The measured value of he pid control loop. We want sp = pv, or to the degree
     *           such that sp - pv, or e(t) < tolerance.
     */
    public FTCLibPIDFController(double kp, double ki, double kd, double kf, double sp, double pv) {
        kP = kp;
        kI = ki;
        kD = kd;
        kF = kf;

        setPoint = sp;
        measuredValue = pv;

        minIntegral = -1.0;
        maxIntegral = 1.0;

        lastTimeStamp = 0;
        period = 0;

        errorVal_p = setPoint - measuredValue;
        reset();
    }

    public void reset() {
        totalError = 0;
        prevErrorVal = 0;
        prevMeasuredValue = 0;
        filteredDeriv = 0;
        lastTimeStamp = 0;
    }

    /**
     * Sets the derivative low-pass smoothing factor in [0, 1).
     * 0 = raw derivative (noisiest), higher = smoother but laggier. Default 0.8.
     */
    public void setDerivativeFilter(double alpha) {
        if (alpha < 0) alpha = 0;
        if (alpha > 0.99) alpha = 0.99;
        derivFilter = alpha;
    }

    public double getDerivativeFilter() {
        return derivFilter;
    }

    /**
     * Sets the error which is considered tolerable for use with {@link #atSetPoint()}.
     *
     * @param positionTolerance Position error which is tolerable.
     */
    public void setTolerance(double positionTolerance) {
        setTolerance(positionTolerance, Double.POSITIVE_INFINITY);
    }

    /**
     * Sets the error which is considered tolerable for use with {@link #atSetPoint()}.
     *
     * @param positionTolerance Position error which is tolerable.
     * @param velocityTolerance Velocity error which is tolerable.
     */
    public void setTolerance(double positionTolerance, double velocityTolerance) {
        errorTolerance_p = positionTolerance;
        errorTolerance_v = velocityTolerance;
    }

    /**
     * Returns the current setpoint of the PIDFController.
     *
     * @return The current setpoint.
     */
    public double getSetPoint() {
        return setPoint;
    }

    /**
     * Sets the setpoint for the PIDFController
     *
     //* @param sp The desired setpoint.
     */
    public static double AngleDifference(double angle1, double angle2) {
        return Math.IEEEremainder(angle2 - angle1, 2 * Math.PI);
    }

    public void setSetPoint(double sp) {
        setPoint = sp;
        errorVal_p = AngleDifference(setPoint, measuredValue);
    }

    /**
     * Returns true if the error is within the percentage of the total input range, determined by
     * {@link #setTolerance}.
     *
     * @return Whether the error is within the acceptable bounds.
     */
    public boolean atSetPoint() {
        return Math.abs(errorVal_p) < errorTolerance_p && Math.abs(errorVal_v) < errorTolerance_v;
    }

    /**
     * @return the PIDF coefficients
     */
    public double[] getCoefficients() {
        return new double[] { kP, kI, kD, kF };
    }

    /**
     * @return the positional error e(t)
     */
    public double getPositionError() {
        return errorVal_p;
    }

    /**
     * @return the tolerances of the controller
     */
    public double[] getTolerance() {
        return new double[] { errorTolerance_p, errorTolerance_v };
    }

    /**
     * @return the velocity error e'(t)
     */
    public double getVelocityError() {
        return errorVal_v;
    }

    /**
     * Calculates the next output of the PIDF controller.
     *
     * @return the next output using the current measured value via
     * {@link #calculate(double)}.
     */
    public double calculate() {
        return calculate(measuredValue);
    }

    /**
     * Calculates the next output of the PIDF controller.
     *
     * @param pv The given measured value.
     * @param sp The given setpoint.
     * @return the next output using the given measurd value via
     * {@link #calculate(double)}.
     */
    public double calculate(double pv, double sp) {
        // set the setpoint to the provided value
        setSetPoint(sp);
        return calculate(pv);
    }

    /**
     * Calculates the control value, u(t).
     *
     * @param pv The current measurement of the process variable.
     * @return the value produced by u(t).
     */
    public double calculate(double pv) {
        // --- timing ---
        double currentTimeStamp = (double) System.nanoTime() / 1E9;
        if (lastTimeStamp == 0) lastTimeStamp = currentTimeStamp;
        period = currentTimeStamp - lastTimeStamp;
        lastTimeStamp = currentTimeStamp;

        // --- positional error, wrapped to [-pi, pi] ---
        // errorVal_p = (pv - setPoint) wrapped. This is the NEGATED textbook error, which is fine:
        // the steering servo direction is wired so kP*errorVal_p is negative feedback.
        prevErrorVal = errorVal_p;
        errorVal_p = AngleDifference(setPoint, pv);
        measuredValue = pv;

        // --- derivative on measurement: wrap-safe, jitter-safe, low-pass filtered ---
        // Differentiate the MEASUREMENT (not the error) so a setpoint step doesn't cause a kick.
        // Use AngleDifference for the delta: a raw (pv - prev) subtraction jumps by ~2*pi when the
        // absolute encoder rolls over 0/2*pi, which was injecting a massive false velocity into D.
        // Clamp dt so a tiny loop period can't blow the velocity up. Sign is +d(pv)/dt, which is the
        // correct damping direction given errorVal_p = (pv - sp).
        double rawDeriv = 0;
        if (period > 1E-6) { // skip the very first sample after a reset (period == 0)
            double dt = Math.max(period, MIN_DT);
            double dMeasured = AngleDifference(prevMeasuredValue, pv); // wrapped (pv - prev)
            rawDeriv = dMeasured / dt;
        }
        filteredDeriv = derivFilter * filteredDeriv + (1.0 - derivFilter) * rawDeriv;
        errorVal_v = filteredDeriv;
        prevMeasuredValue = pv;

        // --- integral of the wrapped error ---
        totalError += period * errorVal_p;
        totalError = totalError < minIntegral ? minIntegral : Math.min(maxIntegral, totalError);

        // --- rest deadband ---
        // A CRServo is velocity-commanded (power ~ steering speed), so any nonzero output at rest --
        // from D noise or the F feedforward -- just buzzes the pod forever. Once we're inside the
        // tolerance band, stop the servo completely and bleed the integral so it can't wind up.
        if (Math.abs(errorVal_p) < errorTolerance_p) {
            totalError = 0;
            errorVal_v = 0;
            return 0;
        }

        // F: constant static-friction feedforward in the direction of the error. We're guaranteed
        // outside tolerance here, so signum() can't chatter across the setpoint.
        double fTerm = kF * Math.signum(errorVal_p);

        // u(t) = P + I + D + F, all consistent with errorVal_p = (pv - sp)
        return kP * errorVal_p + kI * totalError + kD * errorVal_v + fTerm;
    }

    public void setPIDF(double kp, double ki, double kd, double kf) {
        kP = kp;
        kI = ki;
        kD = kd;
        kF = kf;
    }

    public void setIntegrationBounds(double integralMin, double integralMax) {
        minIntegral = integralMin;
        maxIntegral = integralMax;
    }

    public void clearTotalError() {
        totalError = 0;
    }

    public void setP(double kp) {
        kP = kp;
    }

    public void setI(double ki) {
        kI = ki;
    }

    public void setD(double kd) {
        kD = kd;
    }

    public void setF(double kf) {
        kF = kf;
    }

    public double getP() {
        return kP;
    }

    public double getI() {
        return kI;
    }

    public double getD() {
        return kD;
    }

    public double getF() {
        return kF;
    }

    public double getPeriod() {
        return period;
    }
}