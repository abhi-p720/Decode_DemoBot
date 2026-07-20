package org.firstinspires.ftc.teamcode.Robot.Utils;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Measures the wall-clock period of the OpMode loop so you can benchmark changes (e.g. toggling
 * PhotonFTC) with real numbers instead of feel.
 *
 * Call {@link #update()} exactly once per loop, at the same point every iteration. It records the
 * time since the previous call -- i.e. the full loop period, including robot logic, telemetry and
 * SDK overhead. The headline number is {@link #getBestMs()} (the lowest loop time seen), which is
 * the best-case the robot achieved; {@link #getWorstMs()} and {@link #getAvgHz()} give the fuller
 * picture. A short warm-up window is discarded so start-up jitter can't pollute the min.
 */
public class LoopTimer {

    private static final int WARMUP_SAMPLES = 5;   // ignore the first few loops (init jitter)

    private final ElapsedTime timer = new ElapsedTime();
    private int samples = 0;

    private double lastMs = 0;
    private double bestMs = Double.POSITIVE_INFINITY;   // lowest loop time -> fastest loop
    private double worstMs = 0;
    private double avgMs = 0;                            // running mean
    private long counted = 0;

    /** Call once per loop. The first call just starts the clock; each later call records a period. */
    public void update() {
        double ms = timer.milliseconds();
        timer.reset();

        // Skip the warm-up window entirely -- the first delta spans init and is meaningless.
        if (samples < WARMUP_SAMPLES) {
            samples++;
            return;
        }

        lastMs = ms;
        if (ms < bestMs) bestMs = ms;
        if (ms > worstMs) worstMs = ms;
        counted++;
        avgMs += (ms - avgMs) / counted;   // numerically stable running average
    }

    /** Reset all collected statistics (does not affect the next period measurement). */
    public void resetStats() {
        samples = 0;
        counted = 0;
        lastMs = 0;
        bestMs = Double.POSITIVE_INFINITY;
        worstMs = 0;
        avgMs = 0;
    }

    public double getLastMs()  { return lastMs; }
    public double getBestMs()  { return counted == 0 ? 0 : bestMs; }   // lowest loop time
    public double getWorstMs() { return worstMs; }
    public double getAvgMs()   { return avgMs; }

    public double getLastHz()  { return lastMs > 0 ? 1000.0 / lastMs : 0; }
    public double getBestHz()  { return getBestMs() > 0 ? 1000.0 / getBestMs() : 0; }  // fastest loop
    public double getAvgHz()   { return avgMs > 0 ? 1000.0 / avgMs : 0; }
}
