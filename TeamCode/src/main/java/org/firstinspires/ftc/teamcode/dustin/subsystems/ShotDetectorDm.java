package org.firstinspires.ftc.teamcode.dustin.subsystems;

import com.bylazar.configurables.annotations.Configurable;

import java.util.ArrayDeque;
import java.util.Iterator;

/**
 * Spots each ball going through the flywheel from the dip in its speed: the only proof a ball
 * was actually launched (a FEED press may push nothing, or several balls while held).
 *
 * Tuned on the 2026-12-01 shooting tests: a ball drops the wheel 120-450 RPM for 0.2-1.5 s; with
 * no ball the speed wanders under ~70 RPM (the hub's fast reading moves in ~43 RPM steps).
 *
 * A dip counts once the fast reading falls DIP_RPM below the highest averaged speed of the last
 * HISTORY_MS, while the flywheel is on and its target hasn't changed for STEADY_MS (so turning
 * the target down isn't a shot). The shot's speed, hitRpm, is the averaged speed at the last
 * moment the fast reading was still within STEP_RPM of that high: the wheel's speed as the ball
 * touched it. The dip ends when the speed is back within REARM_RPM of hitRpm (at least
 * REARM_MIN_MS after it started, so one dip isn't split in two), or after DIP_TIMEOUT_MS.
 */
@Configurable
public class ShotDetectorDm {

    public static double DIP_RPM = 120;
    public static double STEP_RPM = 45;
    public static double STEADY_MS = 400;
    public static double HISTORY_MS = 500;
    public static double REARM_RPM = 60;
    public static double REARM_MIN_MS = 300;
    public static double DIP_TIMEOUT_MS = 3000;

    /** One ball through the flywheel. */
    public static final class Shot {
        public final int number;
        /** When the dip was detected (the caller's clock, ms). */
        public final long detectedMs;
        /** Averaged flywheel speed as the ball touched the wheel. */
        public final double hitRpm;
        public final double targetRpm;
        private double lowestRpm;
        private long endMs = -1;

        Shot(int number, long detectedMs, double hitRpm, double targetRpm, double rpm) {
            this.number = number;
            this.detectedMs = detectedMs;
            this.hitRpm = hitRpm;
            this.targetRpm = targetRpm;
            this.lowestRpm = rpm;
        }

        /** How far the speed fell (final once done()). */
        public double dipRpm() {
            return hitRpm - lowestRpm;
        }

        /** From detection until the speed was back, ms; -1 until done(). */
        public long recoveryMs() {
            return endMs < 0 ? -1 : endMs - detectedMs;
        }

        public boolean done() {
            return endMs >= 0;
        }
    }

    private final ArrayDeque<double[]> history = new ArrayDeque<>();   // {ms, rpm, avgRpm}
    private double lastTarget = Double.NaN;
    private long targetSinceMs;
    private Shot current;
    private Shot finished;
    private int count;

    /**
     * Call every loop with the flywheel's state. Returns the new Shot on the loop its dip is
     * detected, else null. spinning should be false while the encoder is faulty.
     */
    public Shot update(long nowMs, boolean spinning, double targetRpm, double rpm, double avgRpm) {
        finished = null;
        if (!spinning || Double.isNaN(rpm) || Double.isNaN(avgRpm)) {
            endDip(nowMs);
            history.clear();
            lastTarget = Double.NaN;
            return null;
        }
        if (targetRpm != lastTarget) {
            lastTarget = targetRpm;
            targetSinceMs = nowMs;
        }
        Shot detected = null;
        if (current != null) {
            current.lowestRpm = Math.min(current.lowestRpm, rpm);
            boolean back = rpm >= current.hitRpm - REARM_RPM && nowMs - current.detectedMs >= REARM_MIN_MS;
            if (back || nowMs - current.detectedMs > DIP_TIMEOUT_MS) {
                endDip(nowMs);
                history.clear();   // start fresh: the recovery isn't a baseline
            }
        } else if (nowMs - targetSinceMs >= STEADY_MS && history.size() > 3) {
            double high = Double.NEGATIVE_INFINITY;
            for (double[] sample : history) {
                high = Math.max(high, sample[2]);
            }
            if (rpm < high - DIP_RPM) {
                double hit = high;
                Iterator<double[]> newestFirst = history.descendingIterator();
                while (newestFirst.hasNext()) {
                    double[] sample = newestFirst.next();
                    if (sample[1] >= high - STEP_RPM) {
                        hit = sample[2];
                        break;
                    }
                }
                current = new Shot(++count, nowMs, hit, targetRpm, rpm);
                detected = current;
            }
        }
        if (current == null) {
            history.addLast(new double[] {nowMs, rpm, avgRpm});
            while (!history.isEmpty() && nowMs - history.peekFirst()[0] > HISTORY_MS) {
                history.removeFirst();
            }
        }
        return detected;
    }

    private void endDip(long nowMs) {
        if (current != null) {
            current.endMs = nowMs;
            finished = current;
            current = null;
        }
    }

    /** The shot whose dip ended in the last update() (its depth is now final), else null. */
    public Shot finished() {
        return finished;
    }

    /** The shot whose dip is still going on, else null. */
    public Shot inDip() {
        return current;
    }

    /** Balls detected so far. */
    public int count() {
        return count;
    }
}
