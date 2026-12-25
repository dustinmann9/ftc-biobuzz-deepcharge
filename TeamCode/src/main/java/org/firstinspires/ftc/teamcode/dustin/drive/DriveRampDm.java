package org.firstinspires.ftc.teamcode.dustin.drive;

import org.firstinspires.ftc.teamcode.dustin.teleop.DriverSettingsDm;

/**
 * Limits how fast the driver's drive powers can change, to cut the current spikes that sag the
 * battery. A drivetrain going from stopped to fast in one loop pulls near-stall current: in the
 * TeleOp recordings up to 2026-12-22, a jump from stopped dropped the battery 0.71 V (median,
 * 1.5 V for the worst tenth, 4.2 V at most) within 0.6 s, against 0.00 V while driving steadily.
 *
 * Each axis (forward, left, turn) moves toward the stick at most DriverSettingsDm.ACCEL_PER_S
 * while speeding up and DECEL_PER_S while slowing down. A reversal (forward to backward) first
 * slows to zero, then speeds up the other way: a direct reversal draws the most current of all.
 * A rate of 0 or less turns that limit off.
 */
public class DriveRampDm {

    /** Longest loop gap used for one step, so a stalled loop doesn't allow a jump. */
    private static final double MAX_DT_S = 0.1;

    private double forward, left, turn;
    private long lastNs = -1;

    /** Ramped forward / left / turn toward the given targets (driver's frame, after speed scaling). */
    public double[] step(double targetForward, double targetLeft, double targetTurn) {
        long now = System.nanoTime();
        double dt = lastNs < 0 ? 0 : Math.min(MAX_DT_S, (now - lastNs) / 1e9);
        lastNs = now;
        forward = approach(forward, targetForward, dt);
        left = approach(left, targetLeft, dt);
        turn = approach(turn, targetTurn, dt);
        return new double[] { forward, left, turn };
    }

    /** Back to stopped: used when something else drives (lock, drive to shot), so manual driving ramps up from zero again. */
    public void reset() {
        forward = 0;
        left = 0;
        turn = 0;
        lastNs = -1;
    }

    /** True while the output is still catching up with the stick. */
    public boolean limiting(double targetForward, double targetLeft, double targetTurn) {
        return Math.abs(forward - targetForward) > 1e-3 || Math.abs(left - targetLeft) > 1e-3
                || Math.abs(turn - targetTurn) > 1e-3;
    }

    static double approach(double current, double target, double dt) {
        boolean reversingOrStopping = current != 0 && Math.signum(target) != Math.signum(current);
        if (reversingOrStopping) {
            // Stopping, or the first half of a reversal: slow to zero. Once there, the next
            // steps speed up toward the target at ACCEL_PER_S.
            return moveToward(current, 0, DriverSettingsDm.DECEL_PER_S, dt);
        }
        boolean speedingUp = Math.abs(target) > Math.abs(current);
        return moveToward(current, target, speedingUp ? DriverSettingsDm.ACCEL_PER_S : DriverSettingsDm.DECEL_PER_S, dt);
    }

    private static double moveToward(double current, double target, double ratePerS, double dt) {
        if (ratePerS <= 0) {
            return target;
        }
        double maxStep = ratePerS * dt;
        double diff = target - current;
        return Math.abs(diff) <= maxStep ? target : current + Math.signum(diff) * maxStep;
    }
}
