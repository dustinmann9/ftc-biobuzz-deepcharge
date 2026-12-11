package org.firstinspires.ftc.teamcode.dustin.vision;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.dustin.subsystems.ShooterDm;

/**
 * Where the robot can shoot from, and with what flywheel speed and hood angle: the answers the
 * TeleOp's SHOT light needs (isInRange() && isAtRpm()).
 *
 * The table is the shots that went in during the Shooting Test, 2026-12-10 (recordings/2026-12-10,
 * dm_shots_1796950255822.csv), one row each: floor distance from the robot's center to the cell,
 * hood angle, and the flywheel speed that was set. Between two rows the speed and angle are
 * interpolated in a straight line; past either end they hold the end row's values.
 *
 *   isInRange()     the distance is known and within RANGE_MARGIN_IN of the recorded distances
 *   targetRpm()     interpolated from the table
 *   hoodAngleDeg()  interpolated from the table
 *   isAtRpm()       the averaged flywheel speed is within ShooterDm.RPM_TOLERANCE of targetRpm()
 *
 * Not used yet: the angle around the cell (offStraightDeg). All the shots were taken from within a
 * few degrees of straight on (from both the scoring and the audience cell).
 *
 * The TeleOp adds the operator's corrections on top (AimingDm.trimRpm/trimHood), so a table
 * that's a little off can still be shot with.
 */
@Configurable
public class ShotTableDm {

    /** How far outside the recorded distances a shot still counts as in range, inches. */
    public static double RANGE_MARGIN_IN = 3;

    /**
     * { distance in, hood deg, flywheel RPM }, sorted by distance. Hood degrees are uncalibrated
     * (HoodDm.CALIBRATED is false), the same as the Shooting Test shows and records.
     */
    private static final double[][] SHOTS = {
            {33.6, 51, 2250},   // shot 26, audience cell
            {35.5, 51, 2220},   // shot 162, scoring cell (camera lost the cell; robot still, last reading 2 s before)
            {37.8, 51, 2250},   // shot 36, audience cell (camera lost the cell; robot still, last reading 1 s before)
            {37.9, 51, 2245},   // shots 182 and 183, scoring cell
            {45.0, 52, 2300},   // shot 68, audience cell
            {64.9, 60, 2200},   // shot 118, scoring cell
    };
    private static final int HOOD = 1, RPM = 2;

    /**
     * Can a shot from here go in?
     *
     * @param distanceIn     floor distance from the robot's center to the cell, inches (NaN = unknown)
     * @param offStraightDeg how far around the cell from straight on, degrees (NaN = unknown); not used yet
     */
    public boolean isInRange(double distanceIn, double offStraightDeg) {
        return !Double.isNaN(distanceIn)
                && distanceIn >= SHOTS[0][0] - RANGE_MARGIN_IN
                && distanceIn <= SHOTS[SHOTS.length - 1][0] + RANGE_MARGIN_IN;
    }

    /** The flywheel speed for a shot from this distance, RPM. */
    public double targetRpm(double distanceIn) {
        return lookUp(distanceIn, RPM);
    }

    /** The hood angle for a shot from this distance, degrees. */
    public double hoodAngleDeg(double distanceIn) {
        return lookUp(distanceIn, HOOD);
    }

    /** Is the flywheel (averaged speed) at the speed this distance needs? */
    public boolean isAtRpm(double avgRpm, double distanceIn) {
        return Math.abs(avgRpm - targetRpm(distanceIn)) < ShooterDm.RPM_TOLERANCE;
    }

    /** One line for the dashboard: what the table says right now. */
    public String describe(double distanceIn) {
        if (Double.isNaN(distanceIn)) {
            return "no distance";
        }
        return String.format("%.0f in: %d RPM, hood %.0f deg%s", distanceIn, Math.round(targetRpm(distanceIn)),
                hoodAngleDeg(distanceIn), isInRange(distanceIn, Double.NaN) ? "" : " (out of range)");
    }

    /**
     * Straight-line interpolation of one column between the two rows around this distance; the end
     * rows past either end. An unknown distance gets the middle row, so the flywheel still spins up
     * to a sensible speed before the camera has the cell.
     */
    private static double lookUp(double distanceIn, int column) {
        if (Double.isNaN(distanceIn)) {
            return SHOTS[SHOTS.length / 2][column];
        }
        if (distanceIn <= SHOTS[0][0]) {
            return SHOTS[0][column];
        }
        for (int i = 1; i < SHOTS.length; i++) {
            if (distanceIn <= SHOTS[i][0]) {
                double[] a = SHOTS[i - 1], b = SHOTS[i];
                double t = (distanceIn - a[0]) / (b[0] - a[0]);
                return a[column] + t * (b[column] - a[column]);
            }
        }
        return SHOTS[SHOTS.length - 1][column];
    }
}
