package org.firstinspires.ftc.teamcode.dustin.vision;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.dustin.subsystems.ShooterDm;

/**
 * Where the robot can shoot from, and with what flywheel speed and hood angle: the answers the
 * TeleOp's SHOT light needs (isInRange() && isAtRpm()).
 *
 * STUB. Only one preliminary data point so far (2026-12-09): dead on from far away with the hood
 * at about 42 degrees and the flywheel at 2275 RPM; the distance wasn't measured. So for now:
 *   isInRange()     true wherever the target's distance is known (any distance, any angle)
 *   targetRpm()     STUB_RPM at every distance
 *   hoodAngleDeg()  STUB_HOOD_DEG at every distance
 *   isAtRpm()       the averaged flywheel speed is within ShooterDm.RPM_TOLERANCE of targetRpm()
 *
 * The TeleOp adds the operator's corrections on top (AimingDm.trimRpm/trimHood), so a table
 * that's a little off, or this stub, can still be shot with.
 *
 * TO DO once the measured shots are in (distance, angle around the cell -> RPM and hood angle
 * that went in): replace the bodies marked STUB below with the real table. Keep the method
 * signatures, so AimingDm and the TeleOp don't change.
 */
@Configurable
public class ShotTableDm {

    /** STUB: the one preliminary shot (2026-12-09, far, dead on). */
    public static double STUB_RPM = 2275;
    /** STUB: the hood angle of that shot. Uncalibrated degrees (HoodDm.CALIBRATED is false). */
    public static double STUB_HOOD_DEG = 42;

    /**
     * Can a shot from here go in?
     *
     * @param distanceIn     floor distance from the robot's center to the cell, inches (NaN = unknown)
     * @param offStraightDeg how far around the cell from straight on, degrees (NaN = unknown)
     */
    public boolean isInRange(double distanceIn, double offStraightDeg) {
        // STUB: anywhere the distance is known.
        return !Double.isNaN(distanceIn);
    }

    /** The flywheel speed for a shot from this distance, RPM. */
    public double targetRpm(double distanceIn) {
        // STUB: one speed for every distance.
        return STUB_RPM;
    }

    /** The hood angle for a shot from this distance, degrees. */
    public double hoodAngleDeg(double distanceIn) {
        // STUB: one angle for every distance.
        return STUB_HOOD_DEG;
    }

    /** Is the flywheel (averaged speed) at the speed this distance needs? */
    public boolean isAtRpm(double avgRpm, double distanceIn) {
        return Math.abs(avgRpm - targetRpm(distanceIn)) < ShooterDm.RPM_TOLERANCE;
    }

    /** One line for the dashboard: what the table says right now. */
    public String describe(double distanceIn) {
        return "STUB: " + Math.round(targetRpm(distanceIn)) + " RPM, hood " + Math.round(hoodAngleDeg(distanceIn))
                + " deg at any distance";
    }
}
