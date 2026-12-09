package org.firstinspires.ftc.teamcode.dustin.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/**
 * Is the robot placed and aimed for a shot at the tracked CELL? Placed = ShotTableDm.isInRange()
 * (a stub until the measured shots are in); aimed = the front points within MAX_AIM_ERROR_DEG of
 * the CELL. The flywheel and hood are checked separately (AimingDm.updateLights).
 */
@Configurable
public class ShotWindowDm {

    /** How far the front may point away from the CELL, degrees. */
    public static double MAX_AIM_ERROR_DEG = 2;

    private String why = "no target";

    /** True when the robot is in range and aimed. why() says what's wrong when it's false. */
    public boolean good(TargetTrackerDm tracker, Pose pose, ShotTableDm table) {
        if (!tracker.hasTarget()) {
            why = "no target";
            return false;
        }
        double range = tracker.distanceIn(pose);
        double aim = tracker.aimErrorDeg(pose);
        double off = tracker.centerOffsetDeg(pose);
        if (!table.isInRange(range, off)) {
            why = String.format("out of range (%.0f in, %.0f deg off straight on)", range, off);
        } else if (Math.abs(aim) > MAX_AIM_ERROR_DEG) {
            why = String.format("not aimed (%.1f deg off)", aim);
        } else {
            why = String.format("in range and aimed: %.0f in, aim %.1f deg", range, aim);
            return true;
        }
        return false;
    }

    public String why() {
        return why;
    }
}
