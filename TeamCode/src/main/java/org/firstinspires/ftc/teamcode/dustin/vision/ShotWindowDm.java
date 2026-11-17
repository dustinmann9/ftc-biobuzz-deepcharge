package org.firstinspires.ftc.teamcode.dustin.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/**
 * Is the robot where a shot at the tracked CELL will go in? A placeholder: a distance range, an
 * aim tolerance, and how far off straight on the robot may be. To be replaced by a table of
 * measured shots (distance and angle -> made or missed), keeping good() and why().
 */
@Configurable
public class ShotWindowDm {

    /** Floor distance from the robot's center to the CELL, inches. */
    public static double MIN_RANGE_IN = 32;
    public static double MAX_RANGE_IN = 40;
    /** How far the front may point away from the CELL, degrees. */
    public static double MAX_AIM_ERROR_DEG = 2;
    /** How far around the CELL from straight on the robot may be, degrees. */
    public static double MAX_OFF_STRAIGHT_DEG = 10;

    private String why = "no target";

    /** True when a shot from here should go in. why() says what's wrong when it's false. */
    public boolean good(TargetTrackerDm tracker, Pose pose) {
        if (!tracker.hasTarget()) {
            why = "no target";
            return false;
        }
        double range = tracker.distanceIn(pose);
        double aim = tracker.aimErrorDeg(pose);
        double off = tracker.centerOffsetDeg(pose);
        if (range < MIN_RANGE_IN) {
            why = String.format("too close (%.0f in, min %.0f)", range, MIN_RANGE_IN);
        } else if (range > MAX_RANGE_IN) {
            why = String.format("too far (%.0f in, max %.0f)", range, MAX_RANGE_IN);
        } else if (Math.abs(aim) > MAX_AIM_ERROR_DEG) {
            why = String.format("not aimed (%.1f deg off)", aim);
        } else if (!Double.isNaN(off) && Math.abs(off) > MAX_OFF_STRAIGHT_DEG) {
            why = String.format("too far around (%.0f deg off straight on, max %.0f)", off, MAX_OFF_STRAIGHT_DEG);
        } else {
            why = String.format("GOOD: %.0f in, aim %.1f deg", range, aim);
            return true;
        }
        return false;
    }

    public String why() {
        return why;
    }
}
