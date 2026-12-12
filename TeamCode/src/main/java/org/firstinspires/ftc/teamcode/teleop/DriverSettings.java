package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;

/** Driver feel, shared by both TeleOps. Live-editable in Panels > Configurables; not saved. */
@Configurable
public class DriverSettings {
    /** Stick values smaller than this count as zero, so a worn stick doesn't creep. */
    public static double STICK_DEADZONE = 0.08;
    public static double NORMAL_SPEED = 0.75;
    public static double SLOW_SPEED = 0.30;
    public static double TURBO_SPEED = 1.0;
    /** Turning feels faster than driving at the same power; scale it down separately. */
    public static double TURN_SCALE = 0.8;
    public static boolean FIELD_CENTRIC = true;

    /**
     * The one fixed shot (no camera, no auto-aim): flywheel speed, RPM, and hood angle, degrees.
     * Medium range, about 30-37 in from the cell: the shot table (2026-12-11) gives 25 deg and
     * 2285-2295 RPM there, and the autos score from 35 in with 25 deg and 2287-2312 RPM.
     * Applied every loop, so a Panels edit takes effect at once.
     */
    public static double STANDARD_RPM = 2300;
    public static double STANDARD_HOOD_DEG = 25;
}
