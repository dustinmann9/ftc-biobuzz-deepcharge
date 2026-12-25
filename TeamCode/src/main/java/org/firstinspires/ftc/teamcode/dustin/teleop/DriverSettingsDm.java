package org.firstinspires.ftc.teamcode.dustin.teleop;

import com.bylazar.configurables.annotations.Configurable;

/** Driver feel, shared by both TeleOps. Live-editable in Panels > Configurables; not saved. */
@Configurable
public class DriverSettingsDm {
    /** Stick values smaller than this count as zero, so a worn stick doesn't creep. */
    public static double STICK_DEADZONE = 0.08;
    public static double NORMAL_SPEED = 0.75;
    public static double SLOW_SPEED = 0.30;
    public static double TURBO_SPEED = 1.0;
    /** Turning feels faster than driving at the same power; scale it down separately. */
    public static double TURN_SCALE = 0.8;
    /**
     * Drive ramp (DriveRampDm), in power per second: how fast each of forward / left / turn may
     * grow (ACCEL) and shrink (DECEL). 4 = stopped to full in 0.25 s; 8 = full to stopped in
     * 0.125 s. Cuts the battery sag from sudden starts. 0 = no limit (the old instant response).
     */
    public static double ACCEL_PER_S = 4.0;
    public static double DECEL_PER_S = 8.0;
    /** Each run starts field-centric (true) or robot-centric; BACK switches for that run only. */
    public static boolean FIELD_CENTRIC = true;
    /**
     * Field-centric "up" (left stick forward): straight away from that alliance's drivers, as a
     * field heading in degrees (the Panels frame: 0 = +x, 90 = +y). Seen from the audience end,
     * red drives from the left side (the bottom wall, y = 0) and blue from the right (top wall).
     * The same as PedroDriveDm's RED/BLUE_START_HEADING_DEG: the robot starts facing away from
     * its drivers.
     */
    public static double RED_FORWARD_DEG = 90;
    public static double BLUE_FORWARD_DEG = 270;

    /** Field-centric "up" for this alliance, radians. */
    public static double forwardHeading(boolean blue) {
        return Math.toRadians(blue ? BLUE_FORWARD_DEG : RED_FORWARD_DEG);
    }
    /**
     * true = a controller plugged into the Panels browser tab can drive too (handy on the bench).
     * Leave false for matches: while the browser reports a stick that isn't exactly 0, it REPLACES
     * the driver's stick, so a drifting or forgotten browser controller takes over the robot.
     */
    public static boolean ALLOW_BROWSER_GAMEPAD = false;
    /** Operator D-pad Up/Down moves the hood this many degrees per press (on top of the shot table). */
    public static double HOOD_STEP_DEG = 1.0;
    /** Operator D-pad Right/Left changes the flywheel by this many RPM per press (on top of the shot table). */
    public static double RPM_STEP = 25;
    /** The operator's corrections can't take the flywheel outside this range. */
    public static double MIN_RPM = 1000;
    public static double MAX_RPM = 4000;
    /**
     * The hood re-aims when its target moves at least this far, degrees; the shot light also
     * needs the hood within this of its target. Smaller than HOOD_STEP_DEG.
     */
    public static double HOOD_FOLLOW_DEG = 0.5;
}
