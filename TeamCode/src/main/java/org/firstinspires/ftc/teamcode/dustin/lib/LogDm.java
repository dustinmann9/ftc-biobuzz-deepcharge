package org.firstinspires.ftc.teamcode.dustin.lib;

import com.qualcomm.robotcore.util.RobotLog;

/**
 * Lines for the robot's log (logcat), which the Control Hub also keeps in
 * /sdcard/robotControllerLog.txt (about 20 MB in 5 files, oldest dropped), so they survive the
 * OpMode, the app, and a power cycle.
 *
 * Read them live:  adb logcat -s DeepCharge
 * Or afterwards:   adb pull /sdcard/robotControllerLog.txt   then search for "DeepCharge".
 *
 * The match recording (CSV) has every value every loop; this is the second copy: every event,
 * a snapshot of every value now and then (MatchRecorderDm.LOGCAT_SNAPSHOT_MS), and the settings.
 * Kept to that so it doesn't push older evidence (competition days) out of the hub's log.
 */
public final class LogDm {
    public static final String TAG = "DeepCharge";

    private LogDm() {
    }

    public static void info(String format, Object... args) {
        RobotLog.ii(TAG, format, args);
    }

    public static void warn(String format, Object... args) {
        RobotLog.ww(TAG, format, args);
    }

    public static void error(String format, Object... args) {
        RobotLog.ee(TAG, format, args);
    }
}
