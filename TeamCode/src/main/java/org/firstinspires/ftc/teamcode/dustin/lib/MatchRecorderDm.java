package org.firstinspires.ftc.teamcode.dustin.lib;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Records one CSV row per loop, so after a match you can work out what the robot was doing:
 * why it stopped answering the sticks, what limits how fast it shoots, whether the battery sagged.
 *
 * Every row starts with the same four columns:
 *   t_ms       time since the OpMode was initialised
 *   phase      INIT or RUN
 *   loop_ms    time since the previous row -- a big number means the loop stalled
 *   battery_v  battery voltage
 * then every column put() during that loop, then "events": things that happened once, like a
 * button press or an auto step starting.
 *
 * Use it once per loop, like the dashboard:
 *   recorder.put("intake", intake.getState());   // as many as you like
 *   recorder.event("shooter on");                // optional
 *   recorder.endLoop();                          // writes the row
 *
 * The first row fixes the columns, so put() the same columns every loop, even when nothing
 * changed. A column first put() after the first row is left out of the file.
 *
 * While in INIT, rows are written at most every INIT_ROW_INTERVAL_MS (plus any loop with an
 * event), since a robot can sit in INIT for minutes before a match starts.
 *
 * Files land in /sdcard/FIRST/analysis/ ("adb pull /sdcard/FIRST/analysis/"). A 2:30 match at
 * ~50 loops a second is around 1-2 MB, so clear the folder out now and then.
 * tools/match_report.py turns a file into a summary: stalls, battery, shots, step times.
 *
 * Also, without being asked:
 *   - the settings (watchSettings()) go to <file>_settings.txt at the first row, and any change
 *     while running (a Panels edit) becomes an event: "setting ShooterDm.TARGET_RPM: 2550 -> 2600"
 *   - events: "LOOP STALL 230 ms" (RUN only), "BATTERY LOW 9.8 V" / "battery ok 10.6 V"
 *   - the robot log (logcat, tag DeepCharge, see LogDm) gets every event as it happens and every
 *     column every LOGCAT_SNAPSHOT_MS, a second copy in case the CSV is lost.
 */
public class MatchRecorderDm {

    /** INIT rows are thinned to one per this many ms; RUN writes every loop. */
    public static double INIT_ROW_INTERVAL_MS = 100;
    /** Every column to the robot log this often, ms (0 = never). */
    public static double LOGCAT_SNAPSHOT_MS = 2000;
    /** A RUN loop longer than this is a stall: motors kept their last power meanwhile. ms. */
    public static double STALL_MS = 100;
    public static double LOW_BATTERY_V = 10.0;
    /** Back above this after LOW_BATTERY_V: battery ok again. */
    public static double BATTERY_OK_V = 10.5;
    /** How often to check the settings for changes, ms. */
    public static double SETTINGS_CHECK_MS = 1000;

    private final String fileNamePrefix;
    private final BatteryDm battery;
    private final ElapsedTime sinceStart = new ElapsedTime();
    private final Map<String, Object> row = new LinkedHashMap<>();
    private final StringBuilder events = new StringBuilder();

    private CsvLoggerDm csv;          // opened by the first endLoop(), once the columns are known
    private List<String> columns;
    private String phase = "INIT";
    private double lastRowMs = 0;
    private double lastSnapshotMs = -1e9;
    private double lastLoopMs = -1;   // every endLoop(), written or thinned out
    private double lastSettingsCheckMs = 0;
    private Class<?>[] settingsClasses = new Class<?>[0];
    private Map<String, String> settings;
    private boolean batteryLow;
    private long rows;

    public MatchRecorderDm(String fileNamePrefix, BatteryDm battery) {
        this.fileNamePrefix = fileNamePrefix;
        this.battery = battery;
    }

    /** The @Configurable classes whose settings to save and watch. Call before the first endLoop(). */
    public void watchSettings(Class<?>... classes) {
        settingsClasses = classes;
    }

    /** INIT, RUN... The change is also written as an event. */
    public void setPhase(String phase) {
        if (!phase.equals(this.phase)) {
            event("phase " + phase);
        }
        this.phase = phase;
    }

    public void put(String column, Object value) {
        row.put(column, value);
    }

    /** Something that happened once this loop. Shows in the "events" column. */
    public void event(String text) {
        if (events.length() > 0) {
            events.append(" | ");
        }
        events.append(text);
        LogDm.info("%s %s t=%.0f: %s", fileNamePrefix, phase, sinceStart.milliseconds(), text);
    }

    /** Writes this loop's row and starts the next. Call once per loop, last. */
    public void endLoop() {
        double nowMs = sinceStart.milliseconds();
        if (columns != null && csv == null) {
            return;   // closed
        }
        double volts = battery.getVoltage();
        autoEvents(nowMs, volts);
        lastLoopMs = nowMs;
        if (columns != null && phase.equals("INIT") && events.length() == 0
                && nowMs - lastRowMs < INIT_ROW_INTERVAL_MS) {
            row.clear();
            return;
        }
        if (columns == null) {
            columns = new ArrayList<>(row.keySet());
            List<String> header = new ArrayList<>();
            header.add("t_ms");
            header.add("phase");
            header.add("loop_ms");
            header.add("battery_v");
            header.addAll(columns);
            header.add("events");
            csv = new CsvLoggerDm(fileNamePrefix, header.toArray(new String[0]));
            if (csv.isLogging()) {
                LogDm.info("recording %s (%d columns)", csv.file(), header.size());
            } else {
                LogDm.error("recording FAILED to open %s: only the robot log will have this run", csv.file());
            }
            saveSettings();
        }

        Object[] values = new Object[columns.size() + 5];
        values[0] = round(nowMs);
        values[1] = phase;
        values[2] = round(nowMs - lastRowMs);
        values[3] = round(volts);
        for (int i = 0; i < columns.size(); i++) {
            values[4 + i] = clean(row.get(columns.get(i)));
        }
        values[values.length - 1] = clean(events.toString());
        csv.writeRow(values);
        rows++;
        if (LOGCAT_SNAPSHOT_MS > 0 && nowMs - lastSnapshotMs >= LOGCAT_SNAPSHOT_MS) {
            lastSnapshotMs = nowMs;
            StringBuilder snap = new StringBuilder();
            snap.append("battery_v=").append(round(volts));
            for (int i = 0; i < columns.size(); i++) {
                snap.append(' ').append(columns.get(i)).append('=').append(values[4 + i]);
            }
            LogDm.info("snap %s %s t=%.0f %s", fileNamePrefix, phase, nowMs, snap);
        }

        row.clear();
        events.setLength(0);
        lastRowMs = nowMs;
    }

    /** Closes the file. Safe to call more than once. */
    public void close() {
        if (csv != null) {
            csv.close();
            LogDm.info("recording closed: %s, %d rows", csv.file(), rows);
            csv = null;
        }
    }

    /** Stalls, battery, and settings changes, as events. */
    private void autoEvents(double nowMs, double volts) {
        double loopMs = nowMs - lastLoopMs;
        if (phase.equals("RUN") && lastLoopMs >= 0 && loopMs > STALL_MS) {
            event(String.format("LOOP STALL %.0f ms", loopMs));
        }
        if (!batteryLow && volts > 1 && volts < LOW_BATTERY_V) {
            batteryLow = true;
            event(String.format("BATTERY LOW %.2f V", volts));
        } else if (batteryLow && volts > BATTERY_OK_V) {
            batteryLow = false;
            event(String.format("battery ok %.2f V", volts));
        }
        if (settings != null && nowMs - lastSettingsCheckMs >= SETTINGS_CHECK_MS) {
            lastSettingsCheckMs = nowMs;
            Map<String, String> now = SettingsDm.read(settingsClasses);
            for (Map.Entry<String, String> entry : now.entrySet()) {
                String was = settings.get(entry.getKey());
                if (was != null && !was.equals(entry.getValue())) {
                    event("setting " + entry.getKey() + ": " + was + " -> " + entry.getValue());
                }
            }
            settings = now;
        }
    }

    /** The settings at the start, next to the CSV and in the robot log. */
    private void saveSettings() {
        settings = SettingsDm.read(settingsClasses);
        if (settings.isEmpty()) {
            return;
        }
        String path = csv.file().getPath().replaceAll("\\.csv$", "") + "_settings.txt";
        try (FileWriter out = new FileWriter(new File(path), false)) {
            for (Map.Entry<String, String> entry : settings.entrySet()) {
                out.write(entry.getKey() + " = " + entry.getValue() + "\n");
            }
        } catch (IOException e) {
            LogDm.error("settings file %s: %s", path, e.getMessage());
        }
        for (Map.Entry<String, String> entry : settings.entrySet()) {
            LogDm.info("setting %s = %s", entry.getKey(), entry.getValue());
        }
    }

    /** Keeps the file readable: short numbers, and no commas or line breaks inside a cell. */
    private static Object clean(Object value) {
        if (value == null) {
            return "";
        }
        if (value instanceof Double || value instanceof Float) {
            return round(((Number) value).doubleValue());
        }
        return value.toString().replace(',', ';').replace('\n', ' ');
    }

    private static double round(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            return value;   // Math.round would turn NaN into a believable-looking 0
        }
        return Math.round(value * 1000) / 1000.0;
    }
}
