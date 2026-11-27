package org.firstinspires.ftc.teamcode.dustin.vision;

import android.os.Environment;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Three shooting spots, CLOSE / MEDIUM / FAR: where each is (the camera's floor distance and
 * bearing to the CELL, from the robot's center) and what works there (flywheel RPM, hood servo
 * position). Saved in the shooting test, kept in FILE on the robot so they survive restarts and
 * installs, and used by choose(): the spot nearest the robot's distance now. A curve through
 * the three will replace this step choice later.
 */
@Configurable
public class ShotPresetsDm {

    /** Change spot only when another one is nearer by this much, inches (no flicker at midpoints). */
    public static double HYSTERESIS_IN = 3;

    public static final File FILE = new File(Environment.getExternalStorageDirectory(), "FIRST/dustin/shot_presets.txt");

    public enum Spot { CLOSE, MEDIUM, FAR }

    /** One saved spot. set = false until saved. */
    public static final class Preset {
        public boolean set;
        public double rangeIn, bearingDeg, rpm, hoodPos, hoodAngle;
        public long savedMs;   // wall clock

        public String text() {
            if (!set) {
                return "not set";
            }
            return String.format(Locale.US, "%.1f in, bearing %.1f deg -> %.0f RPM, hood %s (saved %s)",
                    rangeIn, bearingDeg, rpm, Double.isNaN(hoodPos) ? "not moved"
                            : String.format(Locale.US, "%.3f (%.1f deg)", hoodPos, hoodAngle),
                    new SimpleDateFormat("MMM d HH:mm", Locale.US).format(new Date(savedMs)));
        }
    }

    private final Preset[] presets = {new Preset(), new Preset(), new Preset()};
    private Spot chosen;
    private String loadResult = "";

    public ShotPresetsDm() {
        load();
    }

    public Preset get(Spot spot) {
        return presets[spot.ordinal()];
    }

    /** Saves a spot, and writes all three to FILE. */
    public void save(Spot spot, double rangeIn, double bearingDeg, double rpm, double hoodPos, double hoodAngle) {
        Preset p = get(spot);
        p.set = true;
        p.rangeIn = rangeIn;
        p.bearingDeg = bearingDeg;
        p.rpm = rpm;
        p.hoodPos = hoodPos;
        p.hoodAngle = hoodAngle;
        p.savedMs = System.currentTimeMillis();
        write();
        LogDm.info("shot preset %s saved: %s", spot, p.text());
    }

    /**
     * The saved spot nearest this distance, sticking with the current one unless another is
     * nearer by more than HYSTERESIS_IN. null if none is saved or the distance is unknown.
     */
    public Spot choose(double rangeIn) {
        if (Double.isNaN(rangeIn)) {
            return chosen;
        }
        Spot nearest = null;
        double best = Double.POSITIVE_INFINITY;
        for (Spot spot : Spot.values()) {
            Preset p = get(spot);
            if (p.set && Math.abs(rangeIn - p.rangeIn) < best) {
                best = Math.abs(rangeIn - p.rangeIn);
                nearest = spot;
            }
        }
        if (nearest == null) {
            return chosen = null;
        }
        if (chosen != null && get(chosen).set && chosen != nearest
                && Math.abs(rangeIn - get(chosen).rangeIn) - best < HYSTERESIS_IN) {
            return chosen;   // not clearly nearer yet
        }
        return chosen = nearest;
    }

    public String loadResult() {
        return loadResult;
    }

    private void write() {
        try {
            FILE.getParentFile().mkdirs();
            try (FileWriter out = new FileWriter(FILE, false)) {
                for (Spot spot : Spot.values()) {
                    Preset p = get(spot);
                    if (p.set) {
                        out.write(String.format(Locale.US, "%s %.3f %.3f %.1f %.4f %.3f %d%n", spot, p.rangeIn,
                                p.bearingDeg, p.rpm, p.hoodPos, p.hoodAngle, p.savedMs));
                    }
                }
            }
        } catch (IOException e) {
            LogDm.error("shot presets: could not write %s: %s", FILE, e.getMessage());
        }
    }

    private void load() {
        if (!FILE.exists()) {
            loadResult = "no saved presets yet";
            return;
        }
        int count = 0;
        try (BufferedReader in = new BufferedReader(new FileReader(FILE))) {
            String line;
            while ((line = in.readLine()) != null) {
                String[] f = line.trim().split("\\s+");
                if (f.length < 7) {
                    continue;
                }
                try {
                    Preset p = get(Spot.valueOf(f[0]));
                    p.rangeIn = Double.parseDouble(f[1]);
                    p.bearingDeg = Double.parseDouble(f[2]);
                    p.rpm = Double.parseDouble(f[3]);
                    p.hoodPos = Double.parseDouble(f[4]);
                    p.hoodAngle = Double.parseDouble(f[5]);
                    p.savedMs = Long.parseLong(f[6]);
                    p.set = true;
                    count++;
                } catch (RuntimeException bad) {
                    LogDm.warn("shot presets: skipped line '%s'", line);
                }
            }
            loadResult = "loaded " + count + " from " + FILE.getName();
        } catch (IOException e) {
            loadResult = "could not read " + FILE + ": " + e.getMessage();
        }
        LogDm.info("shot presets: %s", loadResult);
    }
}
