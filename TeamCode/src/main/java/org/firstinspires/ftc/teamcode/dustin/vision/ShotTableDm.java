package org.firstinspires.ftc.teamcode.dustin.vision;

import android.os.Environment;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShooterDm;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Where the robot can shoot from, and with what flywheel speed and hood angle: the answers the
 * TeleOp's SHOT light needs (isInRange() && isAtRpm()), and the flywheel and hood the TeleOp and
 * the Tour Shoot autos use.
 *
 * The table is a list of shots that went in: floor distance from the robot's center to the cell,
 * hood angle, and the flywheel speed that was set. Between two rows the speed and angle are
 * interpolated in a straight line; past either end they hold the end row's values.
 *
 *   isInRange()     the distance is known and within RANGE_MARGIN_IN of the table's distances
 *   targetRpm()     interpolated from the table
 *   hoodAngleDeg()  interpolated from the table
 *   isAtRpm()       the averaged flywheel speed is within ShooterDm.RPM_TOLERANCE of targetRpm()
 *
 * THE TABLE is BUILT_IN below (in code), plus small tweaks from an optional OVERRIDE FILE,
 * /sdcard/FIRST/dustin/shot_table.csv, read each time an OpMode is INITed (no redeploy needed):
 *   rpm_offset, 25        add 25 RPM to every row (negative = slower)
 *   hood_offset, -1       add -1 deg to every row's hood angle
 *   40.0, 52, 2280        a shot: replaces the built-in row within SAME_ROW_IN of 40 in, or
 *                         adds a new distance
 * Blank lines and lines starting with # are skipped, and so is any other line starting with a
 * letter (a header). If any line can't be read, the WHOLE file is ignored (built-in table only)
 * and source() says why: the dashboard's "Shot table" line and the robot log show it.
 * Template: dustin/config/shot_table.csv. Edit it on the laptop, then
 *   adb push shot_table.csv /sdcard/FIRST/dustin/shot_table.csv
 * and INIT again. Back to the built-in table: adb shell rm /sdcard/FIRST/dustin/shot_table.csv
 *
 * Not used yet: the angle around the cell (offStraightDeg). All the shots so far were taken from
 * within a few degrees of straight on.
 *
 * The TeleOp adds the operator's corrections on top (AimingDm.trimRpm/trimHood), so a table
 * that's a little off can still be shot with.
 */
@Configurable
public class ShotTableDm {

    /** How far outside the table's distances a shot still counts as in range, inches. */
    public static double RANGE_MARGIN_IN = 3;

    public static final File FILE = new File(Environment.getExternalStorageDirectory(), "FIRST/dustin/shot_table.csv");

    /**
     * { distance in, hood deg, flywheel RPM }, sorted by distance: the 2026-12-11 Shooting Tests
     * after the hood gears were re-installed, red (recordings/2026-12-11,
     * dm_shots_1797043100601.csv) and blue (dm_shots_1797045003738.csv). Hood degrees are
     * uncalibrated (HoodDm.CALIBRATED is false), the same as the Shooting Test shows and records.
     * Distance = floor distance from the robot's center to the cell, from the camera only.
     *
     * Medium range is 25 deg: red settled on 23 deg / 2295 at 32-37 in (battery 11.4-12.0 V),
     * blue on 27 deg / 2275 at 30-36 in (12.4-12.8 V). The best angle rises with the battery
     * (the flywheel holds its speed; the feed axles and hood servo don't), so the middle is used.
     *
     * Not in the table: red's 25 deg / 2345 at 42.6 in (shot 49), likely valid but a different
     * angle/speed pairing; rows are blended, so they must follow one pattern (hood low, speed
     * rising with distance). The 12-10 table is gone: the gear re-install moved every angle.
     */
    private static final double[][] BUILT_IN = {
            {30.5, 25, 2285},   // blue shot 21 (27 deg / 2275, scoring cell, saved)
            {32.4, 25, 2285},   // red shot 75 (23 / 2295, audience); blue 27 / 2275, 12 shots at 32.5
            {34.5, 25, 2285},   // blue shot 55 (27 / 2275, scoring cell, saved)
            {36.8, 25, 2295},   // red shots 110-125 (23 / 2295, both cells, 36.4-36.8 in)
            {45.6, 22, 2320},   // red shot 159, scoring cell. 22 deg / 2320: 34 shots at 42-62 in
            {50.5, 20, 2425},   // blue shots 120-152, scoring cell, 20 deg / 2425-2450: camera saw
                                // the cell for 5 of 33 shots, 50.0-51.2 in (saves rejected: light)
            {57.0, 17, 2395},   // red shot 57, audience cell. 17 deg = the hood's bottom end stop
    };
    private static final int HOOD = 1, RPM = 2;

    /** An override row this close to a built-in row's distance replaces it, inches. */
    public static double SAME_ROW_IN = 0.5;

    private final double[][] shots;
    private final String source;

    /** BUILT_IN, with FILE's tweaks if it is on the robot and every line reads. */
    public ShotTableDm() {
        double[][] table = BUILT_IN;
        String why;
        boolean bad = false;
        if (!FILE.exists()) {
            why = "built-in, " + BUILT_IN.length + " shots (no " + FILE.getName() + ")";
        } else {
            try {
                Tweaks o = read(FILE);
                table = apply(o);
                why = "built-in + " + FILE.getName() + ": " + o.describe() + " -> " + table.length + " shots";
            } catch (IOException | IllegalArgumentException error) {
                bad = true;
                why = "built-in only, " + FILE.getName() + " IGNORED: " + error.getMessage();
            }
        }
        shots = table;
        source = why;
        if (bad) {
            LogDm.warn("shot table: %s", source);
        } else {
            LogDm.info("shot table: %s", source);
        }
    }

    /** What the override file says. */
    private static final class Tweaks {
        double rpmOffset = 0, hoodOffset = 0;
        final List<double[]> rows = new ArrayList<>();

        String describe() {
            List<String> parts = new ArrayList<>();
            if (rpmOffset != 0) {
                parts.add(String.format("rpm %+.0f", rpmOffset));
            }
            if (hoodOffset != 0) {
                parts.add(String.format("hood %+.1f deg", hoodOffset));
            }
            if (!rows.isEmpty()) {
                parts.add(rows.size() + " row(s)");
            }
            return parts.isEmpty() ? "no changes" : String.join(", ", parts);
        }
    }

    /** Reads the override file. Throws with the line at fault. */
    private static Tweaks read(File file) throws IOException {
        Tweaks o = new Tweaks();
        try (BufferedReader in = new BufferedReader(new FileReader(file))) {
            String line;
            int number = 0;
            while ((line = in.readLine()) != null) {
                number++;
                line = line.trim();
                if (line.isEmpty() || line.startsWith("#")) {
                    continue;
                }
                String[] f = line.split("[,;\\s]+");
                String key = f[0].toLowerCase();
                try {
                    if (key.equals("rpm_offset") || key.equals("hood_offset")) {
                        if (f.length < 2) {
                            throw new NumberFormatException();
                        }
                        double value = Double.parseDouble(f[1]);
                        if (key.equals("rpm_offset")) {
                            o.rpmOffset = value;
                        } else {
                            o.hoodOffset = value;
                        }
                    } else if (Character.isLetter(line.charAt(0))) {
                        continue;   // a header
                    } else {
                        if (f.length < 3) {
                            throw new NumberFormatException();
                        }
                        double[] row = {Double.parseDouble(f[0]), Double.parseDouble(f[1]), Double.parseDouble(f[2])};
                        if (row[0] <= 0 || row[2] <= 0) {
                            throw new NumberFormatException();
                        }
                        o.rows.add(row);
                    }
                } catch (NumberFormatException wrong) {
                    throw new IllegalArgumentException("line " + number + " '" + line
                            + "' isn't 'rpm_offset, N', 'hood_offset, N' or 'distance, hood, rpm'");
                }
            }
        }
        return o;
    }

    /** BUILT_IN with the file's rows merged in (same distance = replaced), then the offsets, sorted. */
    private static double[][] apply(Tweaks o) {
        List<double[]> rows = new ArrayList<>();
        for (double[] row : BUILT_IN) {
            rows.add(row.clone());
        }
        for (double[] add : o.rows) {
            boolean replaced = false;
            for (int i = 0; i < rows.size(); i++) {
                if (Math.abs(rows.get(i)[0] - add[0]) <= SAME_ROW_IN) {
                    rows.set(i, add.clone());
                    replaced = true;
                }
            }
            if (!replaced) {
                rows.add(add.clone());
            }
        }
        for (double[] row : rows) {
            row[HOOD] += o.hoodOffset;
            row[RPM] += o.rpmOffset;
        }
        double[][] sorted = rows.toArray(new double[0][]);
        Arrays.sort(sorted, (a, b) -> Double.compare(a[0], b[0]));
        return sorted;
    }

    /** Which table is in use, and why: for the dashboard and the recordings. */
    public String source() {
        return source;
    }

    /**
     * Can a shot from here go in?
     *
     * @param distanceIn     floor distance from the robot's center to the cell, inches (NaN = unknown)
     * @param offStraightDeg how far around the cell from straight on, degrees (NaN = unknown); not used yet
     */
    public boolean isInRange(double distanceIn, double offStraightDeg) {
        return !Double.isNaN(distanceIn)
                && distanceIn >= shots[0][0] - RANGE_MARGIN_IN
                && distanceIn <= shots[shots.length - 1][0] + RANGE_MARGIN_IN;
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
    private double lookUp(double distanceIn, int column) {
        if (Double.isNaN(distanceIn)) {
            return shots[shots.length / 2][column];
        }
        if (distanceIn <= shots[0][0]) {
            return shots[0][column];
        }
        for (int i = 1; i < shots.length; i++) {
            if (distanceIn <= shots[i][0]) {
                double[] a = shots[i - 1], b = shots[i];
                double t = b[0] == a[0] ? 1 : (distanceIn - a[0]) / (b[0] - a[0]);
                return a[column] + t * (b[column] - a[column]);
            }
        }
        return shots[shots.length - 1][column];
    }
}
