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
     * { distance in, hood deg, flywheel RPM }, sorted by distance: the 2026-12-10 Shooting Test
     * (recordings/2026-12-10, dm_shots_1796950255822.csv). Hood degrees are uncalibrated
     * (HoodDm.CALIBRATED is false), the same as the Shooting Test shows and records.
     *
     * 2026-12-11: the hood gears were re-installed one position off, about 13 degrees. Every
     * angle recorded on 12-10 is lowered by 13 (recorded 51 -> 38 here), and so are the hood's
     * end stops (HoodDm MIN_POS / MAX_POS / RESET_POS), so each row puts the hood where it was
     * when that shot was taken.
     *
     * 2026-12-11 TeleOp (recordings/2026-12-11, dm_teleop_pedro_1797042383924.csv): with that
     * table the operator settled on -9 deg and +50 RPM and kept it for ~15 shots from both cells
     * at 26-36 in (2300 RPM, 29 deg = the medium shot). So the real offset was about 22 deg, not
     * 13: every row below is the 12-10 recording -22 deg, +50 RPM.
     */
    private static final double[][] BUILT_IN = {
            {33.6, 29, 2300},   // shot 26, audience cell (recorded 51 deg, 2250)
            {35.5, 29, 2270},   // shot 162, scoring cell (recorded 51, 2220; camera lost the cell; robot still, last reading 2 s before)
            {37.8, 29, 2300},   // shot 36, audience cell (recorded 51, 2250; camera lost the cell; robot still, last reading 1 s before)
            {37.9, 29, 2295},   // shots 182 and 183, scoring cell (recorded 51, 2245)
            {45.0, 30, 2350},   // shot 68, audience cell (recorded 52, 2300)
            {64.9, 38, 2250},   // shot 118, scoring cell (recorded 60, 2200)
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
