package org.firstinspires.ftc.teamcode.dustin.vision;

import android.os.Environment;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm.Cell;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import com.pedropathing.math.Pose;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/**
 * Where each CELL is on the field, for aiming and distance from odometry alone. The BioBuzz tag
 * library in the SDK gives no field positions, so they are measured: while the robot stands
 * still at a known pose, each camera sighting of a CELL says where that CELL is (pose + what
 * the camera sees). The Tour Shoot (camera) auto collects these and saves each CELL's average
 * to FILE at STOP; the Tour Shoot (odometry) auto loads them and never uses the camera to shoot.
 *
 * Coordinates: the tour's frame (Raj's: (0,0) bottom-right, red starts at (9, 80) facing +x),
 * NOT the TeleOps' Pedro frame (TargetTrackerDm). A CELL with no measurement of its own uses its
 * mirror (the same CELL of the other alliance, turned half a turn round the field center).
 *
 * The HIVE tips, so a CELL moves a little between up and down; the average is over both.
 */
@Configurable
public class CellSpotsDm {

    /** Sightings needed in one run before its average replaces the saved spot. */
    public static int MIN_SAMPLES = 10;
    /** Ignore sightings that found less than this percent of the CELL's four tags. */
    public static int MIN_CLUSTER_PCT = 25;
    /** Ignore sightings farther than this, inches. */
    public static double MAX_RANGE_IN = 120;
    /** Skip a sighting this far from the run's average so far (after 3), inches. */
    public static double OUTLIER_IN = 12;

    public static final File FILE = new File(Environment.getExternalStorageDirectory(), "FIRST/dustin/tour_cell_spots.txt");

    private final double[][] saved = new double[4][];   // {x, y, samples}, null = none
    private final double[] sumX = new double[4], sumY = new double[4];
    private final int[] count = new int[4];
    private final long[] lastFrame = new long[4];
    private String loadResult = "";

    public CellSpotsDm() {
        load();
    }

    /** {x, y} of this CELL: saved, else its mirror's, else null. */
    public double[] get(Cell cell) {
        double[] own = saved[cell.ordinal()];
        if (own != null) {
            return new double[] {own[0], own[1]};
        }
        double[] mirror = saved[mirror(cell).ordinal()];
        return mirror == null ? null : new double[] {144 - mirror[0], 144 - mirror[1]};
    }

    /** "saved", "mirrored" or "unknown". */
    public String source(Cell cell) {
        return saved[cell.ordinal()] != null ? "saved" : saved[mirror(cell).ordinal()] != null ? "mirrored" : "unknown";
    }

    private static Cell mirror(Cell cell) {
        switch (cell) {
            case RED_SCORING: return Cell.BLUE_SCORING;
            case RED_AUDIENCE: return Cell.BLUE_AUDIENCE;
            case BLUE_AUDIENCE: return Cell.RED_AUDIENCE;
            default: return Cell.RED_SCORING;
        }
    }

    /** Adds this loop's fresh sighting of every CELL in view. Call only while the robot is still. */
    public void learn(TagCameraDm camera, Pose pose) {
        for (Cell cell : Cell.values()) {
            int i = cell.ordinal();
            AprilTagClusterDetection cluster = camera.cluster(cell);
            if (cluster == null || cluster.frameAcquisitionNanoTime == lastFrame[i]
                    || cluster.percentClusterFound < MIN_CLUSTER_PCT) {
                continue;
            }
            lastFrame[i] = cluster.frameAcquisitionNanoTime;
            TagCameraDm.FromRobot seen = TagCameraDm.fromRobot(cluster);
            if (seen == null || seen.rangeIn > MAX_RANGE_IN) {
                continue;
            }
            double cos = Math.cos(pose.heading());
            double sin = Math.sin(pose.heading());
            double x = pose.x() + seen.forwardIn * cos - seen.leftIn * sin;
            double y = pose.y() + seen.forwardIn * sin + seen.leftIn * cos;
            if (count[i] >= 3 && Math.hypot(x - sumX[i] / count[i], y - sumY[i] / count[i]) > OUTLIER_IN) {
                continue;
            }
            sumX[i] += x;
            sumY[i] += y;
            count[i]++;
        }
    }

    /** This run's average for a CELL, or null if too few sightings. */
    public double[] runAverage(Cell cell) {
        int i = cell.ordinal();
        return count[i] < MIN_SAMPLES ? null : new double[] {sumX[i] / count[i], sumY[i] / count[i]};
    }

    public int runSamples(Cell cell) {
        return count[cell.ordinal()];
    }

    /** Every CELL with enough sightings this run replaces its saved spot; writes FILE. "" if none. */
    public String saveRun() {
        StringBuilder result = new StringBuilder();
        for (Cell cell : Cell.values()) {
            double[] average = runAverage(cell);
            if (average != null) {
                saved[cell.ordinal()] = new double[] {average[0], average[1], count[cell.ordinal()]};
                result.append(String.format(Locale.US, "%s (%.1f, %.1f) from %d; ", cell, average[0], average[1],
                        count[cell.ordinal()]));
            }
        }
        if (result.length() == 0) {
            return "";
        }
        write();
        LogDm.info("cell spots saved: %s", result);
        return result.toString().replaceAll("; $", "");
    }

    public String loadResult() {
        return loadResult;
    }

    /** "(54.2, 80.1) saved" / "(...) mirrored" / "unknown". */
    public String text(Cell cell) {
        double[] spot = get(cell);
        return spot == null ? "unknown" : String.format(Locale.US, "(%.1f, %.1f) %s", spot[0], spot[1], source(cell));
    }

    private void write() {
        try {
            FILE.getParentFile().mkdirs();
            try (FileWriter out = new FileWriter(FILE, false)) {
                for (Cell cell : Cell.values()) {
                    double[] s = saved[cell.ordinal()];
                    if (s != null) {
                        out.write(String.format(Locale.US, "%s %.2f %.2f %d %d%n", cell, s[0], s[1], (int) s[2],
                                System.currentTimeMillis()));
                    }
                }
            }
        } catch (IOException e) {
            LogDm.error("cell spots: could not write %s: %s", FILE, e.getMessage());
        }
    }

    private void load() {
        if (!FILE.exists()) {
            loadResult = "none saved yet (run Tour Shoot - Camera first)";
            return;
        }
        int loaded = 0;
        try (BufferedReader in = new BufferedReader(new FileReader(FILE))) {
            String line;
            while ((line = in.readLine()) != null) {
                String[] f = line.trim().split("\\s+");
                if (f.length < 4) {
                    continue;
                }
                try {
                    saved[Cell.valueOf(f[0]).ordinal()] = new double[] {
                            Double.parseDouble(f[1]), Double.parseDouble(f[2]), Double.parseDouble(f[3])};
                    loaded++;
                } catch (RuntimeException bad) {
                    LogDm.warn("cell spots: skipped line '%s'", line);
                }
            }
            loadResult = "loaded " + loaded + " from " + FILE.getName();
        } catch (IOException e) {
            loadResult = "could not read " + FILE + ": " + e.getMessage();
        }
    }
}
