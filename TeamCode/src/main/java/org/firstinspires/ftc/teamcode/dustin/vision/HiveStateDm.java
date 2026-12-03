package org.firstinspires.ftc.teamcode.dustin.vision;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm.Cell;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/**
 * Which CELL of each HIVE is up, from how high the camera sees its tags.
 *
 * Each alliance's HIVE has two CELLs (SCORING and AUDIENCE) and tips like a seesaw: one is up
 * (the target), the other down. Total Chaos read the manual as about 45 in up, 30 in down.
 *
 *   - Both CELLs of a HIVE in one frame: the higher one is up, if it is at least
 *     BOTH_SEEN_MIN_GAP_IN higher. Comparing them doesn't depend on the camera's exact tilt.
 *   - Only one in view: up at UP_MIN_HEIGHT_IN or above, down at DOWN_MAX_HEIGHT_IN or below,
 *     no decision in between. The other CELL is taken to be the opposite ("inferred").
 *   - A change only counts after SWITCH_SIGHTINGS readings in a row agree, so one bad frame
 *     can't flip it.
 *
 * This is the tracked state of the field, not just the latest reading: with no tag in view
 * (driving away to pick up pollen) each HIVE keeps its last answer, and only sightings change
 * it. The dashboard says how long ago each HIVE was last seen.
 */
@Configurable
public class HiveStateDm {

    public static double UP_MIN_HEIGHT_IN = 39;
    public static double DOWN_MAX_HEIGHT_IN = 36;
    public static double BOTH_SEEN_MIN_GAP_IN = 5;
    public static int SWITCH_SIGHTINGS = 5;
    /** Ignore cluster readings that found less than this percent of the CELL's four tags. */
    public static int MIN_CLUSTER_PCT = 25;
    public static double MAX_RANGE_IN = 120;

    public enum Alliance {
        RED(Cell.RED_SCORING, Cell.RED_AUDIENCE),
        BLUE(Cell.BLUE_SCORING, Cell.BLUE_AUDIENCE);

        public final Cell scoring, audience;

        Alliance(Cell scoring, Cell audience) {
            this.scoring = scoring;
            this.audience = audience;
        }

        public Cell other(Cell cell) {
            return cell == scoring ? audience : scoring;
        }

        public static Alliance of(Cell cell) {
            return cell == Cell.RED_SCORING || cell == Cell.RED_AUDIENCE ? RED : BLUE;
        }
    }

    /** One HIVE's answer. */
    private static final class Hive {
        final Alliance alliance;
        Cell up;                     // null = not known yet
        boolean inferred;            // up was decided from one CELL only
        Cell candidate;              // a different answer being counted
        int candidateCount;
        long lastSeenNanos;
        String pendingEvent;

        Hive(Alliance alliance) {
            this.alliance = alliance;
        }
    }

    private final Hive red = new Hive(Alliance.RED);
    private final Hive blue = new Hive(Alliance.BLUE);

    /** Latest height of each CELL, inches (NaN = never seen), and when. */
    private final double[] heightIn = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private final long[] heightNanos = new long[4];
    /** Frame of the last reading used, per CELL, so a frame is counted once. */
    private final long[] lastFrame = new long[4];

    /** Call every loop, after the camera's update(). */
    public void update(TagCameraDm camera) {
        double[] fresh = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
        for (Cell cell : Cell.values()) {
            AprilTagClusterDetection cluster = camera.cluster(cell);
            if (cluster == null || cluster.frameAcquisitionNanoTime == lastFrame[cell.ordinal()]
                    || cluster.percentClusterFound < MIN_CLUSTER_PCT) {
                continue;
            }
            TagCameraDm.FromRobot seen = TagCameraDm.fromRobot(cluster);
            if (seen == null || seen.rangeIn > MAX_RANGE_IN) {
                continue;
            }
            lastFrame[cell.ordinal()] = cluster.frameAcquisitionNanoTime;
            fresh[cell.ordinal()] = seen.heightIn;
            heightIn[cell.ordinal()] = seen.heightIn;
            heightNanos[cell.ordinal()] = System.nanoTime();
        }
        judge(red, fresh);
        judge(blue, fresh);
    }

    private void judge(Hive hive, double[] fresh) {
        double scoring = fresh[hive.alliance.scoring.ordinal()];
        double audience = fresh[hive.alliance.audience.ordinal()];
        Cell says = null;
        boolean inferred = false;
        if (!Double.isNaN(scoring) && !Double.isNaN(audience)) {
            if (Math.abs(scoring - audience) >= BOTH_SEEN_MIN_GAP_IN) {
                says = scoring > audience ? hive.alliance.scoring : hive.alliance.audience;
            }
        } else if (!Double.isNaN(scoring) || !Double.isNaN(audience)) {
            Cell seen = Double.isNaN(scoring) ? hive.alliance.audience : hive.alliance.scoring;
            double height = Double.isNaN(scoring) ? audience : scoring;
            if (height >= UP_MIN_HEIGHT_IN) {
                says = seen;
            } else if (height <= DOWN_MAX_HEIGHT_IN) {
                says = hive.alliance.other(seen);
            }
            inferred = true;
        }
        if (Double.isNaN(scoring) && Double.isNaN(audience)) {
            return;
        }
        hive.lastSeenNanos = System.nanoTime();
        if (says == null) {
            return;   // in the band between up and down, or too close to call
        }
        if (says == hive.up) {
            hive.candidate = null;
            hive.candidateCount = 0;
            hive.inferred = hive.inferred && inferred;
            return;
        }
        if (says != hive.candidate) {
            hive.candidate = says;
            hive.candidateCount = 0;
        }
        hive.candidateCount++;
        if (hive.candidateCount >= SWITCH_SIGHTINGS) {
            Cell was = hive.up;
            hive.up = says;
            hive.inferred = inferred;
            hive.candidate = null;
            hive.candidateCount = 0;
            hive.pendingEvent = was == null
                    ? hive.alliance + " hive: " + shortName(says) + " up"
                    : hive.alliance + " hive tipped: " + shortName(says) + " now up";
        }
    }

    private Hive hive(Alliance alliance) {
        return alliance == Alliance.RED ? red : blue;
    }

    /** This alliance's up CELL, or null if not known yet. */
    public Cell up(Alliance alliance) {
        return hive(alliance).up;
    }

    /** This alliance's down CELL, or null if not known yet. */
    public Cell down(Alliance alliance) {
        Cell up = up(alliance);
        return up == null ? null : alliance.other(up);
    }

    /** Seconds since either CELL of this HIVE was last seen. Infinite if never. */
    public double lastSeenSec(Alliance alliance) {
        Hive hive = hive(alliance);
        return hive.lastSeenNanos == 0 ? Double.POSITIVE_INFINITY : (System.nanoTime() - hive.lastSeenNanos) / 1e9;
    }

    /** True while the answer for this HIVE came from one CELL only. */
    public boolean inferred(Alliance alliance) {
        return hive(alliance).inferred;
    }

    /** At the start, the robot faces its alliance's up CELL: take that as known. */
    public void assumeUp(Cell cell) {
        Hive hive = hive(Alliance.of(cell));
        hive.up = cell;
        hive.inferred = true;
        hive.candidate = null;
        hive.candidateCount = 0;
    }

    public static String shortName(Cell cell) {
        return cell == null ? "?" : cell.name().endsWith("SCORING") ? "SCORING" : "AUDIENCE";
    }

    private String heightText(Cell cell) {
        double height = heightIn[cell.ordinal()];
        if (Double.isNaN(height)) {
            return "never seen";
        }
        long ageMs = Math.round((System.nanoTime() - heightNanos[cell.ordinal()]) / 1e6);
        return String.format("%.1f in, %s", height, ageMs < 1000 ? "now" : ageMs / 1000 + " s ago");
    }

    public void report(DashboardDm dashboard, Alliance ours) {
        for (Alliance alliance : new Alliance[] {ours, ours == Alliance.RED ? Alliance.BLUE : Alliance.RED}) {
            Hive hive = hive(alliance);
            dashboard.section("HIVE " + alliance + (alliance == ours ? " (ours)" : " (theirs)"));
            if (hive.up == null) {
                dashboard.addData("Up", "not known yet");
            } else {
                double seen = lastSeenSec(alliance);
                dashboard.addData("Up", shortName(hive.up) + (hive.inferred ? " (inferred)" : "")
                        + (Double.isInfinite(seen) ? ", assumed" : seen < 1 ? ", in view"
                        : String.format(", last seen %.0f s ago", seen)));
                dashboard.addData("Down", shortName(alliance.other(hive.up)));
            }
            if (hive.candidate != null) {
                dashboard.addData("Tipping?", shortName(hive.candidate) + " up, " + hive.candidateCount
                        + " of " + SWITCH_SIGHTINGS + " sightings");
            }
            dashboard.addData("SCORING height", heightText(alliance.scoring));
            dashboard.addData("AUDIENCE height", heightText(alliance.audience));
        }
    }

    public void record(MatchRecorderDm recorder) {
        recorder.put("hive_red_up", shortName(red.up));
        recorder.put("hive_red_inferred", red.inferred);
        recorder.put("hive_blue_up", shortName(blue.up));
        recorder.put("hive_blue_inferred", blue.inferred);
        for (Cell cell : Cell.values()) {
            recorder.put("height_" + cell.name().toLowerCase(), heightIn[cell.ordinal()]);
        }
        for (Hive hive : new Hive[] {red, blue}) {
            if (hive.pendingEvent != null) {
                recorder.event(hive.pendingEvent);
                hive.pendingEvent = null;
            }
        }
    }
}
