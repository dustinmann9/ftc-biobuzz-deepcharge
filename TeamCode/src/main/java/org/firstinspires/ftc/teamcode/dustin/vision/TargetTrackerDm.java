package org.firstinspires.ftc.teamcode.dustin.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm.Cell;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/**
 * Turns camera sightings of one CELL into three things the TeleOp can use:
 *
 *   1. Pose correction. If the CELL's real field position is known (CELL_X / CELL_Y), each good
 *      sighting says where the robot must be, and Pedro's pose is nudged toward it (RELOCALIZE).
 *      AUTO_ANCHOR learns CELL_X / CELL_Y by itself: during INIT the robot sits at the known
 *      match start, so the average of its sightings there is where each CELL in view really is.
 *      Every CELL seen in INIT is learned, so when the HIVE tips mid-run the new target's spot
 *      is already known.
 *   2. Aim. turnToTarget() gives the turn power that points the robot's front (the shooter
 *      side) at the CELL, while the driver keeps translating.
 *   3. Drive to the shot. driveToShot() gives the powers that put the robot SHOT_RANGE_IN from
 *      the CELL, facing it, with the robot's heading within SHOT_HALF_WIDTH_DEG of the CELL's
 *      straight-on heading (SHOT_HEADING_DEG). That pins down a spot, not just a distance, but
 *      it needs a true heading: the TeleOp must start from the real start pose (PedroDriveDm).
 *
 * Aim sources, best first (aimSource()):
 *   CAMERA    a sighting of the target less than CAMERA_AIM_MAX_AGE_MS old. The camera's bearing
 *             is the truth; the frame is ~55 ms old when it arrives, so the Pinpoint's turn since
 *             the frame was taken is subtracted (too short a time to drift).
 *   ODOMETRY  no fresh sighting: aim at the CELL's spot on the field from Pedro's pose. Works
 *             with the tag out of view, or blocked by a defender (up to TARGET_MEMORY_MS when the
 *             spot is only an estimate; for as long as needed when it's learned).
 *   MANUAL    no target: aiming gives nothing and the driver's right stick turns.
 * Each sighting is matched with the robot's pose at the moment its frame was taken. With the
 * CELL's spot known, sightings also correct the pose: x/y, and the heading (the camera's
 * bearing shows a drifted heading directly), so odometry stays honest for when the tag leaves.
 *
 * Field frame is Pedro's: inches, heading counter-clockwise. Robot powers are Pedro's:
 * +forward, +left, +turn = counter-clockwise.
 */
@Configurable
public class TargetTrackerDm {

    // --- Sightings ---
    /** Ignore cluster readings that found less than this percent of the CELL's four tags. */
    public static int MIN_CLUSTER_PCT = 25;
    /** Ignore sightings farther than this (floor distance from the robot's center), inches. */
    public static double MAX_RANGE_IN = 120;
    /** Smoothing of the CELL's position, 0-1: 1 = trust each new sighting completely. */
    public static double SMOOTHING = 0.3;
    /** A sighting this far from the current estimate starts a new estimate, inches. */
    public static double RESET_JUMP_IN = 12;
    /** Keep aiming at the last estimate for this long without a sighting, ms. */
    public static double TARGET_MEMORY_MS = 5000;

    // --- 1. Pose correction ---
    /**
     * Real field position of each CELL (Pedro inches), in Cell order: RED_SCORING, RED_AUDIENCE,
     * BLUE_AUDIENCE, BLUE_SCORING. NaN = unknown, no correction. The HIVE tips, so a CELL's spot
     * changes with it; the up position is what matters for shooting.
     */
    public static double[] CELL_X = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    public static double[] CELL_Y = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    /**
     * Set true in Panels with the robot parked at the good shooting spot: the picked CELL's
     * current estimate becomes its CELL_X / CELL_Y, and the heading that faces it from here
     * becomes its SHOT_HEADING_DEG.
     */
    public static boolean ANCHOR_NOW = false;
    /**
     * Learn the field spot of every CELL seen during INIT (startLearning() to finishLearning()).
     * Replaces CELL_X / CELL_Y at every INIT, typed-in values included.
     */
    public static boolean AUTO_ANCHOR = true;
    /** Fewer good INIT sightings than this: nothing learned, no pose correction this run. */
    public static int AUTO_ANCHOR_MIN_SIGHTINGS = 10;
    public static boolean RELOCALIZE = true;
    /** Fraction of the camera's correction applied per sighting, 0-1. */
    public static double RELOCALIZE_GAIN = 0.2;
    /** Don't correct while turning faster than this (camera blur, timing errors), deg/s. */
    public static double RELOCALIZE_MAX_TURN_DEG_S = 60;
    /** A correction bigger than this is a bad sighting, not a drifted pose; ignored. Inches. */
    public static double RELOCALIZE_MAX_IN = 24;

    // --- 2. Aim ---
    /** Turn power per degree off target. */
    public static double AIM_P = 0.02;
    /** Turn power per deg/s of turning, to brake before the target. */
    public static double AIM_D = 0.0015;
    /** Small fixed turn power to overcome friction near the target. */
    public static double AIM_KS = 0.04;
    public static double AIM_MAX_TURN = 0.6;
    /** Close enough to aimed, degrees: no turn power inside this. */
    public static double AIM_TOLERANCE_DEG = 1.5;
    /** Aim this many degrees LEFT of the CELL's center, to correct shots landing right. */
    public static double AIM_TRIM_DEG = 0;
    /**
     * Where the shooter is, left of the robot's center, inches; negative = right. Aiming points
     * the SHOOTER (whose line of fire is parallel to the robot's heading) at the CELL, not the
     * robot's center. 2026-12-11: in line with the camera, 7 in from the right edge (7 - 9).
     */
    public static double SHOOTER_LEFT_IN = -2;

    /**
     * The CELL's bearing from the robot's center when the shooter is aimed at it, degrees
     * (+ = left): asin(SHOOTER_LEFT_IN / distance). 0 if the distance is unknown or too small.
     */
    public static double aimedBearingDeg(double rangeIn) {
        if (Double.isNaN(rangeIn) || rangeIn <= Math.abs(SHOOTER_LEFT_IN)) {
            return 0;
        }
        return Math.toDegrees(Math.asin(SHOOTER_LEFT_IN / rangeIn));
    }
    /** Camera first (true), or always from odometry (false, the old behavior), for comparing. */
    public static boolean CAMERA_AIM = true;
    /** A sighting older than this isn't used to aim directly; odometry takes over. ms. */
    public static double CAMERA_AIM_MAX_AGE_MS = 300;
    /** Fraction of the camera's heading correction applied per sighting, 0-1 (0 = off). */
    public static double HEADING_CORRECT_GAIN = 0.1;
    /** A heading correction bigger than this is a bad sighting; ignored. Degrees. */
    public static double HEADING_CORRECT_MAX_DEG = 10;

    // --- 3. Drive to the shot ---
    /** Shooting spot: this far from the CELL (floor distance, robot center), facing it. */
    public static double SHOT_RANGE_IN = 36;
    /**
     * Each CELL's straight-on heading, Cell order (RED_SCORING, RED_AUDIENCE, BLUE_AUDIENCE,
     * BLUE_SCORING): the robot's heading, degrees, when it faces the CELL head-on. Red starts
     * facing its HIVE at 90 (north), blue at 270 (see PedroDriveDm). NaN = unknown:
     * driveToShot() then fixes only the distance.
     */
    public static double[] SHOT_HEADING_DEG = {90, 90, 270, 270};
    /**
     * The shooting spot's heading may be this many degrees either side of straight on; R1 goes
     * to the nearest such spot. 0 = always straight on. Widen once shots from an angle work.
     */
    public static double SHOT_HALF_WIDTH_DEG = 0;
    public static double DRIVE_P = 0.04;
    public static double DRIVE_KS = 0.06;
    public static double DRIVE_MAX_POWER = 0.5;
    public static double SHOT_TOLERANCE_IN = 1.5;

    /** Robot poses of the last second, so a camera frame can be matched with where we were. */
    private final PoseHistory history = new PoseHistory(1_000_000_000L);

    private Cell cell;
    private boolean known;
    private double targetX, targetY;
    private long lastSightingNanos;
    private long lastFrameUsedNanos;
    private String lastCorrection = "none";
    private double lastCorrectionIn = Double.NaN;
    private double lastHeadingCorrectionDeg = Double.NaN;

    // CAMERA aim: the last good sighting's bearing from the robot's center, and the heading the
    // robot had when that frame was taken.
    private double cameraBearingDeg = Double.NaN;
    private double headingAtFrame;
    private long cameraFrameNanos;
    private String pendingEvent;

    /** Robot pose correction to apply this loop (new Pose), or null. Read once by the TeleOp. */
    private Pose correctedPose;

    // AUTO_ANCHOR: sightings collected during INIT, per CELL.
    private boolean learning;
    private final int[] learnedCount = new int[4];
    private final double[] learnedSumX = new double[4], learnedSumY = new double[4];
    private final long[] learnedFrame = new long[4];
    private String learnResult = "";

    /** The CELL to track. Changing it forgets the old one's estimate, not its field spot. */
    public void setCell(Cell newCell) {
        if (newCell != cell) {
            cell = newCell;
            known = false;
            lastSightingNanos = 0;
            cameraBearingDeg = Double.NaN;   // that bearing was to the old CELL
        }
    }

    public Cell cell() {
        return cell;
    }

    /**
     * Start of INIT, and again whenever the start pose changes: forget every CELL's field spot
     * and start collecting sightings of every CELL. Does nothing with AUTO_ANCHOR off.
     */
    public void startLearning() {
        if (!AUTO_ANCHOR) {
            return;
        }
        for (int i = 0; i < CELL_X.length; i++) {
            CELL_X[i] = Double.NaN;
            CELL_Y[i] = Double.NaN;
        }
        learning = true;
        java.util.Arrays.fill(learnedCount, 0);
        java.util.Arrays.fill(learnedSumX, 0);
        java.util.Arrays.fill(learnedSumY, 0);
        known = false;
        learnResult = "";
    }

    /** At PLAY: each CELL's INIT average becomes its field spot, if it had enough sightings. */
    public void finishLearning() {
        if (!learning) {
            return;
        }
        learning = false;
        StringBuilder result = new StringBuilder();
        for (Cell c : Cell.values()) {
            int i = c.ordinal();
            if (learnedCount[i] >= AUTO_ANCHOR_MIN_SIGHTINGS) {
                CELL_X[i] = learnedSumX[i] / learnedCount[i];
                CELL_Y[i] = learnedSumY[i] / learnedCount[i];
                result.append(String.format("%s (%.1f, %.1f) from %d; ", c, CELL_X[i], CELL_Y[i], learnedCount[i]));
            }
        }
        learnResult = result.length() == 0
                ? "nothing learned (fewer than " + AUTO_ANCHOR_MIN_SIGHTINGS + " sightings in INIT), no pose correction"
                : "learned " + result.toString().replaceAll("; $", "");
        pendingEvent = "auto-anchor " + learnResult;
    }

    /** INIT: adds this loop's fresh sighting of each CELL to its average. */
    private void learn(TagCameraDm camera, Pose now) {
        for (Cell c : Cell.values()) {
            int i = c.ordinal();
            AprilTagClusterDetection cluster = camera.cluster(c);
            if (cluster == null || cluster.frameAcquisitionNanoTime == learnedFrame[i]
                    || cluster.percentClusterFound < MIN_CLUSTER_PCT) {
                continue;
            }
            learnedFrame[i] = cluster.frameAcquisitionNanoTime;
            double[] spot = cellOnField(cluster, now);
            if (spot == null) {
                continue;
            }
            // Skip a sighting far from the rest.
            if (learnedCount[i] >= 3 && Math.hypot(spot[0] - learnedSumX[i] / learnedCount[i],
                    spot[1] - learnedSumY[i] / learnedCount[i]) > RESET_JUMP_IN) {
                continue;
            }
            learnedSumX[i] += spot[0];
            learnedSumY[i] += spot[1];
            learnedCount[i]++;
        }
    }

    /** Where a sighting puts the CELL on the field, using the pose when its frame was taken. */
    private double[] cellOnField(AprilTagClusterDetection cluster, Pose now) {
        TagCameraDm.FromRobot seen = TagCameraDm.fromRobot(cluster);
        if (seen == null || seen.rangeIn > MAX_RANGE_IN) {
            return null;
        }
        Pose then = history.at(cluster.frameAcquisitionNanoTime, now);
        double cos = Math.cos(then.heading());
        double sin = Math.sin(then.heading());
        return new double[] {then.x() + seen.forwardIn * cos - seen.leftIn * sin,
                then.y() + seen.forwardIn * sin + seen.leftIn * cos};
    }

    /**
     * Call every loop, after the camera's and the drive's update().
     *
     * @param pose          Pedro's pose now
     * @param turnRateDegS  how fast the robot is turning now, deg/s
     */
    public void update(TagCameraDm camera, Pose pose, double turnRateDegS) {
        if (cell == null) {
            history.add(System.nanoTime(), pose);
            return;
        }
        long now = System.nanoTime();
        history.add(now, pose);
        correctedPose = null;
        if (learning) {
            learn(camera, pose);
        }

        AprilTagClusterDetection cluster = camera.cluster(cell);
        if (cluster != null && cluster.frameAcquisitionNanoTime != lastFrameUsedNanos) {
            lastFrameUsedNanos = cluster.frameAcquisitionNanoTime;
            useSighting(cluster, pose, turnRateDegS);
        }

        if (ANCHOR_NOW) {
            ANCHOR_NOW = false;
            if (known) {
                CELL_X[cell.ordinal()] = targetX;
                CELL_Y[cell.ordinal()] = targetY;
                SHOT_HEADING_DEG[cell.ordinal()] = Math.toDegrees(
                        Math.atan2(targetY - pose.y(), targetX - pose.x()));
                pendingEvent = String.format("anchored %s at (%.1f, %.1f), straight-on heading %.1f deg",
                        cell, targetX, targetY, SHOT_HEADING_DEG[cell.ordinal()]);
            }
        }
        if (fieldKnown()) {
            // With a known field spot, aim at that, not at the latest estimate. It needs no
            // sighting at all: aiming keeps working from odometry with the camera blocked.
            known = true;
            targetX = CELL_X[cell.ordinal()];
            targetY = CELL_Y[cell.ordinal()];
        }
        if (known && !fieldKnown() && sightingAgeMs() > TARGET_MEMORY_MS) {
            known = false;
            pendingEvent = "target lost";
        }
    }

    private void useSighting(AprilTagClusterDetection cluster, Pose now, double turnRateDegS) {
        if (cluster.percentClusterFound < MIN_CLUSTER_PCT) {
            return;
        }
        // The CELL on the field, as seen from where the robot was when the frame was taken.
        double[] spot = cellOnField(cluster, now);
        if (spot == null) {
            return;
        }
        double cellX = spot[0];
        double cellY = spot[1];
        Pose then = history.at(cluster.frameAcquisitionNanoTime, now);
        TagCameraDm.FromRobot seen = TagCameraDm.fromRobot(cluster);
        cameraBearingDeg = seen.bearingDeg;
        headingAtFrame = then.heading();
        cameraFrameNanos = cluster.frameAcquisitionNanoTime;

        if (learning) {
            // INIT: learn() is averaging; show the average so far.
            int i = cell.ordinal();
            if (learnedCount[i] == 0) {
                return;
            }
            targetX = learnedSumX[i] / learnedCount[i];
            targetY = learnedSumY[i] / learnedCount[i];
        } else if (fieldKnown()) {
            // The CELL's real spot is known: the sighting says where the ROBOT was. Nudge the pose.
            double errX = CELL_X[cell.ordinal()] - cellX;
            double errY = CELL_Y[cell.ordinal()] - cellY;
            lastCorrectionIn = Math.hypot(errX, errY);
            // Heading: where odometry says the CELL should appear, minus where the camera sees
            // it, is how far Pedro's heading has drifted.
            double expectedBearing = Math.toDegrees(wrap(Math.atan2(CELL_Y[cell.ordinal()] - then.y(),
                    CELL_X[cell.ordinal()] - then.x()) - then.heading()));
            lastHeadingCorrectionDeg = Math.toDegrees(wrap(Math.toRadians(expectedBearing - seen.bearingDeg)));
            if (RELOCALIZE && Math.abs(turnRateDegS) < RELOCALIZE_MAX_TURN_DEG_S
                    && lastCorrectionIn < RELOCALIZE_MAX_IN) {
                // Once the driver has set the heading (A), it wins: the camera only fixes x and y.
                double headingFix = !headingSetByDriver && Math.abs(lastHeadingCorrectionDeg) < HEADING_CORRECT_MAX_DEG
                        ? HEADING_CORRECT_GAIN * Math.toRadians(lastHeadingCorrectionDeg) : 0;
                correctedPose = new Pose(now.x() + RELOCALIZE_GAIN * errX,
                        now.y() + RELOCALIZE_GAIN * errY, now.heading() + headingFix);
                lastCorrection = String.format("%.1f in, heading %.1f deg (applied %.0f%% / %.0f%%)",
                        lastCorrectionIn, lastHeadingCorrectionDeg, RELOCALIZE_GAIN * 100,
                        headingFix == 0 ? 0 : HEADING_CORRECT_GAIN * 100);
            } else {
                lastCorrection = String.format("%.1f in, heading %.1f deg (not applied)",
                        lastCorrectionIn, lastHeadingCorrectionDeg);
            }
        } else if (!known || Math.hypot(cellX - targetX, cellY - targetY) > RESET_JUMP_IN) {
            targetX = cellX;
            targetY = cellY;
        } else {
            targetX += SMOOTHING * (cellX - targetX);
            targetY += SMOOTHING * (cellY - targetY);
        }
        if (!known) {
            pendingEvent = "target acquired";
        }
        known = true;
        lastSightingNanos = System.nanoTime();
    }

    private boolean fieldKnown() {
        return cell != null && !Double.isNaN(CELL_X[cell.ordinal()]) && !Double.isNaN(CELL_Y[cell.ordinal()]);
    }

    private boolean headingSetByDriver = false;

    /**
     * The driver has just set the heading by hand (A: "facing straight away from us"). From now
     * until the end of the run the camera no longer corrects the heading, only x and y.
     */
    public void driverSetHeading() {
        headingSetByDriver = true;
    }

    public boolean headingSetByDriver() {
        return headingSetByDriver;
    }

    /** A pose correction from this loop's sighting, or null. Give it to Pedro's setPose(). */
    public Pose correctedPose() {
        return correctedPose;
    }

    public boolean hasTarget() {
        return known;
    }

    public double sightingAgeMs() {
        return lastSightingNanos == 0 ? Double.POSITIVE_INFINITY : (System.nanoTime() - lastSightingNanos) / 1e6;
    }

    /** Floor distance from the robot's center to the CELL, inches. NaN without a target. */
    public double distanceIn(Pose pose) {
        return known ? Math.hypot(targetX - pose.x(), targetY - pose.y()) : Double.NaN;
    }

    /** How far to turn to aim the shooter at the CELL, degrees, + = left. NaN without a target. */
    public double aimErrorDeg(Pose pose) {
        if (!known) {
            return Double.NaN;
        }
        // The shooter is off the robot's center: aimed, the CELL is off-center by this much.
        double shooterDeg = aimedBearingDeg(distanceIn(pose));
        if (aimSource().equals("CAMERA")) {
            // The camera's bearing when the frame was taken, minus how far we've turned since.
            double turnedSince = Math.toDegrees(wrap(pose.heading() - headingAtFrame));
            return Math.toDegrees(wrap(Math.toRadians(cameraBearingDeg - turnedSince + AIM_TRIM_DEG - shooterDeg)));
        }
        double toTarget = Math.atan2(targetY - pose.y(), targetX - pose.x())
                + Math.toRadians(AIM_TRIM_DEG - shooterDeg);
        return Math.toDegrees(wrap(toTarget - pose.heading()));
    }

    /** Where aiming comes from right now: CAMERA, ODOMETRY or MANUAL (no target). */
    public String aimSource() {
        if (!known) {
            return "MANUAL";
        }
        boolean fresh = !Double.isNaN(cameraBearingDeg)
                && (System.nanoTime() - cameraFrameNanos) / 1e6 < CAMERA_AIM_MAX_AGE_MS;
        return CAMERA_AIM && fresh ? "CAMERA" : "ODOMETRY";
    }

    /** Turn power that points the front at the CELL. 0 without a target. */
    public double turnToTarget(Pose pose, double turnRateDegS) {
        double error = aimErrorDeg(pose);
        if (Double.isNaN(error) || Math.abs(error) < AIM_TOLERANCE_DEG) {
            return 0;
        }
        double turn = AIM_P * error - AIM_D * turnRateDegS + Math.signum(error) * AIM_KS;
        return clamp(turn, AIM_MAX_TURN);
    }

    private boolean centerKnown() {
        return cell != null && !Double.isNaN(SHOT_HEADING_DEG[cell.ordinal()]);
    }

    /** Field direction from the CELL out to the straight-on spot: opposite the heading. */
    private double centerRadians() {
        return Math.toRadians(SHOT_HEADING_DEG[cell.ordinal()] + 180);
    }

    /**
     * The shooting spot nearest the robot: SHOT_RANGE_IN from the CELL, where facing the CELL
     * puts the heading no more than SHOT_HALF_WIDTH_DEG from straight on. Without a straight-on
     * heading, the point at that distance on the line from the CELL to the robot. {x, y}, or
     * null without a target.
     */
    public double[] shotSpot(Pose pose) {
        if (!known) {
            return null;
        }
        double around = Math.atan2(pose.y() - targetY, pose.x() - targetX);   // CELL -> robot
        if (centerKnown()) {
            double center = centerRadians();
            double offset = wrap(around - center);
            double limit = Math.toRadians(SHOT_HALF_WIDTH_DEG);
            around = center + Math.max(-limit, Math.min(limit, offset));
        }
        return new double[] {targetX + SHOT_RANGE_IN * Math.cos(around),
                targetY + SHOT_RANGE_IN * Math.sin(around)};
    }

    /** How far the robot is from shotSpot(), inches. NaN without a target. */
    public double shotErrorIn(Pose pose) {
        double[] spot = shotSpot(pose);
        return spot == null ? Double.NaN : Math.hypot(spot[0] - pose.x(), spot[1] - pose.y());
    }

    /**
     * Robot powers {forward, left, turn} that bring the robot to shotSpot(), facing the CELL,
     * whichever way the robot faces. Zeros without a target.
     */
    public double[] driveToShot(Pose pose, double turnRateDegS) {
        double[] spot = shotSpot(pose);
        if (spot == null) {
            return new double[] {0, 0, 0};
        }
        double dx = spot[0] - pose.x();
        double dy = spot[1] - pose.y();
        double distance = Math.hypot(dx, dy);
        double power = 0;
        if (distance > SHOT_TOLERANCE_IN) {
            power = Math.min(DRIVE_P * distance + DRIVE_KS, DRIVE_MAX_POWER);
        }
        // Field-frame push toward the spot, turned into the robot's frame.
        double fieldX = power * dx / Math.max(distance, 1e-6);
        double fieldY = power * dy / Math.max(distance, 1e-6);
        double cos = Math.cos(pose.heading());
        double sin = Math.sin(pose.heading());
        double forward = fieldX * cos + fieldY * sin;
        double left = -fieldX * sin + fieldY * cos;
        return new double[] {forward, left, turnToTarget(pose, turnRateDegS)};
    }

    /** At the shooting spot and aimed. */
    public boolean atShot(Pose pose) {
        return known && shotErrorIn(pose) <= SHOT_TOLERANCE_IN
                && Math.abs(aimErrorDeg(pose)) <= AIM_TOLERANCE_DEG;
    }

    public void report(DashboardDm dashboard, Pose pose) {
        dashboard.section("TARGET TRACKER: " + cell);
        if (!known) {
            dashboard.addData("Target", "none yet (point the camera at the CELL)");
        } else {
            dashboard.addData("Target at", String.format("(%.1f, %.1f)%s, seen %s", targetX, targetY,
                    fieldKnown() ? " [field]" : "",
                    Double.isInfinite(sightingAgeMs()) ? "never" : Math.round(sightingAgeMs()) + " ms ago"));
            dashboard.addData("Distance / aim", String.format("%.1f in, %.1f deg from %s %s", distanceIn(pose),
                    aimErrorDeg(pose), aimSource(), atShot(pose) ? "AT SHOT" : ""));
            double[] spot = shotSpot(pose);
            dashboard.addData("Shot spot", centerKnown()
                    ? String.format("(%.1f, %.1f), %.1f in away; heading there %.0f +/- %.0f, here %.1f off",
                            spot[0], spot[1], shotErrorIn(pose), SHOT_HEADING_DEG[cell.ordinal()],
                            SHOT_HALF_WIDTH_DEG, centerOffsetDeg(pose))
                    : "distance only: no straight-on heading for this CELL");
        }
        if (learning) {
            StringBuilder counts = new StringBuilder();
            for (Cell c : Cell.values()) {
                if (learnedCount[c.ordinal()] > 0) {
                    counts.append(c).append(' ').append(learnedCount[c.ordinal()]).append(", ");
                }
            }
            dashboard.addData("Auto-anchor", (counts.length() == 0 ? "no sightings yet"
                    : counts.toString().replaceAll(", $", "")) + " (need " + AUTO_ANCHOR_MIN_SIGHTINGS
                    + "); keep the robot still at the start");
        } else if (!learnResult.isEmpty()) {
            dashboard.addData("Auto-anchor", learnResult);
        }
        dashboard.addData("Pose correction", fieldKnown() ? lastCorrection : "off (CELL field spot unknown)");
    }

    public void record(MatchRecorderDm recorder, Pose pose) {
        recorder.put("track_known", known);
        recorder.put("track_x", known ? targetX : null);
        recorder.put("track_y", known ? targetY : null);
        recorder.put("track_field_known", fieldKnown());
        recorder.put("track_age_ms", Double.isInfinite(sightingAgeMs()) ? null : sightingAgeMs());
        recorder.put("track_distance", known ? distanceIn(pose) : null);
        recorder.put("track_aim_error_deg", known ? aimErrorDeg(pose) : null);
        recorder.put("track_shot_error_in", known ? shotErrorIn(pose) : null);
        recorder.put("track_center_offset_deg", centerOffsetDeg(pose));
        recorder.put("track_correction_in", lastCorrectionIn);
        recorder.put("track_corrected", correctedPose != null);
        recorder.put("track_aim_source", aimSource());
        recorder.put("track_heading_correction_deg", lastHeadingCorrectionDeg);
        recorder.put("track_learning", learning);
        recorder.put("track_learned_count", cell == null ? 0 : learnedCount[cell.ordinal()]);
        if (pendingEvent != null) {
            recorder.event(pendingEvent);
            pendingEvent = null;
        }
    }

    /**
     * How far the heading that faces the CELL from here is from straight on, degrees. NaN if
     * either is unknown.
     */
    public double centerOffsetDeg(Pose pose) {
        if (!known || !centerKnown()) {
            return Double.NaN;
        }
        double around = Math.atan2(pose.y() - targetY, pose.x() - targetX);
        return Math.toDegrees(wrap(around - centerRadians()));
    }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private static double clamp(double value, double max) {
        return Math.max(-max, Math.min(max, value));
    }

    /** Timestamped poses, oldest dropped after maxAgeNanos. */
    private static final class PoseHistory {
        private final long maxAgeNanos;
        private final java.util.ArrayDeque<long[]> times = new java.util.ArrayDeque<>();
        private final java.util.ArrayDeque<Pose> poses = new java.util.ArrayDeque<>();

        PoseHistory(long maxAgeNanos) {
            this.maxAgeNanos = maxAgeNanos;
        }

        void add(long nanos, Pose pose) {
            times.addLast(new long[] {nanos});
            poses.addLast(pose);
            while (!times.isEmpty() && nanos - times.peekFirst()[0] > maxAgeNanos) {
                times.removeFirst();
                poses.removeFirst();
            }
        }

        /** The pose closest in time to nanos; fallback if the history doesn't reach back. */
        Pose at(long nanos, Pose fallback) {
            Pose best = fallback;
            long bestGap = Long.MAX_VALUE;
            java.util.Iterator<long[]> t = times.iterator();
            java.util.Iterator<Pose> p = poses.iterator();
            while (t.hasNext()) {
                long gap = Math.abs(t.next()[0] - nanos);
                Pose pose = p.next();
                if (gap < bestGap) {
                    bestGap = gap;
                    best = pose;
                }
            }
            return best;
        }
    }
}
