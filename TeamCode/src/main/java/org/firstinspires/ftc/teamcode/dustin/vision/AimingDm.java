package org.firstinspires.ftc.teamcode.dustin.vision;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dustin.drive.DriveTrainDm;
import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.IndicatorLightsDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.IndicatorLightsDm.Color;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm.Cell;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm.Alliance;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * Everything the TeleOps need from the camera, in one place: the camera, which CELL of each HIVE
 * is up (HiveStateDm), where the target is and how to aim at it (TargetTrackerDm), whether a
 * shot is good (ShotWindowDm), and the driver lights (IndicatorLightsDm).
 *
 * The OpMode decides the buttons; this class decides what they mean:
 *   setAlliance()         before startInit(): the OpMode's alliance (RED / BLUE TeleOp)
 *   pickAlliance()        INIT only: change the alliance and its match start pose (test OpModes)
 *   overrideNext/Off()    aim at a chosen CELL instead of our up CELL, or go back to automatic
 *   turnPower()           L1: turn power that points the front at the target (null = no target,
 *                         let the driver turn)
 *   driveToShotPowers()   R1: powers that drive to the shooting spot
 *   trimRpm/Hood(), resetTrim()   the operator's corrections, added on top of the shot table
 *
 * No camera (unplugged, or TagCameraDm.ENABLED off): no target, so L1/R1 do nothing and the
 * driver drives as usual; everything is still recorded.
 *
 * Call order each loop: update() before driving (so driving uses this loop's sighting), then
 * updateLights() and report()/record().
 */
public class AimingDm {

    private final TagCameraDm camera;
    private final HiveStateDm hive = new HiveStateDm();
    private final TargetTrackerDm tracker = new TargetTrackerDm();
    private final ShotWindowDm shotWindow = new ShotWindowDm();
    private final ShotTableDm shotTable = new ShotTableDm();
    private final IndicatorLightsDm lights;

    private Alliance alliance = Alliance.RED;
    /** null = automatic (our HIVE's up CELL); otherwise the CELL the driver picked. */
    private Cell override;
    /** Always this CELL, whatever the HIVE state (the shooting test); null = normal. */
    private Cell fixedTarget;
    /** The CELL being aimed at. */
    private Cell cell = Cell.RED_SCORING;
    private boolean goodShot;
    private boolean seesTags;       // the target CELL's tags are in view this loop
    private boolean readyToShoot;   // GREEN: tags seen, in range and aimed, flywheel and hood ready
    private boolean atRpm;          // flywheel on and at targetRpm() (table + operator trim)
    /**
     * The operator's corrections, added on top of the shot table wherever the robot is: the table
     * gives the speed and angle for this distance, the trim fixes what the table gets wrong (or,
     * while it's a stub, is the whole adjustment). Kept until resetTrim() or the end of the OpMode.
     */
    private double rpmTrim;
    private double hoodTrimDeg;
    private final List<String> events = new ArrayList<>();

    public AimingDm(HardwareMap hardwareMap) {
        camera = new TagCameraDm(hardwareMap);
        lights = new IndicatorLightsDm(hardwareMap);
    }

    public Alliance alliance() {
        return alliance;
    }

    public TagCameraDm camera() {
        return camera;
    }

    /** The CELL being aimed at now: our up CELL, the override, or the fixed target. */
    public Cell cell() {
        return cell;
    }

    /** Our HIVE's up CELL, or null if not known yet. */
    public Cell upCell() {
        return hive.up(alliance);
    }

    /** True when our up CELL was worked out from the other one being down, not seen up. */
    public boolean upInferred() {
        return hive.inferred(alliance);
    }

    /** Seconds since either of our CELLs was last seen (infinite = never). */
    public double upSeenSecAgo() {
        return hive.lastSeenSec(alliance);
    }

    /** The alliance, fixed by the OpMode. Call before startInit(). */
    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    /** Aim at this CELL only (and pick its alliance). Call before startInit(). */
    public void setFixedTarget(Cell target) {
        fixedTarget = target;
        alliance = Alliance.of(target);
        cell = target;
    }

    /** Start of INIT: Pedro to our match start, and start learning where the CELLs are. */
    public void startInit(DriveTrainDm drive) {
        drive.setMatchStart(alliance == Alliance.BLUE);
        events.add("start pose " + alliance);
        tracker.startLearning();   // sightings from an old start pose don't count
    }

    /** INIT only: changes the alliance and moves Pedro to its match start. */
    public void pickAlliance(Alliance picked, DriveTrainDm drive) {
        if (picked != alliance) {
            alliance = picked;
            override = null;
            startInit(drive);
        }
    }

    /** At PLAY: what was learned in INIT becomes the CELLs' field spots. */
    public void finishInit() {
        tracker.finishLearning();
    }

    /** Override: SCORING, then AUDIENCE, then SCORING... */
    public void overrideNext() {
        override = override == alliance.scoring ? alliance.audience : alliance.scoring;
        events.add("target override " + HiveStateDm.shortName(override));
    }

    public void overrideOff() {
        if (override != null) {
            override = null;
            events.add("target automatic");
        }
    }

    /** Camera, HIVE state, target choice, tracker, and the tracker's pose correction to Pedro. */
    public void update(DriveTrainDm drive) {
        camera.update();
        hive.update(camera);

        Cell target = fixedTarget != null ? fixedTarget : override;
        if (target == null) {
            target = hive.up(alliance);
        }
        if (target == null) {
            // Not known yet: whichever of ours is in view, else SCORING.
            target = camera.cluster(alliance.audience) != null && camera.cluster(alliance.scoring) == null
                    ? alliance.audience : alliance.scoring;
        }
        if (target != cell) {
            events.add("target " + target);
            cell = target;
        }

        tracker.setCell(cell);
        tracker.update(camera, drive.pose(), drive.turnRateDegS());
        if (tracker.correctedPose() != null) {
            drive.setPose(tracker.correctedPose());
        }
    }

    /**
     * Driver's heading reset (A): the robot faces straight away from the drivers, so its field
     * heading is this alliance's "up". Wins over everything: from now until the end of the run
     * the camera corrects only x and y, never the heading.
     */
    public void driverSetHeading(DriveTrainDm drive, double forwardHeading) {
        Pose now = drive.pose();
        drive.setPose(new Pose(now.x(), now.y(), forwardHeading));
        tracker.driverSetHeading();
        events.add(String.format("heading reset by driver (A) to %.0f deg; camera heading corrections off",
                Math.toDegrees(forwardHeading)));
    }

    public boolean hasTarget() {
        return tracker.hasTarget();
    }

    /** L1: turn power toward the target, or null when there's none (the driver turns). */
    public Double turnPower(DriveTrainDm drive) {
        return tracker.hasTarget() ? tracker.turnToTarget(drive.pose(), drive.turnRateDegS()) : null;
    }

    /** R1: {forward, left, turn} to the shooting spot; all 0 without a target. */
    public double[] driveToShotPowers(DriveTrainDm drive) {
        return tracker.driveToShot(drive.pose(), drive.turnRateDegS());
    }

    public boolean atShot(DriveTrainDm drive) {
        return tracker.atShot(drive.pose());
    }

    public String aimSource() {
        return tracker.aimSource();
    }

    /** Floor distance from the robot's center to the target (camera or odometry), in. NaN = none. */
    public double distanceIn(DriveTrainDm drive) {
        return tracker.hasTarget() ? tracker.distanceIn(drive.pose()) : Double.NaN;
    }

    /** How far the front points from the target, degrees, + = target to the left. NaN = none. */
    public double aimErrorDeg(DriveTrainDm drive) {
        return tracker.hasTarget() ? tracker.aimErrorDeg(drive.pose()) : Double.NaN;
    }

    public boolean goodShot() {
        return goodShot;
    }

    /** The flywheel speed to use from where the robot is now: the shot table's, plus the operator's trim. */
    public double targetRpm(DriveTrainDm drive) {
        return shotTable.targetRpm(distanceIn(drive)) + rpmTrim;
    }

    /** The hood angle to use from where the robot is now: the shot table's, plus the operator's trim. */
    public double targetHoodDeg(DriveTrainDm drive) {
        return shotTable.hoodAngleDeg(distanceIn(drive)) + hoodTrimDeg;
    }

    /**
     * Operator: flywheel faster (+) or slower (-) than the table, from here on. The speed it gives
     * stays within minRpm..maxRpm.
     */
    public void trimRpm(double deltaRpm, DriveTrainDm drive, double minRpm, double maxRpm) {
        double table = shotTable.targetRpm(distanceIn(drive));
        double target = Math.max(minRpm, Math.min(maxRpm, table + rpmTrim + deltaRpm));
        rpmTrim = target - table;
        events.add(String.format("rpm trim %+.0f (target %.0f)", rpmTrim, target));
    }

    /**
     * Operator: hood higher (+) or lower (-) than the table, from here on. The angle it gives
     * stays within the hood's end stops (minDeg..maxDeg), so pressing past a stop does nothing
     * instead of building up trim the hood can't follow.
     */
    public void trimHood(double deltaDeg, DriveTrainDm drive, double minDeg, double maxDeg) {
        double table = shotTable.hoodAngleDeg(distanceIn(drive));
        double target = Math.max(minDeg, Math.min(maxDeg, table + hoodTrimDeg + deltaDeg));
        hoodTrimDeg = target - table;
        events.add(String.format("hood trim %+.1f deg (target %.1f)", hoodTrimDeg, target));
    }

    /** Operator: back to the table's speed and angle. */
    public void resetTrim() {
        rpmTrim = 0;
        hoodTrimDeg = 0;
        events.add("trim reset");
    }

    public double rpmTrim() {
        return rpmTrim;
    }

    public double hoodTrimDeg() {
        return hoodTrimDeg;
    }

    /** The shot light is GREEN: tags in view, in range and aimed, flywheel at speed, hood there. */
    public boolean readyToShoot() {
        return readyToShoot;
    }

    /**
     * The driver lights, and the same as the top two lines of the dashboard.
     *
     * SHOT light ("shotLight"), what the driver watches while holding L1:
     *   RED    = the camera can't see the target CELL's tags (or the camera is down)
     *   YELLOW = it sees them, but the shot isn't ready (range or aim, flywheel, or hood)
     *   GREEN  = it sees them, and isInRange() && isAtRpm() (ShotTableDm, stubs for now), the
     *            front is aimed (ShotWindowDm) and the hood has reached its angle: ready to shoot
     * HIVE light ("hiveLight", optional): color = the CELL aimed at (orange SCORING, azure
     * AUDIENCE), blinking when it isn't our known up CELL, off = no target.
     * A light missing from the robot config is simply skipped.
     *
     * @param flywheelOn  the flywheel is spinning
     * @param avgRpm      its averaged speed (ShooterDm.getAvgRPM())
     * @param hoodReady   hood has reached targetHoodDeg() (true if there is no hood)
     */
    public void updateLights(DriveTrainDm drive, DashboardDm dashboard, boolean flywheelOn, double avgRpm,
                             boolean hoodReady) {
        Cell up = hive.up(alliance);
        boolean target = tracker.hasTarget();
        goodShot = shotWindow.good(tracker, drive.pose(), shotTable);
        // The table judges "at speed" for its own number; the trim shifts both sides equally.
        atRpm = flywheelOn && shotTable.isAtRpm(avgRpm - rpmTrim, distanceIn(drive));
        boolean flywheelReady = atRpm;
        AprilTagClusterDetection cluster = camera.working() ? camera.cluster(cell) : null;
        seesTags = cluster != null && cluster.ftcPose != null;
        readyToShoot = seesTags && goodShot && flywheelReady && hoodReady;

        Color hiveColor = !target ? Color.OFF : cell == alliance.scoring ? Color.ORANGE : Color.AZURE;
        lights.setHive(hiveColor, target && cell != up);
        lights.setShot(!seesTags ? Color.RED : readyToShoot ? Color.GREEN : Color.YELLOW, false);
        lights.update();

        dashboard.addLine("UP: " + HiveStateDm.shortName(up)
                + (up != null && hive.inferred(alliance) ? " (inferred)" : "")
                + "   AIMING AT: " + (target ? HiveStateDm.shortName(cell) : "nothing")
                + (override != null ? " (OVERRIDE)" : ""));
        dashboard.addLine("SHOT: " + (readyToShoot ? "READY" : !seesTags ? "can't see the tags"
                : !goodShot ? shotWindow.why()
                : !flywheelReady ? (flywheelOn ? "flywheel not at " + Math.round(targetRpm(drive))
                        + " RPM" : "flywheel off")
                : "hood not at its angle yet")
                + (camera.working() ? "" : "   [CAMERA DOWN]"));
        dashboard.addLine(String.format("SET: %.0f RPM (%+.0f)   hood %.0f deg (%+.0f)%s", targetRpm(drive), rpmTrim,
                targetHoodDeg(drive), hoodTrimDeg, rpmTrim == 0 && hoodTrimDeg == 0 ? "" : "   Circle = reset"));
    }

    /**
     * Simpler lights for the Shooting Test, which sets the flywheel and hood by hand: they show
     * only what the camera sees. SHOT light: RED = camera not working; YELLOW = working, but the
     * target CELL's tags aren't in view (or too few of them); GREEN = in view, and its distance
     * is within the shot table's range (ShotTableDm.isInRange()). HIVE light as in updateLights().
     */
    public void updateTestLights() {
        AprilTagClusterDetection cluster = camera.working() ? camera.cluster(cell) : null;
        TagCameraDm.FromRobot seen = cluster == null || cluster.percentClusterFound < TargetTrackerDm.MIN_CLUSTER_PCT
                ? null : TagCameraDm.fromRobot(cluster);
        Color shot = !camera.working() ? Color.RED
                : seen != null && shotTable.isInRange(seen.rangeIn, Double.NaN) ? Color.GREEN : Color.YELLOW;
        boolean target = tracker.hasTarget();
        lights.setHive(!target ? Color.OFF : cell == alliance.scoring ? Color.ORANGE : Color.AZURE,
                target && cell != hive.up(alliance));
        lights.setShot(shot, false);
        lights.update();
    }

    /** All the vision sections of the dashboard. */
    public void report(DashboardDm dashboard, DriveTrainDm drive) {
        dashboard.addData("Shot table", shotTable.source());
        dashboard.addData("Heading", tracker.headingSetByDriver() ? "set by driver (A); camera fixes x/y only"
                : "from odometry, nudged by the camera (A = facing away from the drivers)");
        lights.report(dashboard);
        hive.report(dashboard, alliance);
        reportTarget(dashboard);
        tracker.report(dashboard, drive.pose());
        camera.report(dashboard);
    }

    /** What the camera reads of the target CELL: the whole cluster, then each tag. */
    private void reportTarget(DashboardDm dashboard) {
        dashboard.section("TARGET: " + cell.sdkName + " (tags " + cell.ids() + ")"
                + (override == null ? ", automatic: our up CELL" : ", OVERRIDE (D-pad Down = automatic)"));
        if (!camera.working()) {
            dashboard.addData("Camera", "NOT WORKING" + (camera.problem().isEmpty() ? "" : ": " + camera.problem()));
        }
        AprilTagClusterDetection cluster = camera.cluster(cell);
        if (cluster == null || cluster.ftcPose == null) {
            dashboard.addData("Cluster", "not in view");
        } else {
            TagCameraDm.FromRobot robot = TagCameraDm.fromRobot(cluster);
            dashboard.addData("Cluster range / bearing", round1(cluster.ftcPose.range) + " in, "
                    + round1(cluster.ftcPose.bearing) + " deg (camera)");
            dashboard.addData("From robot center", round1(robot.rangeIn) + " in on the floor, "
                    + round1(robot.bearingDeg) + " deg, height " + round1(robot.heightIn) + " in");
            dashboard.addData("Cluster found", cluster.percentClusterFound + "%, "
                    + Math.round(TagCameraDm.ageMs(cluster)) + " ms old");
        }
        for (AprilTagSingleDetection tag : camera.tags(cell)) {
            if (tag.ftcPose != null) {
                dashboard.addData("Tag " + tag.id, round1(tag.ftcPose.range) + " in, "
                        + round1(tag.ftcPose.bearing) + " deg, conf " + Math.round(tag.decisionMargin));
            }
        }
    }

    /** Every vision column of the recording, and this loop's events. */
    public void record(MatchRecorderDm recorder, DriveTrainDm drive) {
        camera.record(recorder);
        hive.record(recorder);
        lights.record(recorder);
        recorder.put("alliance", alliance.toString());
        recorder.put("target_override", override == null ? "" : HiveStateDm.shortName(override));
        recorder.put("good_shot", goodShot);
        recorder.put("sees_target_tags", seesTags);
        recorder.put("ready_to_shoot", readyToShoot);
        recorder.put("at_table_rpm", atRpm);
        recorder.put("table_rpm", shotTable.targetRpm(distanceIn(drive)));
        recorder.put("table_hood_deg", shotTable.hoodAngleDeg(distanceIn(drive)));
        recorder.put("rpm_trim", rpmTrim);
        recorder.put("hood_trim_deg", hoodTrimDeg);
        recorder.put("target_rpm", targetRpm(drive));
        recorder.put("target_hood_deg", targetHoodDeg(drive));
        recorder.put("shot_why", shotWindow.why());
        tracker.record(recorder, drive.pose());

        AprilTagClusterDetection cluster = camera.cluster(cell);
        boolean seen = cluster != null && cluster.ftcPose != null;
        TagCameraDm.FromRobot robot = seen ? TagCameraDm.fromRobot(cluster) : null;
        recorder.put("target_cell", cell.toString());
        recorder.put("target_cluster_range", seen ? cluster.ftcPose.range : null);
        recorder.put("target_cluster_bearing", seen ? cluster.ftcPose.bearing : null);
        recorder.put("target_cluster_pct", seen ? cluster.percentClusterFound : null);
        recorder.put("target_cluster_age_ms", seen ? TagCameraDm.ageMs(cluster) : null);
        recorder.put("target_robot_range", robot == null ? null : robot.rangeIn);
        recorder.put("target_robot_bearing", robot == null ? null : robot.bearingDeg);
        recorder.put("target_height", robot == null ? null : robot.heightIn);

        for (String event : events) {
            recorder.event(event);
        }
        events.clear();
    }

    /** Just the camera's view of the target CELL and the HIVE state (no odometry): for the shooting test. */
    public void recordCamera(MatchRecorderDm recorder, DriveTrainDm drive) {
        camera.record(recorder);
        hive.record(recorder);
        recorder.put("alliance", alliance.toString());
        AprilTagClusterDetection cluster = camera.cluster(cell);
        boolean seen = cluster != null && cluster.ftcPose != null;
        TagCameraDm.FromRobot robot = seen ? TagCameraDm.fromRobot(cluster) : null;
        recorder.put("target_cell", cell.toString());
        recorder.put("cluster_seen", seen);
        recorder.put("cluster_pct", seen ? cluster.percentClusterFound : null);
        recorder.put("cluster_age_ms", seen ? TagCameraDm.ageMs(cluster) : null);
        recorder.put("cam_range", seen ? cluster.ftcPose.range : null);
        recorder.put("cam_bearing", seen ? cluster.ftcPose.bearing : null);
        recorder.put("cam_elevation", seen ? cluster.ftcPose.elevation : null);
        recorder.put("cam_yaw", seen ? cluster.ftcPose.yaw : null);
        recorder.put("cam_x", seen ? cluster.ftcPose.x : null);
        recorder.put("cam_y", seen ? cluster.ftcPose.y : null);
        recorder.put("cam_z", seen ? cluster.ftcPose.z : null);
        recorder.put("robot_range", robot == null ? null : robot.rangeIn);
        recorder.put("robot_bearing", robot == null ? null : robot.bearingDeg);
        recorder.put("target_height", robot == null ? null : robot.heightIn);
        recorder.put("aim_source", tracker.aimSource());
        recorder.put("aim_error_deg", tracker.hasTarget() ? tracker.aimErrorDeg(drive.pose()) : null);
        for (String event : events) {
            recorder.event(event);
        }
        events.clear();
    }

    public void stop() {
        lights.stop();
        camera.stop();
    }

    private static double round1(double value) {
        return Math.round(value * 10) / 10.0;
    }
}
