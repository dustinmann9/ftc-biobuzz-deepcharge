package org.firstinspires.ftc.teamcode.dustin.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.dustin.drive.ConstantsDm;
import org.firstinspires.ftc.teamcode.dustin.lib.BatteryDm;
import org.firstinspires.ftc.teamcode.dustin.lib.ButtonDm;
import org.firstinspires.ftc.teamcode.dustin.lib.CsvLoggerDm;
import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.lib.PoseStorageDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.HoodDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.IntakeDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShooterDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShotDetectorDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm.Cell;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TransportDm;
import org.firstinspires.ftc.teamcode.dustin.vision.CellSpotsDm;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm.Alliance;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotPresetsDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotTableDm;
import org.firstinspires.ftc.teamcode.dustin.vision.TargetTrackerDm;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.TreeSet;

import static com.pedropathing.api.Paths.line;

/**
 * The tour autos: one match-like course, three ways to run it.
 *
 *   (drive only, ShotSource.NONE)    where can the camera see? No OpMode since 2026-12-05; to
 *                                    bring it back, a one-line subclass like TourShootCameraDm
 *   Tour Shoot - Camera (Dustin)     really shoots; aims and measures the distance with the camera
 *   Tour Shoot - Odometry (Dustin)   really shoots; aims and measures the distance from Pedro's pose
 *                                    and the CELLs' saved field spots, never from the camera
 *
 * The course (RED; BLUE is the same turned half a turn around the field center):
 *
 *   1  shoot the preloads at START, facing our up CELL (the match start)
 *   2  the GARDEN: the balls along the start wall at high y (Raj's Red Shoot Auto pick-up)
 *   3  the far shooting spot SPOT_B (Raj's second shooting spot), facing the other CELL --
 *      the one that should be up once the preloads tip the HIVE (SCORING)
 *   4  flower 1 (top wall, Raj's Red Flower): arrive, pull back into it, stay FLOWER_MS
 *   5  back to a shooting spot, shoot
 *   6  flower 2 (the far wall): back into it, stay FLOWER_MS
 *   7  back to a shooting spot, shoot, and hold there
 *
 * Which shooting spot: SPOT_B every time, unless FOLLOW_UP_CELL is on, then the spot facing our
 * up CELL as the camera last saw it. The screen always says which spot the hive state would
 * pick. Which CELL each spot faces is learned at START (the CELL of ours seen most there faces
 * the start side); until then START_SIDE_IS_AUDIENCE says.
 *
 * SHOOTING (the two shoot autos). The flywheel runs from PLAY; between shots the intake and
 * transportLeft pull balls in and transportRight waits (Raj's pick-up mode). At each shooting
 * spot:
 *   AIM    turn to face the CELL the spot faces, by at most AIM_MAX_DEG (START_AIM_MAX_DEG at
 *          the wall). CAMERA: from the camera's bearing, until AIM_FRAMES frames in a row are
 *          within AIM_TOLERANCE_DEG; the distance is the median of the camera's last ranges.
 *          ODOMETRY: from the pose to the CELL's saved spot; the distance from the same.
 *          At most AIM_TIMEOUT_MS.
 *   SPIN   the shot table (vision/ShotTableDm) sets the flywheel and hood for that distance
 *          (USE_SHOT_TABLE = false: the nearest shot preset, or FALLBACK_RPM / _HOOD_POS).
 *          Wait until the flywheel is within READY_RPM and the hood has settled, at most
 *          READY_TIMEOUT_MS.
 *   FEED   for FEED_MS, transportRight runs while the flywheel is at speed
 *          (ShooterDm.feedAllowed(): waits at most FEED_WAIT_TIMEOUT_MS). Balls are counted
 *          from the flywheel's dips.
 *   TIP    our HIVE's up CELL changing from the start of feeding to TIP_WINDOW_MS after = a
 *          ball landed: the VOLLEY row says tipped, when, and after how many balls.
 * Every ball is logged with BOTH measures, the camera's and odometry's, whichever was used, so
 * the two can be compared shot by shot.
 *
 * CELL field spots (vision/CellSpotsDm): the camera auto measures them whenever the robot
 * stands still (INIT at the start, and every stay) and saves them at STOP. Run it first: the
 * odometry auto only loads them. A CELL never measured uses its mirror on the other alliance.
 *
 * The Driver Station shows: SHOOTING (both autos), FIELD STATE (which CELL of each HIVE is up,
 * how sure, tips, tag heights), TAGS IN VIEW (per CELL: ids, % of cluster, distance, height,
 * bearing) and WHAT EACH PLACE SAW (% of loops each CELL was in view, per stay and drive).
 *
 * The SDK runs an Autonomous for 30 s if the Driver Station timer is on: tap it off.
 * INIT: Circle [b] = RED, Cross [a] = BLUE. Place the robot at that alliance's match start.
 *
 * Coordinates: Raj's frame ((0,0) bottom-right, red starts against the x = 0 wall at (9, 80)
 * facing +x), robot center, heading degrees counter-clockwise. Headings turn the short way.
 *
 * Files, in /sdcard/FIRST/analysis/ (prefix dm_hive_tour, dm_tour_camera or dm_tour_odometry):
 *   <prefix>_<time>.csv          every loop: pose, step, camera, tags, hive state, shooter, hood
 *   <prefix>_summary_<time>.csv  one row per stay, drive and tip: % of loops each CELL was seen
 *   <prefix>_shots_<time>.csv    shoot autos: one row per ball and per volley
 */
@Configurable
public abstract class HiveTourBaseDm extends OpMode {

    public enum ShotSource { NONE, CAMERA, ODOMETRY }

    /** Starting alliance; Circle [b] / Cross [a] during INIT change it. */
    public static boolean RED_ALLIANCE = true;
    /** Off: return to SPOT_B every time. On: to the spot facing our up CELL. */
    public static boolean FOLLOW_UP_CELL = false;
    /** Until learned at START: true = START / SPOT_A face our AUDIENCE CELL, SPOT_B our SCORING. */
    public static boolean START_SIDE_IS_AUDIENCE = true;

    // Places, RED, {x, y, heading deg}. Raj's values where he has one.
    /** Match start: against the wall, facing our up CELL (BiobuzzRedAuto START). */
    public static double[] START = {9, 80, 0};
    /** Start-side shooting spot, off the wall so the robot can turn (BiobuzzRedFlower OFF_WALL). */
    public static double[] SPOT_A = {21, 80, 0};
    /** Far-side shooting spot (BiobuzzRedAuto SHOOT_2), backed in. */
    public static double[] SPOT_B = {126, 67, 180};
    /** Bend between the start side and the garden / top lane (clear of the start wall). */
    public static double[] BEND = {30, 104, 0};
    /** Garden: approach, then the end of the ball row (BiobuzzRedAuto APPROACH / INTAKE_END). */
    public static double[] GARDEN_APPROACH = {15, 128, 0};
    public static double[] GARDEN = {11, 128, 0};
    /** The top lane over the HIVE base: west and east ends (BiobuzzRedAuto CROSS_START / END). */
    public static double[] LANE_W = {48, 110, 0};
    public static double[] LANE_E = {108, 106, 0};
    /** Where the robot turns round on the far side (BiobuzzRedAuto TURN). */
    public static double[] TURN_E = {120, 70, 180};
    /** Flower 1 (flower at (50, 140)): arrive, then pull back into it (BiobuzzRedFlower). */
    public static double[] FLOWER_1 = {54, 112, -90};
    public static double[] FLOWER_1_IN = {54, 123, -90};
    /** Flower 2 (flower at (144, 96)): back into it, then out (BiobuzzRedFlower flower 2). */
    public static double[] FLOWER_2_IN = {134, 87, 180};
    public static double[] FLOWER_2_OUT = {122, 87, 180};

    /** Stays. SHOOT_MS is the shooting stay of the drive-only tour. */
    public static double SHOOT_MS = 2500;
    public static double GARDEN_MS = 1500;
    public static double FLOWER_MS = 1500;
    /** Give up on one straight piece of a drive after this long and go on. */
    public static double SEGMENT_TIMEOUT_MS = 4000;
    /** Rows of the "what each place saw" table on the Driver Station. */
    public static int ROWS_SHOWN = 6;

    // --- Shooting (the two shoot autos) ---
    public static double AIM_TOLERANCE_DEG = 2;
    /** CAMERA: frames in a row within AIM_TOLERANCE_DEG to count as aimed. */
    public static int AIM_FRAMES = 3;
    /** Never turn further than this from the spot's planned heading to aim (a bad sighting). */
    public static double AIM_MAX_DEG = 25;
    /** At START the robot touches the wall: a bigger turn would swing a corner into it. */
    public static double START_AIM_MAX_DEG = 5;
    public static double AIM_TIMEOUT_MS = 2000;
    /** CAMERA: ranges in the median for the distance. */
    public static int RANGE_SAMPLES = 5;
    /** Flywheel this close to the target counts as ready (ShooterDm's own tolerance is 10). */
    public static double READY_RPM = 50;
    public static double READY_TIMEOUT_MS = 3000;
    /** How long transportRight feeds: long enough for every ball. */
    public static double FEED_MS = 2500;
    /** Preloads take longer: three balls in a row. */
    public static double PRELOAD_FEED_MS = 3000;
    /** No distance, or no presets saved: these (the first night's MEDIUM numbers). */
    public static double FALLBACK_RPM = 2190;
    public static double FALLBACK_HOOD_POS = 0.765;
    /**
     * true: the flywheel and hood come from the shot table (vision/ShotTableDm) at the measured
     * distance, as in the TeleOp. false: the nearest shot preset (CLOSE / MEDIUM / FAR).
     */
    public static boolean USE_SHOT_TABLE = true;
    /**
     * Our HIVE tipping (its up CELL changing) from the start of feeding until this long after
     * feeding stops counts as this volley's tip: a ball landed in the CELL. ms.
     */
    public static double TIP_WINDOW_MS = 3000;
    /** Balls this long after feeding stops still count for that volley, ms. */
    public static double VOLLEY_LATE_MS = 400;
    /** A stay must be this old before its sightings measure CELL spots (the robot has stopped). */
    public static double STILL_AFTER_MS = 300;
    /** ... and the robot turning slower than this, deg/s. */
    public static double STILL_MAX_TURN_DEG_S = 10;

    private static final String[] SHORT = {"RS", "RA", "BA", "BS"};   // Cell order

    protected final ShotSource source;
    private final String filePrefix;

    protected HiveTourBaseDm(ShotSource source, String filePrefix) {
        this.source = source;
        this.filePrefix = filePrefix;
    }

    private boolean shooting() {
        return source != ShotSource.NONE;
    }

    private enum Place {
        START("start"), SPOT_A("spot A (start side)"), SPOT_B("spot B (far side)"),
        GARDEN("garden"), FLOWER_1("flower 1"), FLOWER_2("flower 2"),
        /** Resolved to SPOT_A or SPOT_B when the drive starts. */
        SHOOT("shooting spot");

        final String text;

        Place(String text) {
            this.text = text;
        }
    }

    private final PoseFactory p = PoseFactory.degrees();
    private Follower follower;
    private DashboardDm dashboard;
    private TagCameraDm camera;
    private final HiveStateDm hive = new HiveStateDm();
    private MatchRecorderDm recorder;
    private CsvLoggerDm summary;
    private CsvLoggerDm shotsFile;
    private BatteryDm battery;
    private final ElapsedTime runTimer = new ElapsedTime();
    private boolean running;

    // Mechanisms: shoot autos only (null in the drive-only tour).
    private IntakeDm intake;
    private TransportDm transport;
    private ShooterDm shooter;
    private HoodDm hood;
    private final ShotDetectorDm detector = new ShotDetectorDm();
    private ShotPresetsDm presets;
    private final CellSpotsDm cellSpots = new CellSpotsDm();
    private String cellSpotsSaved = "";
    /** ShooterDm.TARGET_RPM as it was at INIT: put back at STOP (it is static, the next OpMode sees it). */
    private double rpmBefore = Double.NaN;

    private final ButtonDm.Group buttons = new ButtonDm.Group();
    private final ButtonDm pickRed = buttons.add(() -> gamepad1.b);
    private final ButtonDm pickBlue = buttons.add(() -> gamepad1.a);
    private boolean red;

    // ------------------------------------------------------------ the course

    /** Drive to a place (ms < 0), stay for ms (infinite = to the end), or shoot there. */
    private static final class Task {
        final Place place;
        final double ms;
        final String what;
        final boolean shoot;

        Task(Place place, double ms, String what, boolean shoot) {
            this.place = place;
            this.ms = ms;
            this.what = what;
            this.shoot = shoot;
        }
    }

    private final List<Task> tasks = new ArrayList<>();
    private int taskIndex = -1;
    private final ElapsedTime taskTimer = new ElapsedTime();
    private Tally tally;                                   // this task's
    private Place at = Place.START;                        // where the robot is (or was last)
    private final List<Pose> route = new ArrayList<>();    // this drive's remaining points
    private final ElapsedTime segmentTimer = new ElapsedTime();
    private boolean segmentStarted;
    private String status = "waiting for PLAY";
    private String shootChoice = "--";

    // ------------------------------------------------------------ shooting state

    private enum Phase { AIM, SPIN, FEED, DONE }

    /** One shooting stay. */
    private static final class Volley {
        final int number;
        final String place;
        final Cell cell;
        String preset = "", distanceFrom = "", aimNote = "";
        double distanceIn = Double.NaN, targetRpm, hoodPos;
        double aimMs, spinMs;
        boolean ready;
        int balls;
        /** CAMERA aim: medians of the bearing and the cluster's yaw over the last frames. */
        double aimBearingDeg = Double.NaN, aimYawDeg = Double.NaN;
        /** Our HIVE's up CELL when feeding started; the tip (a ball in the CELL), if any. */
        Cell upAtFeed;
        long feedStartMs = -1, feedEndMs = -1, tipMs = -1;
        int ballsBeforeTip = -1;

        Volley(int number, String place, Cell cell) {
            this.number = number;
            this.place = place;
            this.cell = cell;
        }
    }

    private Phase phase = Phase.DONE;
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private Volley volley;                     // the open one (counting balls), or null
    private Volley closing;                    // stopped counting balls, its row waits for a tip (or TIP_WINDOW_MS)
    private long volleyClosesAtMs = -1;
    private final ShotTableDm shotTable = new ShotTableDm();
    // The open volley's CELL, last seen by the camera: for balls shot while it is out of view.
    private TagCameraDm.FromRobot lastSeen;
    private double lastSeenYawDeg = Double.NaN;
    private long lastSeenFrameNanos;
    private final List<Volley> volleys = new ArrayList<>();
    private int strayBalls;
    private Pose shootHold;                    // where the robot holds while shooting (planned heading)
    private double plannedHeadingDeg;
    private double aimMaxDeg;
    private long lastAimFrame;
    private int aimedFrames;
    private final List<Double> ranges = new ArrayList<>();
    private final List<Double> bearings = new ArrayList<>();
    private final List<Double> yaws = new ArrayList<>();
    private ShotDetectorDm.Shot lastShot;
    private Object[] lastShotRow;

    // ------------------------------------------------------------ what was seen

    /** How often each CELL was in view during one task (out of loops with a working camera). */
    private static final class Tally {
        final String name;
        int loops, working;
        final int[] seen = new int[4];
        final TreeSet<Integer> ids = new TreeSet<>();
        double x, y, headingDeg;

        Tally(String name) {
            this.name = name;
        }

        void add(TagCameraDm camera, Pose pose) {
            loops++;
            x = pose.x();
            y = pose.y();
            headingDeg = Math.toDegrees(pose.heading());
            if (!camera.working()) {
                return;
            }
            working++;
            for (Cell cell : Cell.values()) {
                List<AprilTagSingleDetection> tags = camera.tags(cell);
                if (camera.cluster(cell) != null || !tags.isEmpty()) {
                    seen[cell.ordinal()]++;
                }
                for (AprilTagSingleDetection tag : tags) {
                    ids.add(tag.id);
                }
            }
        }

        int pct(Cell cell) {
            return working == 0 ? 0 : Math.round(100f * seen[cell.ordinal()] / working);
        }

        String row() {
            StringBuilder text = new StringBuilder();
            for (Cell cell : Cell.values()) {
                text.append(SHORT[cell.ordinal()]).append(' ').append(pct(cell)).append("  ");
            }
            if (working < loops) {
                text.append("(camera down ").append(Math.round(100f * (loops - working) / Math.max(1, loops))).append("%)");
            }
            return text.toString().trim();
        }
    }

    private final List<Tally> done = new ArrayList<>();
    private final Tally whole = new Tally("whole run");

    // Tips.
    private final Cell[] lastUp = new Cell[2];      // by Alliance ordinal
    private final int[] tips = new int[2];
    private final String[] lastTip = {"none yet", "none yet"};

    /** Our CELL that START / SPOT_A face: learned at START, else from START_SIDE_IS_AUDIENCE. */
    private Cell startSideCell;
    private String startSideSource = "setting";

    // ------------------------------------------------------------ OpMode

    @Override
    public void init() {
        red = RED_ALLIANCE;
        dashboard = new DashboardDm(telemetry);
        follower = ConstantsDm.create(hardwareMap);
        follower.setPose(pose(START));
        camera = new TagCameraDm(hardwareMap);
        battery = new BatteryDm(hardwareMap);
        recorder = new MatchRecorderDm(filePrefix, battery);
        recorder.watchSettings(HiveTourBaseDm.class, HiveStateDm.class, TagCameraDm.class, CellSpotsDm.class,
                ShotPresetsDm.class, ShotTableDm.class, ShooterDm.class, HoodDm.class, ShotDetectorDm.class);
        summary = new CsvLoggerDm(filePrefix + "_summary",
                "t_s", "event", "name", "x", "y", "heading_deg", "loops", "camera_working_pct",
                "red_scoring_pct", "red_audience_pct", "blue_audience_pct", "blue_scoring_pct",
                "ids_seen", "red_up", "red_how", "red_tips", "blue_up", "blue_how", "blue_tips", "note");
        if (shooting()) {
            rpmBefore = ShooterDm.TARGET_RPM;
            intake = new IntakeDm(hardwareMap);
            transport = new TransportDm(hardwareMap);
            shooter = new ShooterDm(hardwareMap);
            hood = new HoodDm(hardwareMap);
            presets = new ShotPresetsDm();
            shotsFile = new CsvLoggerDm(filePrefix + "_shots",
                    "t_s", "event", "source", "volley", "place", "cell", "ball", "preset", "distance_used_in",
                    "distance_from", "cam_range_in", "cam_bearing_deg", "odo_range_in", "odo_bearing_deg",
                    "cell_spot", "target_rpm", "hit_rpm", "dip_rpm", "recovery_ms", "hood_pos", "ready",
                    "aim_ms", "spin_ms", "balls", "x", "y", "heading_deg", "our_up", "battery_v",
                    "hood_deg", "cam_yaw_deg", "cam_age_ms",
                    "last_cam_range_in", "last_cam_bearing_deg", "last_cam_yaw_deg", "last_cam_age_ms",
                    "aim_cam_bearing_deg", "aim_cam_yaw_deg",
                    "up_at_feed", "tipped", "tip_after_feed_start_s", "balls_before_tip", "note");
        }
    }

    @Override
    public void init_loop() {
        buttons.update();
        if (pickRed.pressed()) {
            red = true;
        }
        if (pickBlue.pressed()) {
            red = false;
        }
        follower.update();
        follower.setPose(pose(START));
        watch();
        if (source == ShotSource.CAMERA) {
            cellSpots.learn(camera, follower.pose());   // standing still at a known pose
        }
        recorder.setPhase("INIT");
        record();

        dashboard.addLine(title() + " -- start, garden, far spot, flower 1, spot, flower 2, spot.");
        dashboard.addData("Alliance", (red ? "RED" : "BLUE") + "   (Circle [b] = RED, Cross [a] = BLUE)");
        Pose start = pose(START);
        dashboard.addData("Place the robot at", String.format("%.0f, %.0f facing %.0f deg (%s match start)",
                start.x(), start.y(), Math.toDegrees(start.heading()), red ? "red" : "blue"));
        dashboard.addData("Shooting spot", FOLLOW_UP_CELL ? "the one facing our up CELL" : "spot B every time");
        dashboard.addData("Driver Station", "turn the 30 s timer OFF (the tour takes over a minute)");
        if (shooting()) {
            dashboard.addData("Shot presets", presets.loadResult());
            dashboard.addData("Cell spots", cellSpots.loadResult());
            if (source == ShotSource.ODOMETRY) {
                dashboard.addData("Our cells", HiveStateDm.shortName(ours().scoring) + " " + cellSpots.text(ours().scoring)
                        + ", " + HiveStateDm.shortName(ours().audience) + " " + cellSpots.text(ours().audience));
            }
        }
        show();
    }

    private String title() {
        return source == ShotSource.NONE ? "Hive Tour (drive only)"
                : source == ShotSource.CAMERA ? "Tour Shoot - CAMERA" : "Tour Shoot - ODOMETRY";
    }

    @Override
    public void start() {
        startSideCell = START_SIDE_IS_AUDIENCE ? ours().audience : ours().scoring;
        double shootMs = shooting() ? 0 : SHOOT_MS;
        tasks.clear();
        tasks.add(new Task(Place.START, shootMs, "shooting the preloads", true));
        tasks.add(new Task(Place.GARDEN, -1, null, false));
        tasks.add(new Task(Place.GARDEN, GARDEN_MS, "picking up (garden)", false));
        tasks.add(new Task(Place.SHOOT, -1, null, false));
        tasks.add(new Task(Place.SHOOT, shootMs, "shooting load 1", true));
        tasks.add(new Task(Place.FLOWER_1, -1, null, false));
        tasks.add(new Task(Place.FLOWER_1, FLOWER_MS, "picking up (flower 1)", false));
        tasks.add(new Task(Place.SHOOT, -1, null, false));
        tasks.add(new Task(Place.SHOOT, shootMs, "shooting load 2", true));
        tasks.add(new Task(Place.FLOWER_2, -1, null, false));
        tasks.add(new Task(Place.FLOWER_2, FLOWER_MS, "picking up (flower 2)", false));
        tasks.add(new Task(Place.SHOOT, -1, null, false));
        tasks.add(new Task(Place.SHOOT, shootMs, "shooting load 3", true));
        tasks.add(new Task(Place.SHOOT, Double.POSITIVE_INFINITY, "done, holding", false));

        at = Place.START;
        follower.setPose(pose(START));
        runTimer.reset();
        running = true;
        if (shooting()) {
            hood.enable();
            hood.goToPosition(FALLBACK_HOOD_POS);
            ShooterDm.TARGET_RPM = FALLBACK_RPM;
            shooter.setSpinning(true);
        }
        recorder.setPhase("RUN");
        recorder.event(title() + " start, " + (red ? "RED" : "BLUE")
                + (shooting() && USE_SHOT_TABLE ? ", shot table " + shotTable.source() : ""));
        nextTask();
    }

    @Override
    public void loop() {
        follower.update();
        runTask();
        watch();
        if (shooting()) {
            intake.update();
            transport.update();
            shooter.update();
            hood.update();
            watchBalls();
        }
        record();
        PoseStorageDm.save(follower.pose());

        dashboard.addData("Alliance", red ? "RED" : "BLUE");
        dashboard.addData("Step", status);
        dashboard.addData("Time (s)", round1(runTimer.seconds()));
        dashboard.addData("Spot by hive state", shootChoice);
        show();
    }

    @Override
    public void stop() {
        follower.stop();
        follower.update();
        try {
            if (tally != null) {
                finishTask("stopped");
            }
            if (running) {
                writeTally("whole_run", whole, "");
            }
            if (shooting()) {
                intake.stop();
                transport.stop();
                shooter.stop();
                hood.stop();
                finishVolley();
                flushShot();
                writeVolley();
                ShooterDm.TARGET_RPM = rpmBefore;
            }
            if (source == ShotSource.CAMERA && running) {
                cellSpotsSaved = cellSpots.saveRun();
                recorder.event("cell spots " + (cellSpotsSaved.isEmpty() ? "not saved (too few sightings)" : "saved: " + cellSpotsSaved));
            }
            recorder.setPhase("STOP");
            recorder.endLoop();
        } finally {
            recorder.close();
            summary.close();
            if (shotsFile != null) {
                shotsFile.close();
            }
            camera.stop();
        }
    }

    // ------------------------------------------------------------ places and routes

    private Alliance ours() {
        return red ? Alliance.RED : Alliance.BLUE;
    }

    /** A RED place as a pose; BLUE turned half a turn around the field center. */
    private Pose pose(double[] place) {
        return red ? p.of(place[0], place[1], place[2])
                : p.of(144 - place[0], 144 - place[1], place[2] + 180);
    }

    /** A RED waypoint with its own heading. */
    private Pose pose(double[] place, double headingDeg) {
        return pose(new double[] {place[0], place[1], headingDeg});
    }

    /** The CELL a place faces: START / SPOT_A the start side's, SPOT_B the other. */
    private Cell cellFacing(Place place) {
        return place == Place.SPOT_B ? ours().other(startSideCell) : startSideCell;
    }

    /** SPOT_A or SPOT_B: by our up CELL if FOLLOW_UP_CELL, else SPOT_B. Updates shootChoice. */
    private Place shootingSpot() {
        Cell up = hive.up(ours());
        Place byHive = up == null || startSideCell == null ? null : up == startSideCell ? Place.SPOT_A : Place.SPOT_B;
        shootChoice = byHive == null ? "our up CELL not known yet"
                : HiveStateDm.shortName(up) + " up -> " + byHive.text
                  + " (spot A faces " + HiveStateDm.shortName(startSideCell) + ", " + startSideSource + ")";
        return FOLLOW_UP_CELL && byHive != null ? byHive : Place.SPOT_B;
    }

    /** The points from place `from` to place `to`, in order (the last one is `to`). */
    private List<Pose> routeTo(Place from, Place to) {
        List<Pose> points = new ArrayList<>();
        boolean startSide = from == Place.START || from == Place.SPOT_A || from == Place.GARDEN;
        // Leaving a flower or the start wall first.
        if (from == Place.FLOWER_1) {
            points.add(pose(FLOWER_1));
        } else if (from == Place.FLOWER_2) {
            points.add(pose(FLOWER_2_OUT));
        } else if (from == Place.START) {
            points.add(pose(SPOT_A, START[2]));   // straight off the wall, no turning
        }
        switch (to) {
            case GARDEN:
                points.add(pose(BEND, GARDEN[2]));
                points.add(pose(GARDEN_APPROACH));
                points.add(pose(GARDEN));
                break;
            case SPOT_A:
                if (from == Place.FLOWER_1 || from == Place.GARDEN) {
                    points.add(pose(BEND, SPOT_A[2]));
                } else if (!startSide) {   // from the far side: back along the top lane
                    points.add(pose(LANE_E, SPOT_A[2]));
                    points.add(pose(LANE_W, SPOT_A[2]));
                    points.add(pose(BEND, SPOT_A[2]));
                }
                points.add(pose(SPOT_A));
                break;
            case SPOT_B:
                if (from == Place.FLOWER_2) {
                    points.add(pose(SPOT_B));
                    break;
                }
                if (startSide && from != Place.GARDEN) {
                    points.add(pose(BEND, LANE_W[2]));
                }
                if (startSide) {
                    points.add(pose(LANE_W));
                }
                points.add(pose(LANE_E, startSide ? LANE_E[2] : FLOWER_1[2]));
                points.add(pose(TURN_E));
                points.add(pose(SPOT_B));
                break;
            case FLOWER_1:
                if (startSide) {
                    points.add(pose(BEND, (SPOT_A[2] + FLOWER_1[2]) / 2));
                } else {
                    points.add(pose(TURN_E));
                    points.add(pose(LANE_E, FLOWER_1[2]));
                }
                points.add(pose(FLOWER_1));
                points.add(pose(FLOWER_1_IN));
                break;
            case FLOWER_2:
                if (startSide) {
                    points.add(pose(BEND, LANE_W[2]));
                    points.add(pose(LANE_W));
                    points.add(pose(LANE_E));
                    points.add(pose(TURN_E));
                }
                points.add(pose(FLOWER_2_IN));
                break;
            default:
                break;
        }
        return points;
    }

    // ------------------------------------------------------------ running the course

    private void nextTask() {
        taskIndex++;
        taskTimer.reset();
        route.clear();
        if (taskIndex >= tasks.size()) {
            tally = null;
            status = "done";
            return;
        }
        Task task = tasks.get(taskIndex);
        if (task.ms < 0) {
            Place to = task.place == Place.SHOOT ? shootingSpot() : task.place;
            String name = "drive " + at.text + " -> " + to.text;
            route.addAll(routeTo(at, to));
            at = to;
            tally = new Tally(name);
            status = name;
            startSegment();
        } else {
            tally = new Tally(task.what + " @ " + at.text);
            status = tally.name;
            follower.hold(follower.pose());
            if (task.shoot && shooting()) {
                startShot();
            }
        }
        recorder.event(status);
    }

    private void startSegment() {
        if (route.isEmpty()) {
            return;
        }
        Pose from = follower.pose();
        Pose to = route.get(0);
        follower.follow(line(from, to).linear(from, to));
        segmentTimer.reset();
        segmentStarted = false;
    }

    private void runTask() {
        if (tally == null) {
            return;
        }
        tally.add(camera, follower.pose());
        Task task = tasks.get(taskIndex);
        if (task.ms < 0) {
            boolean arrived = segmentStarted && follower.atParametricEnd();
            segmentStarted = true;
            boolean late = segmentTimer.milliseconds() > SEGMENT_TIMEOUT_MS;
            if (route.isEmpty() || arrived || late) {
                if (late) {
                    recorder.event("segment timed out");
                }
                if (!route.isEmpty()) {
                    route.remove(0);
                }
                if (route.isEmpty()) {
                    follower.hold(follower.pose());
                    finishTask(late ? "last segment timed out" : "");
                    nextTask();
                } else {
                    startSegment();
                }
            }
            return;
        }
        // A stay.
        if (at == Place.START && !Double.isInfinite(task.ms)) {
            learnStartSide();
        }
        if (source == ShotSource.CAMERA && taskTimer.milliseconds() > STILL_AFTER_MS
                && Math.abs(Math.toDegrees(follower.velocity().omega)) < STILL_MAX_TURN_DEG_S) {
            cellSpots.learn(camera, follower.pose());
        }
        if (task.shoot && shooting()) {
            runShot();
            if (phase == Phase.DONE) {
                finishTask("");
                nextTask();
            }
            return;
        }
        if (taskTimer.milliseconds() >= task.ms) {
            finishTask("");
            nextTask();
        }
    }

    /** At START: the CELL of ours seen most is the one the start side faces. */
    private void learnStartSide() {
        Alliance alliance = ours();
        int scoring = tally.seen[alliance.scoring.ordinal()];
        int audience = tally.seen[alliance.audience.ordinal()];
        if (scoring + audience >= 5 && scoring != audience) {
            startSideCell = scoring > audience ? alliance.scoring : alliance.audience;
            startSideSource = "seen at start";
        }
    }

    private void finishTask(String note) {
        if (tally == null || tally.loops == 0) {
            return;
        }
        done.add(tally);
        writeTally(tasks.get(taskIndex).ms < 0 ? "drive" : "stay", tally, note);
        recorder.event(tally.name + ": " + tally.row());
    }

    // ------------------------------------------------------------ shooting

    private void startShot() {
        finishVolley();
        flushShot();
        writeVolley();   // its tip window is cut short by this volley
        lastSeen = null;
        lastSeenYawDeg = Double.NaN;
        Cell cell = cellFacing(at);
        volley = new Volley(volleys.size() + 1, at.text, cell);
        volleys.add(volley);
        volleyClosesAtMs = -1;
        Pose here = follower.pose();
        double[] planned = at == Place.START ? START : at == Place.SPOT_A ? SPOT_A : SPOT_B;
        plannedHeadingDeg = Math.toDegrees(pose(planned).heading());
        aimMaxDeg = at == Place.START ? START_AIM_MAX_DEG : AIM_MAX_DEG;
        shootHold = p.of(here.x(), here.y(), plannedHeadingDeg);
        follower.hold(shootHold);
        lastAimFrame = 0;
        aimedFrames = 0;
        ranges.clear();
        bearings.clear();
        yaws.clear();
        phase = Phase.AIM;
        phaseTimer.reset();
        status = tally.name + ": aiming at " + cell.sdkName + " (" + source + ")";
        recorder.event(status);
    }

    private void runShot() {
        switch (phase) {
            case AIM:
                boolean aimed = source == ShotSource.CAMERA ? aimByCamera() : aimByOdometry();
                if (aimed || phaseTimer.milliseconds() > AIM_TIMEOUT_MS) {
                    volley.aimMs = phaseTimer.milliseconds();
                    if (!aimed) {
                        volley.aimNote = "aim timed out" + (volley.aimNote.isEmpty() ? "" : "; " + volley.aimNote);
                    }
                    if (source == ShotSource.CAMERA) {
                        volley.distanceIn = median(ranges);
                        volley.distanceFrom = ranges.isEmpty() ? "none (CELL not seen)" : "camera, " + ranges.size() + " frames";
                        volley.aimBearingDeg = median(bearings);
                        volley.aimYawDeg = median(yaws);
                    }
                    setUpShot();
                }
                break;
            case SPIN:
                boolean ready = Math.abs(shooter.getAvgRPM() - ShooterDm.TARGET_RPM) < READY_RPM && hood.settled();
                if (ready || phaseTimer.milliseconds() > READY_TIMEOUT_MS) {
                    volley.spinMs = phaseTimer.milliseconds();
                    volley.ready = ready;
                    volley.feedStartMs = nowMs();
                    volley.upAtFeed = hive.up(ours());
                    feed(true);
                    phase = Phase.FEED;
                    phaseTimer.reset();
                    status = tally.name + ": feeding";
                    recorder.event(status + (ready ? "" : " (flywheel/hood NOT ready, timed out)"));
                }
                break;
            case FEED:
                double feedMs = volley.number == 1 && at == Place.START ? PRELOAD_FEED_MS : FEED_MS;
                if (phaseTimer.milliseconds() > feedMs) {
                    feed(false);
                    shooter.feedAllowed(false);   // ends the wait, so the next volley's starts fresh
                    volleyClosesAtMs = nowMs();
                    volley.feedEndMs = volleyClosesAtMs;
                    phase = Phase.DONE;
                } else {
                    // Like Square in the TeleOp: each ball waits for the flywheel to recover,
                    // at most ShooterDm.FEED_WAIT_TIMEOUT_MS.
                    feed(shooter.feedAllowed(true));
                }
                break;
            default:
                break;
        }
    }

    /** CAMERA: turn by the CELL's bearing. True once AIM_FRAMES frames in a row are on target. */
    private boolean aimByCamera() {
        AprilTagClusterDetection cluster = camera.cluster(volley.cell);
        if (cluster == null || cluster.frameAcquisitionNanoTime == lastAimFrame
                || cluster.percentClusterFound < CellSpotsDm.MIN_CLUSTER_PCT) {
            return false;
        }
        lastAimFrame = cluster.frameAcquisitionNanoTime;
        TagCameraDm.FromRobot seen = TagCameraDm.fromRobot(cluster);
        if (seen == null) {
            return false;
        }
        ranges.add(seen.rangeIn);
        bearings.add(seen.bearingDeg);
        yaws.add(cluster.ftcPose == null ? Double.NaN : cluster.ftcPose.yaw);
        while (ranges.size() > RANGE_SAMPLES) {
            ranges.remove(0);
            bearings.remove(0);
            yaws.remove(0);
        }
        // Aim the shooter, not the robot's center (TargetTrackerDm.SHOOTER_LEFT_IN).
        double turn = seen.bearingDeg - TargetTrackerDm.aimedBearingDeg(seen.rangeIn);
        aimedFrames = Math.abs(turn) < AIM_TOLERANCE_DEG ? aimedFrames + 1 : 0;
        if (aimedFrames >= AIM_FRAMES) {
            return true;
        }
        double want = Math.toDegrees(follower.pose().heading()) + turn;
        if (holdFacing(want) != want) {
            volley.aimNote = "aim limited to " + aimMaxDeg + " deg from planned";
        }
        return false;
    }

    /** ODOMETRY: turn toward the CELL's saved spot. True once facing it. */
    private boolean aimByOdometry() {
        double[] spot = cellSpots.get(volley.cell);
        if (spot == null) {
            volley.aimNote = "no saved spot for " + volley.cell + ": planned heading";
            volley.distanceFrom = "none (no cell spot)";
            return true;
        }
        Pose now = follower.pose();
        volley.distanceIn = Math.hypot(spot[0] - now.x(), spot[1] - now.y());
        // Aim the shooter, not the robot's center (TargetTrackerDm.SHOOTER_LEFT_IN).
        double toCell = Math.toDegrees(Math.atan2(spot[1] - now.y(), spot[0] - now.x()))
                - TargetTrackerDm.aimedBearingDeg(volley.distanceIn);
        double held = holdFacing(toCell);
        volley.distanceFrom = "odometry, cell spot " + cellSpots.source(volley.cell);
        if (held != toCell) {
            volley.aimNote = "aim limited to " + aimMaxDeg + " deg from planned";
        }
        return Math.abs(Math.toDegrees(wrap(Math.toRadians(held) - now.heading()))) < AIM_TOLERANCE_DEG;
    }

    /** Holds the shooting spot facing this heading, limited to aimMaxDeg from planned. Returns the heading held. */
    private double holdFacing(double headingDeg) {
        double offset = Math.toDegrees(wrap(Math.toRadians(headingDeg - plannedHeadingDeg)));
        if (Math.abs(offset) <= aimMaxDeg) {
            follower.hold(p.of(shootHold.x(), shootHold.y(), headingDeg));
            return headingDeg;
        }
        double held = plannedHeadingDeg + Math.signum(offset) * aimMaxDeg;
        follower.hold(p.of(shootHold.x(), shootHold.y(), held));
        return held;
    }

    /** The preset nearest the distance (or the fallback) to the flywheel and hood. */
    private void setUpShot() {
        ShotPresetsDm.Spot spot = USE_SHOT_TABLE ? null : presets.choose(volley.distanceIn);
        if (USE_SHOT_TABLE) {
            // No distance: the table's middle row (see ShotTableDm).
            volley.preset = Double.isNaN(volley.distanceIn) ? "TABLE (no distance)"
                    : shotTable.isInRange(volley.distanceIn, Double.NaN) ? "TABLE" : "TABLE (out of range)";
            volley.targetRpm = shotTable.targetRpm(volley.distanceIn);
            volley.hoodPos = HoodDm.positionFor(shotTable.hoodAngleDeg(volley.distanceIn));
        } else if (spot == null) {
            volley.preset = Double.isNaN(volley.distanceIn) ? "FALLBACK (no distance)" : "FALLBACK (no presets)";
            volley.targetRpm = FALLBACK_RPM;
            volley.hoodPos = FALLBACK_HOOD_POS;
        } else {
            ShotPresetsDm.Preset preset = presets.get(spot);
            volley.preset = spot.toString();
            volley.targetRpm = preset.rpm;
            volley.hoodPos = Double.isNaN(preset.hoodPos) ? FALLBACK_HOOD_POS : preset.hoodPos;
        }
        ShooterDm.TARGET_RPM = volley.targetRpm;
        hood.goToPosition(volley.hoodPos);
        phase = Phase.SPIN;
        phaseTimer.reset();
        status = tally.name + ": " + volley.preset + ", spinning to " + Math.round(volley.targetRpm);
        recorder.event(String.format("%s: distance %s (%s) -> %s, %.0f RPM, hood %.3f%s", tally.name,
                Double.isNaN(volley.distanceIn) ? "--" : String.format("%.1f in", volley.distanceIn),
                volley.distanceFrom, volley.preset, volley.targetRpm, volley.hoodPos,
                volley.aimNote.isEmpty() ? "" : " [" + volley.aimNote + "]"));
    }

    /** Feeding: transportRight joins in. Otherwise pick-up mode: intake + transportLeft only. */
    private void feed(boolean on) {
        intake.setState(IntakeDm.State.INTAKE);
        transport.setSides(TransportDm.State.FEED, on ? TransportDm.State.FEED : TransportDm.State.OFF);
    }

    /** Balls from the flywheel's dips: each into the open volley, or stray. */
    private void watchBalls() {
        long now = nowMs();
        rememberSighting();
        watchForTip(volley, now);
        watchForTip(closing, now);
        ShotDetectorDm.Shot shot = detector.update(now, shooter.isSpinning() && !shooter.hasEncoderFault(),
                ShooterDm.TARGET_RPM, shooter.getRPM(), shooter.getAvgRPM());
        if (shot != null) {
            flushShot();
            lastShot = shot;
            if (volley != null) {
                volley.balls++;
            } else {
                strayBalls++;
            }
            lastShotRow = shotRow("BALL", shot);
        }
        ShotDetectorDm.Shot finished = detector.finished();
        if (finished != null && finished == lastShot && lastShotRow != null) {
            lastShotRow[17] = round1(finished.dipRpm());
            lastShotRow[18] = finished.recoveryMs();
            flushShot();
        }
        if (volley != null && volleyClosesAtMs >= 0 && now - volleyClosesAtMs > VOLLEY_LATE_MS) {
            finishVolley();
        }
        if (closing != null && (closing.tipMs >= 0 || closing.feedEndMs < 0
                || now - closing.feedEndMs > TIP_WINDOW_MS)) {
            flushShot();
            writeVolley();
        }
    }

    /** The open volley's CELL, whenever the camera sees enough of it: kept for balls shot while it's out of view. */
    private void rememberSighting() {
        if (volley == null) {
            return;
        }
        AprilTagClusterDetection cluster = camera.cluster(volley.cell);
        if (cluster == null || cluster.percentClusterFound < CellSpotsDm.MIN_CLUSTER_PCT
                || cluster.frameAcquisitionNanoTime == lastSeenFrameNanos) {
            return;
        }
        TagCameraDm.FromRobot seen = TagCameraDm.fromRobot(cluster);
        if (seen != null) {
            lastSeen = seen;
            lastSeenYawDeg = cluster.ftcPose == null ? Double.NaN : cluster.ftcPose.yaw;
            lastSeenFrameNanos = cluster.frameAcquisitionNanoTime;
        }
    }

    /** Our HIVE tipping while this volley feeds, or within TIP_WINDOW_MS after: a ball landed. */
    private void watchForTip(Volley v, long now) {
        if (v == null || v.feedStartMs < 0 || v.tipMs >= 0 || v.upAtFeed == null) {
            return;
        }
        Cell up = hive.up(ours());
        if (up != null && up != v.upAtFeed) {
            v.tipMs = now;
            v.ballsBeforeTip = v.balls;
            recorder.event(String.format("volley %d TIPPED our hive (%s up) %.1f s after feeding started, after %d balls",
                    v.number, HiveStateDm.shortName(up), (now - v.feedStartMs) / 1000.0, v.balls));
        }
    }

    private void flushShot() {
        if (lastShotRow != null) {
            shotsFile.writeRow(lastShotRow);
            lastShotRow = null;
        }
    }

    /** Stop counting balls for the open volley; its row is written once its tip window is over. */
    private void finishVolley() {
        if (volley == null) {
            return;
        }
        writeVolley();   // an older one still waiting
        closing = volley;
        volley = null;
        volleyClosesAtMs = -1;
    }

    /** The waiting volley's row, with whether it tipped our hive. */
    private void writeVolley() {
        if (closing == null) {
            return;
        }
        shotsFile.writeRow(shotRow("VOLLEY", null, closing));
        recorder.event(String.format("volley %d at %s: %d balls (%s, %s), %s", closing.number, closing.place,
                closing.balls, closing.preset, closing.distanceFrom,
                closing.tipMs >= 0 ? "TIPPED" : "no tip"));
        closing = null;
    }

    private Object[] shotRow(String event, ShotDetectorDm.Shot shot) {
        return shotRow(event, shot, volley);
    }

    /** One row of the shots file: this moment, with the camera's AND odometry's view of the CELL. */
    private Object[] shotRow(String event, ShotDetectorDm.Shot shot, Volley v) {
        Cell cell = v != null ? v.cell : cellFacing(at);
        Pose now = follower.pose();
        AprilTagClusterDetection cluster = camera.cluster(cell);
        TagCameraDm.FromRobot seen = cluster == null ? null : TagCameraDm.fromRobot(cluster);
        boolean lastKnown = lastSeen != null && v != null && v == volley;
        boolean fed = v != null && v.feedStartMs >= 0;
        boolean tipped = v != null && v.tipMs >= 0;
        double[] spot = cellSpots.get(cell);
        Double odoRange = spot == null ? null : Math.hypot(spot[0] - now.x(), spot[1] - now.y());
        Double odoBearing = spot == null ? null
                : Math.toDegrees(wrap(Math.atan2(spot[1] - now.y(), spot[0] - now.x()) - now.heading()));
        return new Object[] {
                round1(runTimer.seconds()), event, source, v == null ? "" : v.number, v == null ? "" : clean(v.place),
                cell, shot == null ? "" : shot.number, v == null ? "" : v.preset,
                v == null || Double.isNaN(v.distanceIn) ? "" : round1(v.distanceIn), v == null ? "" : clean(v.distanceFrom),
                seen == null ? "" : round1(seen.rangeIn), seen == null ? "" : round1(seen.bearingDeg),
                odoRange == null ? "" : round1(odoRange), odoBearing == null ? "" : round1(odoBearing),
                clean(cellSpots.text(cell)), Math.round(ShooterDm.TARGET_RPM),
                shot == null ? "" : round1(shot.hitRpm), "", "", round3(hood.position()),
                v == null ? "" : v.ready, v == null ? "" : Math.round(v.aimMs), v == null ? "" : Math.round(v.spinMs),
                v == null ? "" : v.balls, round1(now.x()), round1(now.y()), Math.round(Math.toDegrees(now.heading())),
                HiveStateDm.shortName(hive.up(ours())), round1(battery.getVoltage()),
                round1(hood.angleDeg()),
                seen == null || cluster.ftcPose == null ? "" : round1(cluster.ftcPose.yaw),
                cluster == null ? "" : Math.round(TagCameraDm.ageMs(cluster)),
                lastKnown ? round1(lastSeen.rangeIn) : "", lastKnown ? round1(lastSeen.bearingDeg) : "",
                lastKnown && !Double.isNaN(lastSeenYawDeg) ? round1(lastSeenYawDeg) : "",
                lastKnown ? Math.round((System.nanoTime() - lastSeenFrameNanos) / 1e6) : "",
                v == null || Double.isNaN(v.aimBearingDeg) ? "" : round1(v.aimBearingDeg),
                v == null || Double.isNaN(v.aimYawDeg) ? "" : round1(v.aimYawDeg),
                fed && v.upAtFeed != null ? HiveStateDm.shortName(v.upAtFeed) : "",
                fed ? tipped : "",
                tipped ? round1((v.tipMs - v.feedStartMs) / 1000.0) : "",
                tipped ? v.ballsBeforeTip : "",
                v == null ? (shot == null ? "" : "stray ball") : clean(v.aimNote)};
    }

    /** The median, NaNs left out; NaN if there are none. */
    private static double median(List<Double> values) {
        List<Double> known = new ArrayList<>();
        for (Double value : values) {
            if (value != null && !Double.isNaN(value)) {
                known.add(value);
            }
        }
        if (known.isEmpty()) {
            return Double.NaN;
        }
        double[] sorted = new double[known.size()];
        for (int i = 0; i < sorted.length; i++) {
            sorted[i] = known.get(i);
        }
        Arrays.sort(sorted);
        int mid = sorted.length / 2;
        return sorted.length % 2 == 1 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2;
    }

    // ------------------------------------------------------------ watching

    private void watch() {
        camera.update();
        hive.update(camera);
        if (running) {
            whole.add(camera, follower.pose());
        }
        for (Alliance alliance : Alliance.values()) {
            Cell up = hive.up(alliance);
            int a = alliance.ordinal();
            if (up == lastUp[a]) {
                continue;
            }
            Pose pose = follower.pose();
            String where = running
                    ? String.format("%.0f s at (%.0f, %.0f), %s", runTimer.seconds(), pose.x(), pose.y(), status)
                    : "during INIT";
            if (lastUp[a] == null) {
                summaryRow("hive_first", alliance + " " + HiveStateDm.shortName(up) + " up", "first seen " + where);
            } else {
                tips[a]++;
                lastTip[a] = HiveStateDm.shortName(up) + " up, " + where;
                summaryRow("hive_tip", alliance + " tipped: " + HiveStateDm.shortName(up) + " up", where);
            }
            lastUp[a] = up;
        }
        if (running && taskIndex < tasks.size()) {
            shootingSpot();   // keeps "Spot by hive state" current
        }
    }

    // ------------------------------------------------------------ screen and files

    private void show() {
        if (shooting()) {
            showShooting();
        }
        dashboard.section("FIELD STATE");
        for (Alliance alliance : Alliance.values()) {
            dashboard.addData(alliance + " HIVE up", hiveText(alliance));
            dashboard.addData(alliance + " tips", tips[alliance.ordinal()] + "  (last: " + lastTip[alliance.ordinal()] + ")");
        }
        hive.report(dashboard, ours());

        dashboard.section("TAGS IN VIEW");
        dashboard.addData("Camera", camera.working() ? "working"
                : "NOT WORKING" + (camera.problem().isEmpty() ? "" : ": " + camera.problem()));
        String ids = camera.idsSeen();
        dashboard.addData("Tag ids now", ids.isEmpty() ? "none" : ids);
        for (Cell cell : Cell.values()) {
            dashboard.addData(cell.sdkName + " (" + cell.ids() + ")", cellText(cell));
        }

        dashboard.section("WHAT EACH PLACE SAW (% of loops in view)");
        dashboard.addLine("RS/RA = red SCORING/AUDIENCE, BS/BA = blue. 0 everywhere = blind spot.");
        if (running) {
            dashboard.addData("Whole run", whole.row());
        }
        if (tally != null && tally.loops > 0) {
            dashboard.addData("NOW " + tally.name, tally.row());
        }
        for (int i = done.size() - 1; i >= Math.max(0, done.size() - ROWS_SHOWN); i--) {
            dashboard.addData(done.get(i).name, done.get(i).row());
        }

        dashboard.section("ROBOT");
        dashboard.showPose(follower.pose());
        dashboard.update();
    }

    private void showShooting() {
        dashboard.section("SHOOTING (" + source + ")");
        dashboard.addData("Flywheel", String.format("%.0f target / %.0f actual RPM, power %.0f%%%s",
                ShooterDm.TARGET_RPM, shooter.getAvgRPM(), shooter.getPower() * 100,
                shooter.hasEncoderFault() ? ", ENCODER FAULT" : ""));
        dashboard.addData("Hood", String.format("servo %.3f%s", hood.position(),
                hood.present() ? (hood.settled() ? "" : " moving") : " (MISSING)"));
        Volley v = volley != null ? volley : volleys.isEmpty() ? null : volleys.get(volleys.size() - 1);
        if (v != null) {
            dashboard.addData("Volley " + v.number, v.place + " at " + HiveStateDm.shortName(v.cell)
                    + ": " + (volley != null ? phase : "done") + ", " + v.balls + " balls");
            dashboard.addData("Distance used", (Double.isNaN(v.distanceIn) ? "--" : round1(v.distanceIn) + " in")
                    + " from " + (v.distanceFrom.isEmpty() ? "..." : v.distanceFrom));
            dashboard.addData("Preset", v.preset.isEmpty() ? "..." : v.preset + String.format(", %.0f RPM, hood %.3f",
                    v.targetRpm, v.hoodPos));
            if (!v.aimNote.isEmpty()) {
                dashboard.addData("Aim", v.aimNote);
            }
            dashboard.addData("Other measure", otherMeasure(v.cell));
        }
        for (int i = volleys.size() - 1; i >= 0; i--) {
            Volley old = volleys.get(i);
            if (old != volley && old != v) {
                dashboard.addLine(old.number + ". " + old.place + ": " + old.balls + " balls, " + old.preset
                        + (Double.isNaN(old.distanceIn) ? "" : " @ " + round1(old.distanceIn) + " in"));
            }
        }
        dashboard.addData("Stray balls", strayBalls);
        dashboard.addData("Cell spots", source == ShotSource.CAMERA
                ? "measuring: " + spotsRunText() + (cellSpotsSaved.isEmpty() ? "" : "  SAVED")
                : HiveStateDm.shortName(ours().scoring) + " " + cellSpots.text(ours().scoring) + ", "
                  + HiveStateDm.shortName(ours().audience) + " " + cellSpots.text(ours().audience));
    }

    /** The measure NOT used to shoot, right now, for comparing: camera vs odometry distance. */
    private String otherMeasure(Cell cell) {
        Pose now = follower.pose();
        if (source == ShotSource.CAMERA) {
            double[] spot = cellSpots.get(cell);
            return spot == null ? "odometry: no cell spot yet"
                    : String.format("odometry %.1f in (cell spot %s)", Math.hypot(spot[0] - now.x(), spot[1] - now.y()),
                    cellSpots.source(cell));
        }
        AprilTagClusterDetection cluster = camera.cluster(cell);
        TagCameraDm.FromRobot seen = cluster == null ? null : TagCameraDm.fromRobot(cluster);
        return seen == null ? "camera: CELL not in view"
                : String.format("camera %.1f in, bearing %+.1f deg", seen.rangeIn, seen.bearingDeg);
    }

    private String spotsRunText() {
        StringBuilder text = new StringBuilder();
        for (Cell cell : Cell.values()) {
            if (cellSpots.runSamples(cell) > 0) {
                text.append(SHORT[cell.ordinal()]).append(' ').append(cellSpots.runSamples(cell)).append("  ");
            }
        }
        return text.length() == 0 ? "no sightings yet" : text.toString().trim() + " sightings";
    }

    /** "SCORING (in view)", "AUDIENCE (4 s ago, inferred)", "? (never seen)". */
    private String hiveText(Alliance alliance) {
        Cell up = hive.up(alliance);
        if (up == null) {
            return "? (never seen)";
        }
        double seen = hive.lastSeenSec(alliance);
        return HiveStateDm.shortName(up) + " (" + (seen < 1 ? "in view" : Math.round(seen) + " s ago")
                + (hive.inferred(alliance) ? ", inferred" : "") + ")";
    }

    /** "ids 31 32, 50% of cluster, 48 in away, 42 in high, +5 deg" or "--". */
    private String cellText(Cell cell) {
        List<AprilTagSingleDetection> tags = camera.tags(cell);
        AprilTagClusterDetection cluster = camera.cluster(cell);
        if (cluster == null && tags.isEmpty()) {
            return "--";
        }
        StringBuilder text = new StringBuilder();
        if (!tags.isEmpty()) {
            text.append("ids");
            for (AprilTagSingleDetection tag : tags) {
                text.append(' ').append(tag.id);
            }
        } else {
            text.append("cluster only");
        }
        if (cluster != null) {
            text.append(", ").append(Math.round(cluster.percentClusterFound)).append("% of cluster");
            TagCameraDm.FromRobot seen = TagCameraDm.fromRobot(cluster);
            if (seen != null) {
                text.append(String.format(", %.0f in away, %.0f in high, %+.0f deg",
                        seen.rangeIn, seen.heightIn, seen.bearingDeg));
            }
        }
        return text.toString();
    }

    private void record() {
        Pose pose = follower.pose();
        recorder.put("step", status);
        recorder.put("alliance", red ? "RED" : "BLUE");
        recorder.put("x", pose.x());
        recorder.put("y", pose.y());
        recorder.put("heading_deg", Math.toDegrees(pose.heading()));
        for (Cell cell : Cell.values()) {
            recorder.put("in_view_" + SHORT[cell.ordinal()].toLowerCase(),
                    camera.cluster(cell) != null || !camera.tags(cell).isEmpty());
        }
        recorder.put("red_tips", tips[Alliance.RED.ordinal()]);
        recorder.put("blue_tips", tips[Alliance.BLUE.ordinal()]);
        recorder.put("spot_by_hive", shootChoice);
        if (shooting()) {
            recorder.put("shot_phase", volley == null ? "" : phase.toString());
            recorder.put("volley", volley == null ? null : volley.number);
            recorder.put("balls_in_volley", volley == null ? null : volley.balls);
            recorder.put("distance_used", volley == null ? null : volley.distanceIn);
            shooter.record(recorder);
            hood.record(recorder);
            intake.record(recorder);
            transport.record(recorder);
        }
        camera.record(recorder);
        hive.record(recorder);
        recorder.endLoop();
    }

    private void writeTally(String event, Tally tally, String note) {
        StringBuilder ids = new StringBuilder();
        for (int id : tally.ids) {
            ids.append(id).append(' ');
        }
        summary.writeRow(round1(runTimer.seconds()), event, clean(tally.name),
                round1(tally.x), round1(tally.y), Math.round(tally.headingDeg),
                tally.loops == 0 ? "" : tally.loops,
                tally.loops == 0 ? "" : Math.round(100f * tally.working / tally.loops),
                pctCell(tally, Cell.RED_SCORING), pctCell(tally, Cell.RED_AUDIENCE),
                pctCell(tally, Cell.BLUE_AUDIENCE), pctCell(tally, Cell.BLUE_SCORING),
                ids.toString().trim(),
                HiveStateDm.shortName(hive.up(Alliance.RED)), clean(hiveText(Alliance.RED)), tips[Alliance.RED.ordinal()],
                HiveStateDm.shortName(hive.up(Alliance.BLUE)), clean(hiveText(Alliance.BLUE)), tips[Alliance.BLUE.ordinal()],
                clean(note));
    }

    /** Blank for rows that aren't a tally (tips), so they don't read as "0% seen". */
    private static Object pctCell(Tally tally, Cell cell) {
        return tally.loops == 0 ? "" : tally.pct(cell);
    }

    private void summaryRow(String event, String name, String note) {
        Pose pose = follower.pose();
        Tally here = new Tally(name);
        here.x = pose.x();
        here.y = pose.y();
        here.headingDeg = Math.toDegrees(pose.heading());
        writeTally(event, here, note);
        recorder.event(name + " (" + note + ")");
    }

    private static long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }

    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private static String clean(String text) {
        return text == null ? "" : text.replace(',', ';').replace('\n', ' ');
    }

    private static double round1(double value) {
        return Math.round(value * 10) / 10.0;
    }

    private static double round3(double value) {
        return Math.round(value * 1000) / 1000.0;
    }
}
