package org.firstinspires.ftc.teamcode.dustin.teleop;

import android.os.SystemClock;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.dustin.drive.PedroDriveDm;
import org.firstinspires.ftc.teamcode.dustin.lib.BatteryDm;
import org.firstinspires.ftc.teamcode.dustin.lib.ButtonDm;
import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.FlowerGateDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.IndicatorLightsDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.IndicatorLightsDm.Color;
import org.firstinspires.ftc.teamcode.dustin.subsystems.IntakeDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShooterDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm.Cell;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TransportDm;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm.Alliance;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotWindowDm;
import org.firstinspires.ftc.teamcode.dustin.vision.TargetTrackerDm;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * BioBuzz TeleOp (Dustin) with the AprilTag camera, run from ONE gamepad. A copy of
 * BioBuzzTeleOpBaseDm + BioBuzzTeleOpDm, so the match TeleOp is untouched.
 *
 * ALLIANCE AND START POSE: in INIT, D-pad Left = BLUE, Right = RED. That also puts Pedro at the
 * alliance's match start (PedroDriveDm.RED_START_* / BLUE_START_*): touching the wall, centered
 * on the up HIVE, facing it. Set the robot there before PLAY, or headings and the shooting spot
 * will be off. Keep it still during INIT: TargetTrackerDm.AUTO_ANCHOR learns where each CELL in
 * view is from there, and after PLAY the camera uses that to correct odometry drift.
 *
 * TARGET: our HIVE's up CELL, from vision/HiveStateDm (which CELL the camera sees higher). The
 * dashboard shows which CELL of each HIVE is up and down, and the recording logs every tip.
 * D-pad Up overrides it (SCORING, then AUDIENCE, then SCORING...), D-pad Down goes back to
 * automatic.
 *
 * LIGHTS (subsystems/IndicatorLightsDm, servos "hiveLight" and "shotLight"; optional):
 *   HIVE light  color = the CELL being aimed at: orange SCORING, azure AUDIENCE.
 *               Solid = it's our up CELL. Blinking = it isn't, or which is up isn't known yet
 *               (override on, or no sighting yet). Off = no target.
 *   SHOT light  green = good shot from here (vision/ShotWindowDm), yellow = target known but not
 *               a good shot yet, red = no target. Blinking = the camera isn't working, so this
 *               is from odometry and the last sightings only. White = no target AND no camera.
 * The top lines of the Driver Station show the same. The dashboard also shows what the camera reads of the target: the SDK's
 * whole-cluster range and bearing, then each of its tags.
 * vision/TargetTrackerDm turns the sightings into a spot on the field, which the bumpers use:
 * hold LB to keep the front (shooter side) pointed at the CELL while you drive, hold RB to drive
 * to the shooting spot (TargetTrackerDm.SHOT_RANGE_IN from the CELL, facing it, heading within
 * SHOT_HALF_WIDTH_DEG of the CELL's straight-on heading: 90 red, 270 blue). Let go of the
 * bumper and the sticks take over again. Both keep working from odometry for a few seconds when
 * the CELL drops out of view. Tuning, and pose correction from the camera, are in Panels under
 * TargetTrackerDm.
 *
 * GAMEPAD 1 (everything):
 *   left stick        drive (field-centric by default)
 *   right stick X     turn
 *   left trigger      hold for slow mode
 *   right trigger     hold for turbo
 *   A                 make the way the robot faces now the new "forward"
 *   BACK              switch field-centric / robot-centric
 *   B                 hold to lock in place
 *   left bumper  L1   hold: aim at the CELL (left stick still drives, right stick ignored).
 *                     From the camera when the tag is in view, from odometry when it isn't,
 *                     and with no target at all the right stick turns as usual.
 *   right bumper R1   hold: drive to the shooting spot and aim (sticks ignored)
 *   left stick click  toggle intake + transportLeft (no unjam in this OpMode)
 *   X (hold)          shoot: flywheel on + transportRight into it (+ intake on)
 *   right stick click flywheel on / off
 *   Y (hold)          flower gate down; let go = up
 *   D-pad Left/Right  INIT only: alliance BLUE / RED (and its start pose)
 *   D-pad Up          target override: SCORING, press again for AUDIENCE, and so on
 *   D-pad Down        target back to automatic (our HIVE's up CELL)
 * CELL tags: RED SCORING 30-33, RED AUDIENCE 34-37, BLUE AUDIENCE 38-41, BLUE SCORING 42-45.
 *
 * Bearing: + = the tag is to the LEFT of the camera, 0 = dead ahead. Range is camera to tag,
 * in inches. "From robot center" moves that to the middle of the robot (TagCameraDm.CAMERA_*)
 * and gives distance along the floor plus the tag's height. Ranges are only right if the
 * printed tags are 3.25 in (the black square's edge).
 * Live picture: Driver Station > menu > Camera Stream, during INIT.
 *
 * Every loop is recorded to /sdcard/FIRST/analysis/dm_camera_test_*.csv.
 */
@TeleOp(name = "Camera Test (Dustin)", group = "Dustin")
public class CameraTestTeleOpDm extends LinearOpMode {

    private PedroDriveDm drive;
    private DashboardDm dashboard;
    private Gamepad pad;   // gamepad 1, everything

    private IntakeDm intake;
    private TransportDm transport;
    private ShooterDm shooter;
    private FlowerGateDm flowerGate;
    private TagCameraDm camera;
    private final TargetTrackerDm tracker = new TargetTrackerDm();

    private MatchRecorderDm recorder;
    private int lastGamepadId;
    private boolean running;
    // What updateDriving() sent to the drivetrain this loop, for the recording.
    private double cmdForward, cmdLeft, cmdTurn;

    /** Field heading that counts as "away from the driver". Set at start and by button A. */
    private double driverForwardHeading;

    private final HiveStateDm hive = new HiveStateDm();
    private final ShotWindowDm shotWindow = new ShotWindowDm();
    private IndicatorLightsDm lights;
    private boolean goodShot;
    private Alliance alliance = Alliance.RED;
    /** null = automatic (our HIVE's up CELL); otherwise the CELL the driver picked. */
    private Cell override;
    /** The CELL being aimed at this loop. */
    private Cell cell = Cell.RED_SCORING;
    private boolean wasAtShot;

    // Must be ABOVE the buttons -- they register themselves while being created.
    private final ButtonDm.Group buttons = new ButtonDm.Group();

    private final ButtonDm slowMode       = buttons.add(() -> pad.left_trigger > 0.5);
    private final ButtonDm turboMode      = buttons.add(() -> pad.right_trigger > 0.5);
    private final ButtonDm resetForward   = buttons.add(() -> pad.a);
    private final ButtonDm toggleCentric  = buttons.add(() -> pad.back);
    private final ButtonDm lockPosition   = buttons.add(() -> pad.b);

    private final ButtonDm aim            = buttons.add(() -> pad.left_bumper);
    private final ButtonDm goToShot       = buttons.add(() -> pad.right_bumper);
    private final ButtonDm intakeOn       = buttons.toggle(() -> pad.left_stick_button);
    private final ButtonDm shoot          = buttons.add(() -> pad.x);
    private final ButtonDm flywheel       = buttons.add(() -> pad.right_stick_button);
    private final ButtonDm flower         = buttons.add(() -> pad.y);

    private final ButtonDm overrideNext   = buttons.add(() -> pad.dpad_up);
    private final ButtonDm overrideOff    = buttons.add(() -> pad.dpad_down);
    private final ButtonDm pickBlue       = buttons.add(() -> pad.dpad_left);
    private final ButtonDm pickRed        = buttons.add(() -> pad.dpad_right);

    @Override
    public void runOpMode() {
        dashboard = new DashboardDm(telemetry);
        drive = new PedroDriveDm(hardwareMap);

        intake = new IntakeDm(hardwareMap);
        transport = new TransportDm(hardwareMap);
        shooter = new ShooterDm(hardwareMap);
        flowerGate = new FlowerGateDm(hardwareMap);
        camera = new TagCameraDm(hardwareMap);
        lights = new IndicatorLightsDm(hardwareMap);

        recorder = new MatchRecorderDm("dm_camera_test", new BatteryDm(hardwareMap));
        recorder.watchSettings(DriverSettingsDm.class, PedroDriveDm.class, IntakeDm.class,
                TransportDm.class, ShooterDm.class, FlowerGateDm.class, TagCameraDm.class,
                TargetTrackerDm.class, HiveStateDm.class, ShotWindowDm.class,
                IndicatorLightsDm.class, MatchRecorderDm.class);
        lastGamepadId = gamepad1.getGamepadId();
        try {
            runRecorded();
        } catch (RuntimeException e) {
            // Get the crash into the file before the OpMode dies.
            recorder.event("CRASH " + e);
            recorder.endLoop();
            throw e;
        } finally {
            camera.stop();
            recorder.close();
        }
    }

    private void runRecorded() {
        setStartPose();
        // INIT: sensors and camera live, the D-pad picks the alliance, but nothing moves.
        while (opModeInInit()) {
            readGamepad();
            drive.update();
            camera.update();
            hive.update(camera);
            updateCell();
            updateTracker();
            dashboard.addLine("Camera Test [" + drive.name() + "] ready. D-pad Left/Right: alliance. Press PLAY.");
            dashboard.addLine("Start: " + alliance
                    + " -- robot against the wall, centered on the up HIVE, facing it.");
            updateLights();
            hive.report(dashboard, alliance);
            reportTarget();
            tracker.report(dashboard, drive.pose());
            camera.report(dashboard);
            drive.report(dashboard);
            dashboard.update();
            recordLoop();
        }
        if (isStopRequested()) {
            return;
        }

        tracker.finishLearning();
        recorder.setPhase("RUN");
        running = true;
        driverForwardHeading = drive.heading();

        while (opModeIsActive()) {
            readGamepad();
            // Camera, HIVE and tracker first, so this loop's driving uses this loop's sighting.
            camera.update();
            hive.update(camera);
            updateCell();
            updateTracker();
            updateDriving();
            drive.update();
            updateMechanisms();
            updateLights();
            updateDashboard();
            recordLoop();
        }

        drive.stop();
        intake.stop();
        transport.stop();
        shooter.stop();
        flowerGate.stop();
        lights.stop();
        recorder.setPhase("STOP");
        recorder.endLoop();
    }

    /** Reads the gamepad once, so everything below sees the same thing. */
    private void readGamepad() {
        pad = DriverSettingsDm.ALLOW_BROWSER_GAMEPAD ? dashboard.mergeGamepad(gamepad1) : gamepad1;
        buttons.update();
    }

    /** Alliance (INIT only), the override buttons, and from them the CELL to aim at. */
    private void updateCell() {
        if (!running) {
            Alliance picked = pickBlue.pressed() ? Alliance.BLUE : pickRed.pressed() ? Alliance.RED : alliance;
            if (picked != alliance) {
                alliance = picked;
                override = null;
                setStartPose();
            }
        }
        if (overrideNext.pressed()) {
            override = override == alliance.scoring ? alliance.audience : alliance.scoring;
            recorder.event("target override " + HiveStateDm.shortName(override));
        } else if (overrideOff.pressed() && override != null) {
            override = null;
            recorder.event("target automatic");
        }

        Cell target = override;
        if (target == null) {
            target = hive.up(alliance);
        }
        if (target == null) {
            // Not known yet: whichever of ours is in view, else SCORING.
            target = camera.cluster(alliance.audience) != null && camera.cluster(alliance.scoring) == null
                    ? alliance.audience : alliance.scoring;
        }
        if (target != cell) {
            recorder.event("target " + target);
            cell = target;
        }
    }

    /** The two driver lights, and the same at the top of the Driver Station. */
    private void updateLights() {
        Cell up = hive.up(alliance);
        boolean target = tracker.hasTarget();
        goodShot = shotWindow.good(tracker, drive.pose());

        Color hiveColor = !target ? Color.OFF : cell == alliance.scoring ? Color.ORANGE : Color.AZURE;
        lights.setHive(hiveColor, target && cell != up);

        Color shotColor = !target ? (camera.working() ? Color.RED : Color.WHITE)
                : goodShot ? Color.GREEN : Color.YELLOW;
        lights.setShot(shotColor, target && !camera.working());
        lights.update();

        dashboard.addLine("UP: " + HiveStateDm.shortName(up)
                + (up != null && hive.inferred(alliance) ? " (inferred)" : "")
                + "   AIMING AT: " + (target ? HiveStateDm.shortName(cell) : "nothing")
                + (override != null ? " (OVERRIDE)" : ""));
        dashboard.addLine("SHOT: " + shotWindow.why() + (camera.working() ? "" : "   [CAMERA DOWN]"));
    }

    /** Pedro to the picked alliance's match start. INIT only: the robot isn't moving. */
    private void setStartPose() {
        drive.setMatchStart(alliance == Alliance.BLUE);
        recorder.event("start pose " + alliance);
        tracker.startLearning();   // sightings from the old start pose don't count
    }

    /** Feeds the camera to the tracker, and applies its pose correction, if any, to Pedro. */
    private void updateTracker() {
        tracker.setCell(cell);
        tracker.update(camera, drive.pose(), drive.turnRateDegS());
        if (tracker.correctedPose() != null) {
            drive.setPose(tracker.correctedPose());
        }
    }

    private void updateDriving() {
        if (toggleCentric.pressed()) {
            DriverSettingsDm.FIELD_CENTRIC = !DriverSettingsDm.FIELD_CENTRIC;   // same switch Panels shows
        }
        if (resetForward.pressed()) {
            driverForwardHeading = drive.heading();
        }

        if (lockPosition.down()) {
            drive.lock(lockPosition.pressed());
            cmdForward = 0;
            cmdLeft = 0;
            cmdTurn = 0;
            return;
        }

        double speed = DriverSettingsDm.NORMAL_SPEED;
        if (slowMode.down()) {
            speed = DriverSettingsDm.SLOW_SPEED;
        } else if (turboMode.down()) {
            speed = DriverSettingsDm.TURBO_SPEED;
        }

        if (goToShot.down()) {
            // The tracker drives (its own speed limit, DRIVE_MAX_POWER); no target = stand still.
            double[] powers = tracker.driveToShot(drive.pose(), drive.turnRateDegS());
            cmdForward = powers[0];
            cmdLeft = powers[1];
            cmdTurn = powers[2];
            drive.drive(cmdForward, cmdLeft, cmdTurn);
            return;
        }

        // Pedro's frame: +forward, +left, +turn = counter-clockwise. The gamepad's Y axis is
        // negative when pushed forward, and its X axes are positive to the right, so all
        // three are flipped.
        double forward = -deadzone(pad.left_stick_y);
        double left = -deadzone(pad.left_stick_x);
        double turn = -deadzone(pad.right_stick_x) * DriverSettingsDm.TURN_SCALE;

        if (DriverSettingsDm.FIELD_CENTRIC) {
            // Rotate the stick (which is in the driver's frame) into the robot's frame.
            double angle = drive.heading() - driverForwardHeading;
            double cos = Math.cos(angle);
            double sin = Math.sin(angle);
            double robotForward = forward * cos + left * sin;
            double robotLeft = -forward * sin + left * cos;
            forward = robotForward;
            left = robotLeft;
        }

        cmdForward = forward * speed;
        cmdLeft = left * speed;
        cmdTurn = turn * speed;
        if (aim.down() && tracker.hasTarget()) {
            // The tracker turns; the driver still moves. No target: the right stick turns as usual.
            cmdTurn = tracker.turnToTarget(drive.pose(), drive.turnRateDegS());
        }
        drive.drive(cmdForward, cmdLeft, cmdTurn);
    }

    private void updateMechanisms() {
        // X shoots: flywheel on, and intake + transportLeft switched on if they were off (both
        // stay on afterwards). Done before the toggle is read below, so it counts this loop.
        if (shoot.down()) {
            shooter.setSpinning(true);
            intakeOn.setOn(true);
        }

        intake.setState(intakeOn.isOn() ? IntakeDm.State.INTAKE : IntakeDm.State.OFF);
        // transportLeft carries balls in with the intake; transportRight only feeds the
        // flywheel, while X is held.
        transport.setSides(intakeOn.isOn() ? TransportDm.State.FEED : TransportDm.State.OFF,
                shoot.down() ? TransportDm.State.FEED : TransportDm.State.OFF);

        if (flywheel.pressed() && !shoot.down()) {
            shooter.setSpinning(!shooter.isSpinning());
        }
        // Held X spins the gate whatever the flywheel speed (the driver's choice).
        shooter.setGateTestOpen(shoot.down());
        flowerGate.setRotating(flower.down());

        intake.update();
        transport.update();
        shooter.update();
        flowerGate.update();
    }

    /** What the camera reads of the picked CELL: the whole cluster, then each tag. */
    private void reportTarget() {
        dashboard.section("TARGET: " + cell.sdkName + " (tags " + cell.ids() + ")"
                + (override == null ? ", automatic: our up CELL" : ", OVERRIDE (D-pad Down = automatic)"));
        if (!camera.working()) {
            dashboard.addData("Camera", "NOT WORKING" + (camera.problem().isEmpty() ? "" : ": " + camera.problem()));
        }
        AprilTagClusterDetection cluster = camera.cluster(cell);
        if (cluster == null || cluster.ftcPose == null) {
            dashboard.addData("Cluster", "not in view");
        } else {
            dashboard.addData("Cluster range (in)", round1(cluster.ftcPose.range));
            dashboard.addData("Cluster bearing (deg)", round1(cluster.ftcPose.bearing));
            TagCameraDm.FromRobot robot = TagCameraDm.fromRobot(cluster);
            dashboard.addData("From robot center", round1(robot.rangeIn) + " in on the floor, "
                    + round1(robot.bearingDeg) + " deg, height " + round1(robot.heightIn) + " in");
            dashboard.addData("Cluster found", cluster.percentClusterFound + "%, "
                    + Math.round(TagCameraDm.ageMs(cluster)) + " ms old");
        }
        List<AprilTagSingleDetection> tags = camera.tags(cell);
        if (tags.isEmpty()) {
            dashboard.addData("Tags", "none of " + cell.ids() + " in view");
        }
        for (AprilTagSingleDetection tag : tags) {
            if (tag.ftcPose == null) {
                dashboard.addData("Tag " + tag.id, "seen, no range (size unknown)");
                continue;
            }
            TagCameraDm.FromRobot robot = TagCameraDm.fromRobot(tag);
            dashboard.addData("Tag " + tag.id, round1(tag.ftcPose.range) + " in, "
                    + round1(tag.ftcPose.bearing) + " deg, yaw " + round1(tag.ftcPose.yaw)
                    + ", conf " + Math.round(tag.decisionMargin)
                    + " | robot " + round1(robot.rangeIn) + " in, " + round1(robot.bearingDeg)
                    + " deg, h " + round1(robot.heightIn));
        }
    }

    private void updateDashboard() {
        lights.report(dashboard);
        hive.report(dashboard, alliance);
        reportTarget();
        tracker.report(dashboard, drive.pose());
        camera.report(dashboard);

        dashboard.section("DRIVE: " + drive.name());
        dashboard.addData("Mode", lockPosition.down() ? "LOCKED"
                : goToShot.down() ? (tracker.hasTarget() ? "DRIVING TO SHOT" : "DRIVE TO SHOT: no target")
                : aim.down() ? (tracker.hasTarget() ? "AIMING from " + tracker.aimSource()
                        : "AIM: no target, right stick turns")
                : DriverSettingsDm.FIELD_CENTRIC ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        dashboard.addData("Speed", slowMode.down() ? "SLOW" : turboMode.down() ? "TURBO" : "NORMAL");
        if (DriverSettingsDm.ALLOW_BROWSER_GAMEPAD) {
            dashboard.addData("Browser gamepad", "ON -- turn off for matches");
        }
        drive.report(dashboard);

        intake.report(dashboard);
        transport.report(dashboard);
        shooter.report(dashboard);
        flowerGate.report(dashboard);

        dashboard.update();
    }

    /**
     * One row of the recording: the gamepad, the drive command, every mechanism, and what the
     * camera saw of the picked CELL (target_*). The first tag listed is the lowest id in view.
     */
    private void recordLoop() {
        recorder.put("uptime_ms", SystemClock.uptimeMillis());
        recorder.put("gamepad_id", gamepad1.getGamepadId());
        recorder.put("gamepad_timestamp", gamepad1.timestamp);
        recordGamepad("raw", gamepad1);
        recordGamepad("merged", pad);

        recorder.put("cmd_forward", running ? cmdForward : null);
        recorder.put("cmd_left", running ? cmdLeft : null);
        recorder.put("cmd_turn", running ? cmdTurn : null);
        recorder.put("drive_mode", !running ? null : lockPosition.down() ? "LOCKED"
                : goToShot.down() ? "TO_SHOT" : aim.down() ? "AIM"
                : DriverSettingsDm.FIELD_CENTRIC ? "FIELD" : "ROBOT");
        recorder.put("turn_rate_deg_s", drive.turnRateDegS());
        recorder.put("speed_mode", !running ? null
                : slowMode.down() ? "SLOW" : turboMode.down() ? "TURBO" : "NORMAL");
        drive.record(recorder);
        intake.record(recorder);
        transport.record(recorder);
        shooter.record(recorder);
        flowerGate.record(recorder);
        camera.record(recorder);
        hive.record(recorder);
        lights.record(recorder);
        recorder.put("good_shot", goodShot);
        recorder.put("shot_why", shotWindow.why());
        recorder.put("alliance", alliance.toString());
        recorder.put("target_override", override == null ? "" : HiveStateDm.shortName(override));
        tracker.record(recorder, drive.pose());
        recordTarget();

        int gamepadId = gamepad1.getGamepadId();
        if (gamepadId != lastGamepadId) {
            recorder.event("gamepad1 id " + lastGamepadId + " -> " + gamepadId);
            lastGamepadId = gamepadId;
        }
        if (running) {
            eventIf(intakeOn.pressed(), intakeOn.isOn() ? "intake on" : "intake off");
            eventIf(aim.pressed(), "aim start");
            eventIf(aim.released(), "aim end");
            eventIf(goToShot.pressed(), "drive to shot start");
            eventIf(goToShot.released(), "drive to shot end");
            eventIf(goToShot.down() && tracker.atShot(drive.pose()) && !wasAtShot, "at shot");
            eventIf(flywheel.pressed(), "flywheel toggled");
            eventIf(shoot.pressed(), "shoot start");
            eventIf(shoot.released(), "shoot end");
            eventIf(lockPosition.pressed(), "lock");
            eventIf(lockPosition.released(), "unlock");
            eventIf(resetForward.pressed(), "reset forward");
            eventIf(toggleCentric.pressed(), DriverSettingsDm.FIELD_CENTRIC ? "field-centric" : "robot-centric");
            eventIf(flower.pressed(), "flower gate down");
            eventIf(flower.released(), "flower gate up");
        }
        wasAtShot = goToShot.down() && tracker.atShot(drive.pose());
        recorder.endLoop();
    }

    private void recordTarget() {
        AprilTagClusterDetection cluster = camera.cluster(cell);
        boolean clusterSeen = cluster != null && cluster.ftcPose != null;
        recorder.put("target_cell", cell.toString());
        recorder.put("target_cluster_range", clusterSeen ? cluster.ftcPose.range : null);
        recorder.put("target_cluster_bearing", clusterSeen ? cluster.ftcPose.bearing : null);
        recorder.put("target_cluster_pct", clusterSeen ? cluster.percentClusterFound : null);
        recorder.put("target_cluster_age_ms", clusterSeen ? TagCameraDm.ageMs(cluster) : null);
        TagCameraDm.FromRobot robot = clusterSeen ? TagCameraDm.fromRobot(cluster) : null;
        recorder.put("target_robot_range", robot == null ? null : robot.rangeIn);
        recorder.put("target_robot_bearing", robot == null ? null : robot.bearingDeg);
        recorder.put("target_height", robot == null ? null : robot.heightIn);

        List<AprilTagSingleDetection> tags = camera.tags(cell);
        StringBuilder ids = new StringBuilder();
        for (AprilTagSingleDetection tag : tags) {
            ids.append(tag.id).append(' ');
        }
        AprilTagDetection first = tags.isEmpty() ? null : tags.get(0);
        boolean tagSeen = first != null && first.ftcPose != null;
        recorder.put("target_tags", ids.toString().trim());
        recorder.put("target_tag_id", tags.isEmpty() ? null : tags.get(0).id);
        recorder.put("target_tag_range", tagSeen ? first.ftcPose.range : null);
        recorder.put("target_tag_bearing", tagSeen ? first.ftcPose.bearing : null);
    }

    private void recordGamepad(String prefix, Gamepad g) {
        recorder.put(prefix + "_lx", g == null ? null : g.left_stick_x);
        recorder.put(prefix + "_ly", g == null ? null : g.left_stick_y);
        recorder.put(prefix + "_rx", g == null ? null : g.right_stick_x);
        recorder.put(prefix + "_lt", g == null ? null : g.left_trigger);
        recorder.put(prefix + "_rt", g == null ? null : g.right_trigger);
        recorder.put(prefix + "_buttons", g == null ? null : buttonsDown(g));
    }

    /** The buttons held right now, e.g. "A RB DU". Empty when none are. */
    private static String buttonsDown(Gamepad g) {
        StringBuilder held = new StringBuilder();
        if (g.a) held.append("A ");
        if (g.b) held.append("B ");
        if (g.x) held.append("X ");
        if (g.y) held.append("Y ");
        if (g.left_bumper) held.append("LB ");
        if (g.right_bumper) held.append("RB ");
        if (g.dpad_up) held.append("DU ");
        if (g.dpad_down) held.append("DD ");
        if (g.dpad_left) held.append("DL ");
        if (g.dpad_right) held.append("DR ");
        if (g.left_stick_button) held.append("LS ");
        if (g.right_stick_button) held.append("RS ");
        if (g.back) held.append("BACK ");
        if (g.start) held.append("START ");
        return held.toString().trim();
    }

    private void eventIf(boolean happened, String text) {
        if (happened) {
            recorder.event(text);
        }
    }

    private static double deadzone(double stick) {
        return Math.abs(stick) < DriverSettingsDm.STICK_DEADZONE ? 0.0 : stick;
    }

    private static double round1(double value) {
        return Math.round(value * 10) / 10.0;
    }
}
