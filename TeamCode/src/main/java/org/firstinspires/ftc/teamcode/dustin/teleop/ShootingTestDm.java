package org.firstinspires.ftc.teamcode.dustin.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.dustin.drive.PedroDriveDm;
import org.firstinspires.ftc.teamcode.dustin.lib.BatteryDm;
import org.firstinspires.ftc.teamcode.dustin.lib.ButtonDm;
import org.firstinspires.ftc.teamcode.dustin.lib.CsvLoggerDm;
import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.GuardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.HoodDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.IntakeDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShotDetectorDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShooterDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm.Cell;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TransportDm;
import org.firstinspires.ftc.teamcode.dustin.vision.AimingDm;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotPresetsDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotPresetsDm.Spot;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotWindowDm;
import org.firstinspires.ftc.teamcode.dustin.vision.TargetTrackerDm;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * Shooting test: shoot at our HIVE's up CELL from different spots, launch angles and flywheel
 * speeds, and save what works at three spots -- CLOSE, MEDIUM, FAR -- as shot
 * presets (vision/ShotPresetsDm). AUTO then picks the preset for the robot's distance by itself,
 * to prove the idea before a curve replaces the three steps.
 *
 * Target: as in a match, our alliance's up CELL (vision/HiveStateDm, through AimingDm): the
 * camera decides which CELL is up whenever it sees them, and between sightings the last known
 * state holds. Alliance is picked in INIT (D-pad Left = BLUE, D-pad Right = RED); the tips stay
 * live. Before the first sighting: whichever of our CELLs is in view, else SCORING.
 *
 * Setting a spot: drive there, pick the spot with Options, adjust flywheel (D-pad Left/Right) and
 * hood (D-pad Up/Down) until shots go in, then press all four shoulder buttons. That saves the
 * LAST BALL's shot: the camera's distance and bearing to the CELL at that moment, the flywheel
 * speed measured as the ball touched the wheel (not the target), and the hood position. Saved
 * presets stay on the robot across restarts.
 *
 * Shots are counted from the flywheel's speed dip (subsystems/ShotDetectorDm), not from Square:
 * a press can push nothing, or several balls while held. A shot only counts for a preset (is
 * "eligible") when every sensor was up at that moment: camera sending frames, the CELL in view,
 * the hood driven by its servo. Saving refuses, with three buzzes, if the last shot wasn't
 * eligible or there hasn't been one.
 *
 * The hood is servo-driven (subsystems/HoodDm): D-pad Up/Down moves it ANGLE_STEP_DEG at a time,
 * from PLAY on. The angle shown comes from HoodDm's calibration (a guess until it's measured);
 * the servo position is recorded with every shot too, and is the number to trust. Without the
 * hood servo the angle is just a number to set by hand, as before.
 *
 * GAMEPAD 1 (everything):
 *   left stick        drive (field-centric by default), right stick X  turn
 *   L1 (hold)         lock onto the CELL (camera first, odometry when it's out of view)
 *   left stick click  intake + transportLeft on / off (balls come in and wait)
 * PlayStation names, with the SDK's in brackets:
 *   Square [x] (hold) feed: transportRight into the flywheel (+ intake on). Balls are counted
 *                     from the flywheel's dips, not from presses
 *   right stick click flywheel on / off
 *   D-pad Up / Down   hood angle + / - ANGLE_STEP_DEG (hold to repeat; the first press after
 *                     PLAY moves the hood to HoodDm.START_ANGLE_DEG)
 *   D-pad Right / Left flywheel speed + / - RPM_STEP (25); in INIT: alliance RED / BLUE
 *   Cross [a]         press while the robot faces straight away from the drivers: resets its
 *                     heading (field-centric "up"); from then on the camera fixes x/y only
 *   Options           spot to set: CLOSE -> MEDIUM -> FAR -> CLOSE ...
 *   L1 + R1 + L2 + R2 together   save the last ball's shot as this spot's preset (rumbles once;
 *                     three buzzes = refused, see the LAST line)
 *   Triangle [y]      AUTO on / off: flywheel and hood from the preset nearest the robot's
 *                     distance, applied when the nearest spot changes (D-pad tweaks stick
 *                     until then)
 *   Circle [b] (hold) lock in place
 *   BACK              field-centric / robot-centric (this run; each run starts field-centric,
 *                     "up" = away from this alliance's drivers)
 *   Touchpad (press)  hood reset: servo to HoodDm.RESET_POS and hold, for re-meshing the hood
 *                     gear (gear out, carrier down on its bottom stop, gear back in; see HoodDm)
 *
 * Start (INIT): pick the alliance, then put the robot at its start: against the wall, centered on
 * the HIVE and facing it, so the camera learns where the CELLs are (helps L1 when the tag is
 * briefly out of view).
 *
 * Two files in /sdcard/FIRST/analysis/:
 *   dm_shots_*.csv          one row per ball (SHOT, written when its dip ends: speed at contact,
 *                           dip, recovery time, eligible or why not), per Square press (FEED) and
 *                           per preset save (SAVE_CLOSE...): angle, flywheel, everything the camera
 *                           saw. Save rows also carry the saved shot's values (shot_*).
 * and the presets themselves in /sdcard/FIRST/dustin/shot_presets.txt.
 *   dm_shooting_test_*.csv  every loop: angle, flywheel, intake/transport, camera. No odometry.
 */
@Configurable
@TeleOp(name = "Shooting Test (Dustin)", group = "Dustin")
public class ShootingTestDm extends LinearOpMode {

    public static double START_ANGLE_DEG = 32;   // 45 before the hood gears were re-installed 13 deg off (2026-12-11)
    /** Flywheel target at INIT; D-pad Left/Right changes it from there. */
    public static double START_RPM = 1800;
    public static double ANGLE_STEP_DEG = 1.0;
    public static double RPM_STEP = 25;
    public static double MIN_RPM = 0;
    public static double MAX_RPM = 6000;
    /**
     * true = held Square feeds only while the flywheel is at speed (ShooterDm.feedAllowed()).
     * false = held Square feeds nonstop, as fast as the transport can (2026-12-19: timing the
     * transport2 motor's shot-to-shot cycle). Only this test; TeleOp still waits.
     */
    public static boolean WAIT_FOR_FLYWHEEL = false;

    private PedroDriveDm drive;
    private DashboardDm dashboard;
    private Gamepad pad;
    private IntakeDm intake;
    private TransportDm transport;
    private ShooterDm shooter;
    private HoodDm hood;
    private AimingDm aiming;
    private MatchRecorderDm recorder;
    private GuardDm guard;
    private CsvLoggerDm shots;

    private double angleDeg;
    private double driverForwardHeading;
    /** This run's field-centric switch: starts as DriverSettingsDm.FIELD_CENTRIC, BACK flips it. */
    private boolean fieldCentric = DriverSettingsDm.FIELD_CENTRIC;
    private boolean running;
    private int fed;
    private String lastMark = "none yet";

    private final ShotDetectorDm detector = new ShotDetectorDm();
    /** The last ball through the flywheel, its shot-file row, and why it can't be saved ("" = it can). */
    private ShotDetectorDm.Shot lastShot;
    private Object[] lastShotRow;
    private boolean lastShotWritten;
    private String lastShotProblem = "";

    private final ButtonDm.Group buttons = new ButtonDm.Group();
    private final ButtonDm aim           = buttons.add(() -> pad.left_bumper);
    private final ButtonDm intakeOn      = buttons.toggle(() -> pad.left_stick_button);
    private final ButtonDm feed          = buttons.add(() -> pad.x);
    private final ButtonDm flywheel      = buttons.add(() -> pad.right_stick_button);
    private final ButtonDm angleUp       = buttons.add(() -> pad.dpad_up);
    private final ButtonDm angleDown     = buttons.add(() -> pad.dpad_down);
    private final ButtonDm rpmUp         = buttons.add(() -> pad.dpad_right);
    private final ButtonDm rpmDown       = buttons.add(() -> pad.dpad_left);
    private final ButtonDm savePreset    = buttons.add(() -> pad.left_bumper && pad.right_bumper
            && pad.left_trigger > 0.5 && pad.right_trigger > 0.5);
    private final ButtonDm autoToggle    = buttons.add(() -> pad.y);
    private final ButtonDm nextSpot      = buttons.add(() -> pad.start);   // Options
    private final ButtonDm resetHeading  = buttons.add(() -> pad.a);       // Cross

    private final ShotPresetsDm presets = new ShotPresetsDm();
    private Spot selected = Spot.CLOSE;
    private boolean auto;
    private Spot applied;      // the preset AUTO last applied
    private int saves;
    private final ButtonDm lockPosition  = buttons.add(() -> pad.b);
    private final ButtonDm toggleCentric = buttons.add(() -> pad.back);
    // gamepad1, not pad: the browser gamepad may not have a touchpad
    private final ButtonDm hoodReset     = buttons.add(() -> gamepad1.touchpad);

    /** The shot file's columns: the mark, the settings, then the camera. */
    private static final String[] SHOT_COLUMNS = {
            "t_ms", "result", "angle_deg", "target_rpm", "rpm_avg", "shooter_power", "battery_v",
            "cluster_seen", "cluster_pct", "cluster_age_ms", "cam_range", "cam_bearing",
            "cam_elevation", "cam_yaw", "robot_range", "robot_bearing", "target_height",
            "aim_source", "aim_error_deg", "secs_since_shot",
            "shot_angle_deg", "shot_target_rpm", "shot_rpm_avg", "shot_cam_range", "shot_cam_bearing",
            "shot_robot_range", "shot_robot_bearing", "shot_target_height", "shot_aim_error_deg",
            "hood_pos", "hood_calibrated", "shot_hood_pos",
            "shot_number", "hit_rpm", "dip_rpm", "recovery_ms", "eligible", "not_eligible_why",
            "alliance", "target_cell", "hive_up", "hive_up_inferred", "hive_seen_secs_ago"};

    private final com.qualcomm.robotcore.util.ElapsedTime sinceStart = new com.qualcomm.robotcore.util.ElapsedTime();
    private BatteryDm battery;

    @Override
    public void runOpMode() {
        dashboard = new DashboardDm(telemetry);
        drive = new PedroDriveDm(hardwareMap);
        intake = new IntakeDm(hardwareMap);
        transport = new TransportDm(hardwareMap);
        shooter = new ShooterDm(hardwareMap);
        hood = new HoodDm(hardwareMap);
        aiming = new AimingDm(hardwareMap);
        battery = new BatteryDm(hardwareMap);

        recorder = new MatchRecorderDm("dm_shooting_test", battery);
        recorder.watchSettings(ShootingTestDm.class, ShotPresetsDm.class, HoodDm.class, DriverSettingsDm.class, IntakeDm.class,
                TransportDm.class, ShooterDm.class, TagCameraDm.class, TargetTrackerDm.class,
                ShotWindowDm.class, ShotDetectorDm.class, MatchRecorderDm.class);
        guard = new GuardDm(recorder);
        shots = new CsvLoggerDm("dm_shots", SHOT_COLUMNS);
        LogDm.info("Shooting Test INIT, shots to %s", shots.file());
        hood.setAngle(START_ANGLE_DEG);
        angleDeg = hood.present() ? hood.angleDeg() : START_ANGLE_DEG;
        ShooterDm.TARGET_RPM = START_RPM;
        try {
            runRecorded();
        } catch (RuntimeException e) {
            recorder.event("CRASH " + e);
            recorder.endLoop();
            throw e;
        } finally {
            try {
                aiming.stop();
            } catch (RuntimeException ignored) {
                // the camera closes itself at STOP anyway
            }
            flushShot();
            shots.close();
            recorder.close();
            LogDm.info("Shooting Test ended: fed %d, presets saved %d", fed, saves);
        }
    }

    private void runRecorded() {
        aiming.startInit(drive);
        while (opModeInInit()) {
            readGamepad();
            intakeOn.setOn(false);   // a tap in INIT mustn't start the intake at PLAY
            if (rpmDown.pressed()) {
                aiming.pickAlliance(HiveStateDm.Alliance.BLUE, drive);
            } else if (rpmUp.pressed()) {
                aiming.pickAlliance(HiveStateDm.Alliance.RED, drive);
            }
            adjustSettings(false);
            guard.run("drive", drive::update);
            guard.run("camera", () -> aiming.update(drive));
            guard.run("lights", aiming::updateTestLights);
            dashboard.addLine("Shooting Test: " + aiming.alliance() + " (D-pad Left = BLUE, Right = RED)."
                    + " Robot at that start, against the wall facing the HIVE, still. PLAY.");
            dashboard.addLine("Shot presets: " + presets.loadResult());
            showTop();
            guard.run("shooter", () -> shooter.report(dashboard));
            guard.run("camera", () -> aiming.report(dashboard, drive));
            dashboard.update();
            recordLoop();
        }
        if (isStopRequested()) {
            return;
        }

        aiming.finishInit();
        hood.enable();
        recorder.setPhase("RUN");
        running = true;
        // "Up" = straight away from this alliance's drivers, whichever way the robot faces now.
        driverForwardHeading = DriverSettingsDm.forwardHeading(aiming.alliance() == HiveStateDm.Alliance.BLUE);
        fieldCentric = DriverSettingsDm.FIELD_CENTRIC;

        while (opModeIsActive()) {
            readGamepad();
            adjustSettings(true);
            guard.run("camera", () -> aiming.update(drive));
            guard.run("lights", aiming::updateTestLights);
            guard.run("presets", this::autoApply);
            guard.run("drive", this::updateDriving);
            guard.run("drive", drive::update);
            updateMechanisms();
            guard.run("shots", this::detectShots);
            marks();
            showTop();
            guard.run("shooter", () -> shooter.report(dashboard));
            guard.run("hood", () -> hood.report(dashboard));
            guard.run("intake", () -> intake.report(dashboard));
            guard.run("transport", () -> transport.report(dashboard));
            guard.run("camera", () -> aiming.report(dashboard, drive));
            dashboard.update();
            recordLoop();
        }

        guard.run("drive", drive::stop);
        guard.run("intake", intake::stop);
        guard.run("transport", transport::stop);
        guard.run("shooter", shooter::stop);
        recorder.setPhase("STOP");
        recorder.endLoop();
    }

    private void readGamepad() {
        pad = DriverSettingsDm.ALLOW_BROWSER_GAMEPAD ? dashboard.mergeGamepad(gamepad1) : gamepad1;
        buttons.update();
    }

    /** D-pad: launch angle (what the hood is set to by hand) and flywheel speed (not in INIT: alliance). */
    private void adjustSettings(boolean rpmButtons) {
        if (hoodReset.pressed() && hood.present()) {
            hood.reset();
            angleDeg = hood.angleDeg();
            recorder.event(String.format("hood RESET: servo to %.3f for re-meshing", hood.position()));
        }
        boolean up = angleUp.repeated(HoodDm.HOLD_REPEAT_MS);
        boolean down = !up && angleDown.repeated(HoodDm.HOLD_REPEAT_MS);
        if (up || down) {
            double step = up ? ANGLE_STEP_DEG : -ANGLE_STEP_DEG;
            if (hood.present()) {
                hood.nudge(step);
                angleDeg = hood.angleDeg();
            } else {
                angleDeg += step;
            }
            recorder.event(String.format("angle %.1f (hood servo %.3f%s)", angleDeg, hood.position(),
                    hood.atLimit() ? ", at end stop" : ""));
        }
        if (!rpmButtons) {
            return;
        }
        if (rpmUp.pressed()) {
            ShooterDm.TARGET_RPM = Math.min(MAX_RPM, ShooterDm.TARGET_RPM + RPM_STEP);
            recorder.event(String.format("target rpm %.0f", ShooterDm.TARGET_RPM));
        } else if (rpmDown.pressed()) {
            ShooterDm.TARGET_RPM = Math.max(MIN_RPM, ShooterDm.TARGET_RPM - RPM_STEP);
            recorder.event(String.format("target rpm %.0f", ShooterDm.TARGET_RPM));
        }
    }

    private void updateDriving() {
        // Cross first, before lock or aim can return: it always takes effect.
        if (resetHeading.pressed()) {
            aiming.driverSetHeading(drive, driverForwardHeading);
        }
        if (toggleCentric.pressed()) {
            fieldCentric = !fieldCentric;   // this run only
        }
        if (lockPosition.down()) {
            drive.lock(lockPosition.pressed());
            return;
        }
        double forward = -deadzone(pad.left_stick_y);
        double left = -deadzone(pad.left_stick_x);
        double turn = -deadzone(pad.right_stick_x) * DriverSettingsDm.TURN_SCALE;
        if (fieldCentric) {
            double angle = drive.heading() - driverForwardHeading;
            double cos = Math.cos(angle);
            double sin = Math.sin(angle);
            double robotForward = forward * cos + left * sin;
            left = -forward * sin + left * cos;
            forward = robotForward;
        }
        double speed = DriverSettingsDm.NORMAL_SPEED;
        turn *= speed;
        Double aimTurn = aim.down() ? aiming.turnPower(drive) : null;
        if (aimTurn != null) {
            turn = aimTurn;
        }
        drive.drive(forward * speed, left * speed, turn);
    }

    private void updateMechanisms() {
        if (feed.down()) {
            shooter.setSpinning(true);
            intakeOn.setOn(true);
        }
        if (flywheel.pressed() && !feed.down()) {
            shooter.setSpinning(!shooter.isSpinning());
            recorder.event(shooter.isSpinning() ? "flywheel on" : "flywheel off");
        }
        // Held Square feeds only while the flywheel is at speed, waiting at most
        // ShooterDm.FEED_WAIT_TIMEOUT_MS (ShooterDm.feedAllowed()) -- unless WAIT_FOR_FLYWHEEL
        // is off, then it feeds nonstop. feedAllowed() runs either way to keep its bookkeeping.
        boolean atSpeedFeed = shooter.feedAllowed(feed.down());
        boolean feeding = WAIT_FOR_FLYWHEEL ? atSpeedFeed : feed.down();
        intake.setState(intakeOn.isOn() ? IntakeDm.State.INTAKE : IntakeDm.State.OFF);
        transport.setSides(intakeOn.isOn() ? TransportDm.State.FEED : TransportDm.State.OFF,
                feeding ? TransportDm.State.FEED : TransportDm.State.OFF);
        shooter.setGateTestOpen(feeding);
        guard.run("intake", intake::update);
        guard.run("transport", transport::update);
        guard.run("shooter", shooter::update);
        guard.run("hood", hood::update);
    }

    /**
     * Each ball through the flywheel, from its speed dip. Its SHOT row is taken as the dip is
     * detected (camera, hood, speed at contact) and written when the dip ends (depth, recovery).
     */
    private void detectShots() {
        long now = Math.round(sinceStart.milliseconds());
        ShotDetectorDm.Shot shot = detector.update(now, shooter.isSpinning() && !shooter.hasEncoderFault(),
                ShooterDm.TARGET_RPM, shooter.getRPM(), shooter.getAvgRPM());
        if (shot != null) {
            flushShot();
            lastShot = shot;
            lastShotProblem = notEligibleWhy();
            lastShotRow = shotRow("SHOT", shot, lastShotProblem);
            lastShotWritten = false;
            recorder.event(String.format("SHOT %d: %.0f RPM at contact%s", shot.number, shot.hitRpm,
                    lastShotProblem.isEmpty() ? "" : ", doesn't count: " + lastShotProblem));
        }
        ShotDetectorDm.Shot done = detector.finished();
        if (done != null && done == lastShot && lastShotRow != null) {
            lastShotRow[34] = round(done.dipRpm());
            lastShotRow[35] = done.recoveryMs();
            flushShot();
        }
    }

    private void flushShot() {
        if (lastShotRow != null && !lastShotWritten) {
            shots.writeRow(lastShotRow);
            lastShotWritten = true;
        }
    }

    /** Why a shot right now can't go in a shot chart: "" when every sensor is up. */
    private String notEligibleWhy() {
        List<String> why = new ArrayList<>();
        TagCameraDm camera = aiming.camera();
        AprilTagClusterDetection cluster = camera.cluster(aiming.cell());
        if (!camera.working()) {
            why.add("camera down");
        } else if (cluster == null || cluster.ftcPose == null) {
            why.add("CELL not in view");
        }
        if (!hood.present()) {
            why.add("no hood servo");
        } else if (!hood.started()) {
            why.add("hood not driven yet");
        } else if (hood.atReset()) {
            why.add("hood at reset");
        }
        return String.join(", ", why);
    }

    /** FEED and SAVE rows in the shot file (SHOT rows come from detectShots()). */
    private void marks() {
        if (intakeOn.pressed()) {
            recorder.event(intakeOn.isOn() ? "intake on" : "intake off");
        }
        if (feed.pressed()) {
            fed++;
            shots.writeRow(shotRow("FEED", null, ""));
            recorder.event("FEED " + fed);
        }
        if (nextSpot.pressed()) {
            selected = Spot.values()[(selected.ordinal() + 1) % Spot.values().length];
            recorder.event("spot to set: " + selected);
        }
        if (savePreset.pressed()) {
            savePreset();
        }
        if (autoToggle.pressed()) {
            auto = !auto;
            applied = null;   // apply the nearest at once
            recorder.event(auto ? "AUTO on" : "AUTO off");
        }
    }

    /**
     * The last ball's shot as the selected spot's preset: the camera's distance and bearing then,
     * the flywheel speed measured at contact, the hood position then.
     */
    private void savePreset() {
        if (lastShot == null) {
            refuse("no ball through the flywheel yet");
            return;
        }
        if (!lastShotProblem.isEmpty()) {
            refuse("shot " + lastShot.number + " doesn't count (" + lastShotProblem + ")");
            return;
        }
        Object[] s = lastShotRow;
        presets.save(selected, number(s[14]), number(s[15]), lastShot.hitRpm, number(s[29]), number(s[2]));
        saves++;
        shots.writeRow(shotRow("SAVE_" + selected, null, ""));
        lastMark = "saved " + selected + " from shot " + lastShot.number + ": " + presets.get(selected).text();
        recorder.event(lastMark);
        rumble(1);
    }

    /** AUTO: flywheel and hood from the preset nearest the robot's distance, when that changes. */
    private void autoApply() {
        if (!auto) {
            return;
        }
        Spot spot = presets.choose(aiming.distanceIn(drive));
        if (spot == null || spot == applied) {
            return;
        }
        applied = spot;
        ShotPresetsDm.Preset p = presets.get(spot);
        ShooterDm.TARGET_RPM = p.rpm;
        if (!Double.isNaN(p.hoodPos)) {
            hood.goToPosition(p.hoodPos);
            angleDeg = hood.angleDeg();
        }
        recorder.event(String.format("AUTO -> %s: %.0f RPM, hood %.3f", spot, p.rpm, p.hoodPos));
    }

    private void refuse(String why) {
        lastMark = "NOT SAVED: " + why;
        recorder.event(lastMark);
        rumble(3);
    }

    private static double number(Object value) {
        return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
    }

    private void rumble(int blips) {
        try {
            if (blips == 1) {
                gamepad1.rumble(300);
            } else {
                gamepad1.rumbleBlips(blips);
            }
        } catch (RuntimeException ignored) {
            // a gamepad without rumble
        }
    }

    /**
     * One shot-file row: this moment, then for a SHOT its detector values, or for a SAVE the saved
     * shot's values (shot_*).
     */
    private Object[] shotRow(String result, ShotDetectorDm.Shot shot, String problem) {
        TagCameraDm camera = aiming.camera();
        AprilTagClusterDetection cluster = camera.cluster(aiming.cell());
        boolean seen = cluster != null && cluster.ftcPose != null;
        TagCameraDm.FromRobot robot = seen ? TagCameraDm.fromRobot(cluster) : null;
        boolean isSave = result.startsWith("SAVE");
        Object[] f = isSave ? lastShotRow : null;
        long nowMs = Math.round(sinceStart.milliseconds());
        return new Object[] {
                nowMs, result, round(angleDeg), ShooterDm.TARGET_RPM,
                round(shooter.getAvgRPM()), round(shooter.getPower()), round(battery.getVoltage()),
                seen, seen ? cluster.percentClusterFound : "", seen ? round(TagCameraDm.ageMs(cluster)) : "",
                seen ? round(cluster.ftcPose.range) : "", seen ? round(cluster.ftcPose.bearing) : "",
                seen ? round(cluster.ftcPose.elevation) : "", seen ? round(cluster.ftcPose.yaw) : "",
                robot == null ? "" : round(robot.rangeIn), robot == null ? "" : round(robot.bearingDeg),
                robot == null ? "" : round(robot.heightIn),
                aiming.aimSource(), aiming.hasTarget() ? round(aiming.aimErrorDeg(drive)) : "",
                isSave && lastShot != null ? round((nowMs - lastShot.detectedMs) / 1000.0) : "",
                f == null ? "" : f[2], f == null ? "" : f[3], f == null ? "" : f[4], f == null ? "" : f[10],
                f == null ? "" : f[11], f == null ? "" : f[14], f == null ? "" : f[15], f == null ? "" : f[16],
                f == null ? "" : f[18],
                round3(hood.position()), HoodDm.CALIBRATED, f == null ? "" : f[29],
                shot != null ? shot.number : f == null ? "" : f[32],
                shot != null ? round(shot.hitRpm) : f == null ? "" : f[33],
                f == null ? "" : f[34], f == null ? "" : f[35],
                shot != null ? problem.isEmpty() : f == null ? "" : f[36],
                shot != null ? problem : f == null ? "" : f[37],
                aiming.alliance().toString(), aiming.cell().toString(), HiveStateDm.shortName(aiming.upCell()),
                aiming.upCell() != null && aiming.upInferred(),
                Double.isInfinite(aiming.upSeenSecAgo()) ? "" : round(aiming.upSeenSecAgo())};
    }

    /** The lines the drivers need, at the top of the Driver Station. */
    private void showTop() {
        dashboard.addLine(hood.present() && hood.atReset()
                ? String.format("HOOD RESET: servo holding %.3f. Gear out, carrier down on its bottom stop,"
                        + " gear back in with the marks lined up. D-pad Up/Down to carry on.", hood.position())
                : hood.present()
                ? String.format("HOOD  %.1f deg%s, servo %.3f%s%s   (D-pad Up/Down)", angleDeg,
                        HoodDm.CALIBRATED ? "" : " (uncalibrated)", hood.position(),
                        hood.atLimit() ? " END STOP" : "", running && !hood.settled() ? " moving" : "")
                : String.format("ANGLE  %.1f deg   (no hood servo: set the hood by hand to match)", angleDeg));
        dashboard.addLine(String.format("FLYWHEEL  %s  %.0f target / %.0f actual RPM, power %.0f%%  %s  (D-pad L/R, RS click)",
                shooter.isSpinning() ? "ON" : "OFF", ShooterDm.TARGET_RPM, shooter.getAvgRPM(),
                shooter.getPower() * 100, shooter.isPowerMaxed() ? "POWER MAXED"
                        : shooter.atSpeed() ? String.format("READY (+/-%.0f)", ShooterDm.RPM_TOLERANCE) : "not ready"));
        dashboard.addLine(targetLine());
        AprilTagClusterDetection cluster = aiming.camera().cluster(aiming.cell());
        if (!aiming.camera().working()) {
            String problem = aiming.camera().problem();
            dashboard.addLine("CAMERA DOWN" + (problem.isEmpty() ? "" : " (" + problem + ")")
                    + ": shots don't count. STOP, then INIT again; check the camera's USB cable.");
        } else if (cluster == null || cluster.ftcPose == null) {
            dashboard.addLine("CAMERA  " + HiveStateDm.shortName(aiming.cell()) + " not in view: shots don't count");
        } else {
            TagCameraDm.FromRobot robot = TagCameraDm.fromRobot(cluster);
            dashboard.addLine(String.format("CAMERA  %.1f in, bearing %.1f deg, height %.1f in (%d%% of tags)",
                    robot.rangeIn, robot.bearingDeg, robot.heightIn, cluster.percentClusterFound));
        }
        dashboard.addLine("AIM  " + (aim.down() ? "LOCKED from " + aiming.aimSource() : "hold L1 to lock"));
        dashboard.addLine(lastShot == null
                ? String.format("BALLS  none through yet  (Square presses: %d)", fed)
                : String.format("BALLS  %d  (Square presses: %d)   last: #%d at %.0f RPM, dip %s, %s", detector.count(),
                        fed, lastShot.number, lastShot.hitRpm,
                        lastShot.done() ? String.format("%.0f", lastShot.dipRpm()) : "...",
                        lastShotProblem.isEmpty() ? "COUNTS" : "doesn't count: " + lastShotProblem));
        dashboard.addLine(String.format("SET SPOT  %s  (Options = next; L1+R1+L2+R2 = save)   AUTO %s%s", selected,
                auto ? "ON" : "off (Triangle)", auto ? (applied == null ? ", no preset near yet" : ", using " + applied) : ""));
        for (Spot spot : Spot.values()) {
            dashboard.addLine((spot == selected ? "> " : "  ") + spot + ": " + presets.get(spot).text());
        }
        dashboard.addLine("LAST  " + lastMark);
    }

    /** Which CELL is up and how sure, and which one we're aiming at. */
    private String targetLine() {
        Cell up = aiming.upCell();
        double ago = aiming.upSeenSecAgo();
        String sure = up == null ? "not seen yet"
                : ago < 0.5 ? (aiming.upInferred() ? "inferred, in view" : "in view")
                : String.format("seen %.0f s ago%s", ago, aiming.upInferred() ? ", inferred" : "");
        return String.format("TARGET  %s %s   (up: %s, %s)", aiming.alliance(), HiveStateDm.shortName(aiming.cell()),
                HiveStateDm.shortName(up), sure);
    }

    private void recordLoop() {
        recorder.put("angle_deg", angleDeg);
        guard.run("hood", () -> hood.record(recorder));
        recorder.put("buttons", buttonsDown(gamepad1));
        recorder.put("gamepad_id", gamepad1.getGamepadId());
        recorder.put("aim_held", running && aim.down());
        recorder.put("feeding", running && feed.down());
        recorder.put("fed", fed);
        recorder.put("shots_detected", detector.count());
        recorder.put("shot_in_dip", detector.inDip() != null);
        recorder.put("spot_selected", selected.toString());
        recorder.put("auto", auto);
        recorder.put("auto_spot", applied == null ? "" : applied.toString());
        recorder.put("presets_saved", saves);
        guard.run("shooter", () -> shooter.record(recorder));
        guard.run("intake", () -> intake.record(recorder));
        guard.run("transport", () -> transport.record(recorder));
        guard.run("camera", () -> aiming.recordCamera(recorder, drive));
        recorder.endLoop();
    }

    private static String buttonsDown(Gamepad g) {
        StringBuilder held = new StringBuilder();
        if (g.a) held.append("A ");
        if (g.b) held.append("B ");
        if (g.x) held.append("X ");
        if (g.y) held.append("Y ");
        if (g.left_bumper) held.append("LB ");
        if (g.right_bumper) held.append("RB ");
        if (g.left_trigger > 0.5) held.append("LT ");
        if (g.right_trigger > 0.5) held.append("RT ");
        if (g.dpad_up) held.append("DU ");
        if (g.dpad_down) held.append("DD ");
        if (g.dpad_left) held.append("DL ");
        if (g.dpad_right) held.append("DR ");
        if (g.left_stick_button) held.append("LS ");
        if (g.right_stick_button) held.append("RS ");
        if (g.back) held.append("BACK ");
        if (g.touchpad) held.append("TOUCHPAD ");
        return held.toString().trim();
    }

    private static double deadzone(double stick) {
        return Math.abs(stick) < DriverSettingsDm.STICK_DEADZONE ? 0.0 : stick;
    }

    private static double round3(double value) {
        return Math.round(value * 1000) / 1000.0;
    }

    private static double round(double value) {
        return Double.isNaN(value) || Double.isInfinite(value) ? value : Math.round(value * 100) / 100.0;
    }
}
