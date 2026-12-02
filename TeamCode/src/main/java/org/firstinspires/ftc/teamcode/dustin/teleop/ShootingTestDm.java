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
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShooterDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm.Cell;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TransportDm;
import org.firstinspires.ftc.teamcode.dustin.vision.AimingDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotPresetsDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotPresetsDm.Spot;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotWindowDm;
import org.firstinspires.ftc.teamcode.dustin.vision.TargetTrackerDm;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/**
 * Shooting test: shoot at the RED SCORING CELL (tags 30-33) from different spots, launch angles
 * and flywheel speeds, and save what works at three spots -- CLOSE, MEDIUM, FAR -- as shot
 * presets (vision/ShotPresetsDm). AUTO then picks the preset for the robot's distance by itself,
 * to prove the idea before a curve replaces the three steps.
 *
 * Setting a spot: drive there, pick the spot with A, adjust flywheel (D-pad Left/Right) and hood
 * (D-pad Up/Down) until shots go in, then press all four shoulder buttons. That saves the camera's
 * distance and bearing to the CELL (it refuses, with three buzzes, if the CELL isn't in view)
 * with the RPM and hood position. Saved presets stay on the robot across restarts.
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
 *   Square [x] (hold) feed: transportRight into the flywheel (+ intake on). Each press is a shot
 *   right stick click flywheel on / off
 *   D-pad Up / Down   hood angle + / - ANGLE_STEP_DEG (hold to repeat; the first press after
 *                     PLAY moves the hood to HoodDm.START_ANGLE_DEG)
 *   D-pad Right / Left flywheel speed + / - RPM_STEP (25)
 *   Cross [a]         spot to set: CLOSE -> MEDIUM -> FAR -> CLOSE ...
 *   L1 + R1 + L2 + R2 together   save this spot's preset (the gamepad rumbles)
 *   Triangle [y]      AUTO on / off: flywheel and hood from the preset nearest the robot's
 *                     distance, applied when the nearest spot changes (D-pad tweaks stick
 *                     until then)
 *   Circle [b] (hold) lock in place
 *   BACK              field-centric / robot-centric
 *   Touchpad (press)  hood reset: servo to HoodDm.RESET_POS and hold, for re-meshing the hood
 *                     gear (gear out, carrier down on its bottom stop, gear back in; see HoodDm)
 *
 * Start (INIT): robot at the red start, against the wall, centered on the HIVE and facing it, so
 * the camera learns where the CELL is (helps L1 when the tag is briefly out of view).
 *
 * Two files in /sdcard/FIRST/analysis/:
 *   dm_shots_*.csv          one row per FEED (X press) and per preset save (SAVE_CLOSE...):
 *                           angle, flywheel target and actual RPM, and everything the camera saw.
 *                           Save rows also carry the values from the last FEED (feed_*).
 * and the presets themselves in /sdcard/FIRST/dustin/shot_presets.txt.
 *   dm_shooting_test_*.csv  every loop: angle, flywheel, intake/transport, camera. No odometry.
 */
@Configurable
@TeleOp(name = "Shooting Test (Dustin)", group = "Dustin")
public class ShootingTestDm extends LinearOpMode {

    public static double START_ANGLE_DEG = 45;
    /** Flywheel target at INIT; D-pad Left/Right changes it from there. */
    public static double START_RPM = 1800;
    public static double ANGLE_STEP_DEG = 1.0;
    public static double RPM_STEP = 25;
    public static double MIN_RPM = 0;
    public static double MAX_RPM = 6000;

    private static final Cell TARGET = Cell.RED_SCORING;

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
    private boolean running;
    private int fed;
    private String lastMark = "none yet";
    /** Values at the last FEED (X press), for the MADE / MISS row that follows. */
    private Object[] atFeed;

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
    private final ButtonDm nextSpot      = buttons.add(() -> pad.a);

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
            "aim_source", "aim_error_deg", "secs_since_feed",
            "feed_angle_deg", "feed_target_rpm", "feed_rpm_avg", "feed_cam_range", "feed_cam_bearing",
            "feed_robot_range", "feed_robot_bearing", "feed_target_height", "feed_aim_error_deg",
            "hood_pos", "hood_calibrated", "feed_hood_pos"};

    private long feedNanos;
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
        aiming.setFixedTarget(TARGET);
        battery = new BatteryDm(hardwareMap);

        recorder = new MatchRecorderDm("dm_shooting_test", battery);
        recorder.watchSettings(ShootingTestDm.class, ShotPresetsDm.class, HoodDm.class, DriverSettingsDm.class, IntakeDm.class,
                TransportDm.class, ShooterDm.class, TagCameraDm.class, TargetTrackerDm.class,
                ShotWindowDm.class, MatchRecorderDm.class);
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
            adjustSettings();
            guard.run("drive", drive::update);
            guard.run("camera", () -> aiming.update(drive));
            dashboard.addLine("Shooting Test: target RED SCORING (tags 30-33). Robot at the red start, still. PLAY.");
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
        driverForwardHeading = drive.heading();

        while (opModeIsActive()) {
            readGamepad();
            adjustSettings();
            guard.run("camera", () -> aiming.update(drive));
            guard.run("presets", this::autoApply);
            guard.run("drive", this::updateDriving);
            guard.run("drive", drive::update);
            updateMechanisms();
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

    /** D-pad: launch angle (what the hood is set to by hand) and flywheel speed. */
    private void adjustSettings() {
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
        if (rpmUp.pressed()) {
            ShooterDm.TARGET_RPM = Math.min(MAX_RPM, ShooterDm.TARGET_RPM + RPM_STEP);
            recorder.event(String.format("target rpm %.0f", ShooterDm.TARGET_RPM));
        } else if (rpmDown.pressed()) {
            ShooterDm.TARGET_RPM = Math.max(MIN_RPM, ShooterDm.TARGET_RPM - RPM_STEP);
            recorder.event(String.format("target rpm %.0f", ShooterDm.TARGET_RPM));
        }
    }

    private void updateDriving() {
        if (toggleCentric.pressed()) {
            DriverSettingsDm.FIELD_CENTRIC = !DriverSettingsDm.FIELD_CENTRIC;
        }
        if (lockPosition.down()) {
            drive.lock(lockPosition.pressed());
            return;
        }
        double forward = -deadzone(pad.left_stick_y);
        double left = -deadzone(pad.left_stick_x);
        double turn = -deadzone(pad.right_stick_x) * DriverSettingsDm.TURN_SCALE;
        if (DriverSettingsDm.FIELD_CENTRIC) {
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
        intake.setState(intakeOn.isOn() ? IntakeDm.State.INTAKE : IntakeDm.State.OFF);
        transport.setSides(intakeOn.isOn() ? TransportDm.State.FEED : TransportDm.State.OFF,
                feed.down() ? TransportDm.State.FEED : TransportDm.State.OFF);
        shooter.setGateTestOpen(feed.down());
        guard.run("intake", intake::update);
        guard.run("transport", transport::update);
        guard.run("shooter", shooter::update);
        guard.run("hood", hood::update);
    }

    /** FEED, MADE and MISS rows in the shot file. */
    private void marks() {
        if (intakeOn.pressed()) {
            recorder.event(intakeOn.isOn() ? "intake on" : "intake off");
        }
        if (feed.pressed()) {
            fed++;
            feedNanos = System.nanoTime();
            Object[] row = shotRow("FEED");
            atFeed = row;
            shots.writeRow(row);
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

    /** The selected spot's preset from this moment: camera distance and bearing, RPM, hood. */
    private void savePreset() {
        AprilTagClusterDetection cluster = aiming.camera().cluster(TARGET);
        TagCameraDm.FromRobot robot = cluster != null && cluster.ftcPose != null ? TagCameraDm.fromRobot(cluster) : null;
        if (robot == null) {
            lastMark = "NOT SAVED: the CELL isn't in view (the camera sets the distance)";
            recorder.event(lastMark);
            rumble(3);
            return;
        }
        double hoodPos = hood.started() ? hood.position() : Double.NaN;
        presets.save(selected, robot.rangeIn, robot.bearingDeg, ShooterDm.TARGET_RPM, hoodPos,
                hood.started() ? hood.angleDeg() : Double.NaN);
        saves++;
        Object[] row = shotRow("SAVE_" + selected);
        shots.writeRow(row);
        lastMark = "saved " + selected + ": " + presets.get(selected).text();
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

    /** One shot-file row: this moment, plus the last FEED's values for a MADE / MISS. */
    private Object[] shotRow(String result) {
        TagCameraDm camera = aiming.camera();
        AprilTagClusterDetection cluster = camera.cluster(TARGET);
        boolean seen = cluster != null && cluster.ftcPose != null;
        TagCameraDm.FromRobot robot = seen ? TagCameraDm.fromRobot(cluster) : null;
        boolean isMark = !result.equals("FEED");   // a SAVE row also carries the last FEED's values
        Object[] f = isMark && atFeed != null ? atFeed : null;
        return new Object[] {
                Math.round(sinceStart.milliseconds()), result, round(angleDeg), ShooterDm.TARGET_RPM,
                round(shooter.getAvgRPM()), round(shooter.getPower()), round(battery.getVoltage()),
                seen, seen ? cluster.percentClusterFound : "", seen ? round(TagCameraDm.ageMs(cluster)) : "",
                seen ? round(cluster.ftcPose.range) : "", seen ? round(cluster.ftcPose.bearing) : "",
                seen ? round(cluster.ftcPose.elevation) : "", seen ? round(cluster.ftcPose.yaw) : "",
                robot == null ? "" : round(robot.rangeIn), robot == null ? "" : round(robot.bearingDeg),
                robot == null ? "" : round(robot.heightIn),
                aiming.aimSource(), aiming.hasTarget() ? round(aiming.aimErrorDeg(drive)) : "",
                isMark && feedNanos != 0 ? round((System.nanoTime() - feedNanos) / 1e9) : "",
                f == null ? "" : f[2], f == null ? "" : f[3], f == null ? "" : f[4], f == null ? "" : f[10],
                f == null ? "" : f[11], f == null ? "" : f[14], f == null ? "" : f[15], f == null ? "" : f[16],
                f == null ? "" : f[18],
                round3(hood.position()), HoodDm.CALIBRATED, f == null ? "" : f[29]};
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
        AprilTagClusterDetection cluster = aiming.camera().cluster(TARGET);
        if (cluster == null || cluster.ftcPose == null) {
            dashboard.addLine("CAMERA  RED SCORING not in view" + (aiming.camera().working() ? "" : " [CAMERA DOWN]"));
        } else {
            TagCameraDm.FromRobot robot = TagCameraDm.fromRobot(cluster);
            dashboard.addLine(String.format("CAMERA  %.1f in, bearing %.1f deg, height %.1f in (%d%% of tags)",
                    robot.rangeIn, robot.bearingDeg, robot.heightIn, cluster.percentClusterFound));
        }
        dashboard.addLine("AIM  " + (aim.down() ? "LOCKED from " + aiming.aimSource() : "hold L1 to lock"));
        dashboard.addLine(String.format("SHOTS  fed %d", fed));
        dashboard.addLine(String.format("SET SPOT  %s  (Cross = next; L1+R1+L2+R2 = save)   AUTO %s%s", selected,
                auto ? "ON" : "off (Triangle)", auto ? (applied == null ? ", no preset near yet" : ", using " + applied) : ""));
        for (Spot spot : Spot.values()) {
            dashboard.addLine((spot == selected ? "> " : "  ") + spot + ": " + presets.get(spot).text());
        }
        dashboard.addLine("LAST  " + lastMark);
    }

    private void recordLoop() {
        recorder.put("angle_deg", angleDeg);
        guard.run("hood", () -> hood.record(recorder));
        recorder.put("buttons", buttonsDown(gamepad1));
        recorder.put("gamepad_id", gamepad1.getGamepadId());
        recorder.put("aim_held", running && aim.down());
        recorder.put("feeding", running && feed.down());
        recorder.put("fed", fed);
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
