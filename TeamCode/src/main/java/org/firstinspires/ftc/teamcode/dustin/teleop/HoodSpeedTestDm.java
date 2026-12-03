package org.firstinspires.ftc.teamcode.dustin.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.dustin.lib.BatteryDm;
import org.firstinspires.ftc.teamcode.dustin.lib.ButtonDm;
import org.firstinspires.ftc.teamcode.dustin.lib.CsvLoggerDm;
import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.GuardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.HoodDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShooterDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotPresetsDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotPresetsDm.Spot;

/**
 * Hood speed test: how fast the hood (and the flywheel) can change from one shot to another.
 * No driving, no camera, no balls: the robot sits still. Two things to do with it:
 *
 * 1. SWING, for a video: Cross sends the hood straight from one end stop to the other
 *    (HoodDm.MIN_POS <-> MAX_POS), the biggest move it can make. R1 does it by itself every
 *    SWING_PERIOD_MS, so both hands are free to hold the camera.
 *
 * 2. PRESETS, to time a change of shooting spot: Square / Triangle / Circle jump to the CLOSE /
 *    MEDIUM / FAR preset (hood position and flywheel RPM together, flywheel switched on). L1
 *    steps through them by itself every PRESET_PERIOD_MS (CLOSE, MEDIUM, FAR, MEDIUM, CLOSE ...).
 *    The presets are the ones saved in the Shooting Test (/sdcard/FIRST/dustin/shot_presets.txt);
 *    a spot never saved there uses the FALLBACK_ numbers below (the first-night values).
 *
 * What is timed. The flywheel is: from the press to its averaged speed within READY_RPM of the
 * new target, and to ShooterDm.atSpeed() (within ShooterDm.RPM_TOLERANCE, what firing waits
 * for). The hood is NOT: its servo reports no position, so the only hood time shown is HoodDm's
 * guess (SETTLE_MS + SETTLE_MS_PER_DEG). To measure the hood, film it: the screen's "since press"
 * clock is in the video, or count frames from the press to the hood stopping (slow motion helps).
 * That measured time is what HoodDm.SETTLE_MS should be set from.
 *
 * GAMEPAD 1 (PlayStation names, the SDK's in brackets):
 *   Cross [a]          hood to the other end stop (the first press goes to the top, MAX_POS)
 *   R1                 auto-swing on / off (end to end every SWING_PERIOD_MS)
 *   Square [x]         CLOSE preset
 *   Triangle [y]       MEDIUM preset
 *   Circle [b]         FAR preset
 *   L1                 auto-cycle presets on / off (every PRESET_PERIOD_MS)
 *   right stick click  flywheel on / off
 *   Touchpad (press)   hood reset: servo to HoodDm.RESET_POS and hold, for re-meshing the hood
 *                      gear (see HoodDm). Stops auto-swing and auto-cycle.
 * Turning one auto mode on turns the other off.
 *
 * Files in /sdcard/FIRST/analysis/: dm_hood_speed_*.csv, one row per change (what moved where,
 * the flywheel times, written once the flywheel is ready or the next change comes), and
 * dm_hood_speed_test_*.csv, every loop (hood, shooter, buttons).
 */
@Configurable
@TeleOp(name = "Hood Speed Test (Dustin)", group = "Dustin")
public class HoodSpeedTestDm extends LinearOpMode {

    /** Auto-swing: time between end-to-end moves, ms. Long enough for the hood to arrive and pause. */
    public static double SWING_PERIOD_MS = 1500;
    /** Auto-cycle: time between preset changes, ms. Long enough for the flywheel to settle. */
    public static double PRESET_PERIOD_MS = 4000;
    /** "Ready" for this test: averaged flywheel speed within this many RPM of the target. */
    public static double READY_RPM = 50;
    /** Give up timing a change after this long, ms (the row is written with blanks). */
    public static double TIMEOUT_MS = 8000;

    // Used for a spot not saved in the Shooting Test yet: the 2026-12-01 first-night numbers.
    public static double FALLBACK_CLOSE_RPM = 2100, FALLBACK_CLOSE_HOOD = 0.775;
    public static double FALLBACK_MEDIUM_RPM = 2190, FALLBACK_MEDIUM_HOOD = 0.765;
    public static double FALLBACK_FAR_RPM = 2270, FALLBACK_FAR_HOOD = 0.758;

    private static final Spot[] CYCLE = {Spot.CLOSE, Spot.MEDIUM, Spot.FAR, Spot.MEDIUM};

    private DashboardDm dashboard;
    private ShooterDm shooter;
    private HoodDm hood;
    private MatchRecorderDm recorder;
    private GuardDm guard;
    private BatteryDm battery;
    private final long startNanos = System.nanoTime();
    private CsvLoggerDm changes;
    private final ShotPresetsDm presets = new ShotPresetsDm();

    private boolean hoodAtTop;          // where the last swing sent it
    private boolean autoSwing, autoCycle;
    private long nextAutoNanos;
    private int cycleIndex;
    private Spot spot;                  // the preset last chosen, null = none (swinging)
    private int changeCount;

    /** The change being timed. */
    private String changeWhat = "none yet";
    private long changeNanos;
    private double fromRpm, toRpm, fromHood, toHood, startAvgRpm;
    private double readyMs = Double.NaN, atSpeedMs = Double.NaN, hoodGuessMs = Double.NaN;
    private boolean timing, rowWritten = true;
    private String lastResult = "";

    private final ButtonDm.Group buttons = new ButtonDm.Group();
    private final ButtonDm swing      = buttons.add(() -> gamepad1.a);
    private final ButtonDm swingAuto  = buttons.add(() -> gamepad1.right_bumper);
    private final ButtonDm close      = buttons.add(() -> gamepad1.x);
    private final ButtonDm medium     = buttons.add(() -> gamepad1.y);
    private final ButtonDm far        = buttons.add(() -> gamepad1.b);
    private final ButtonDm cycleAuto  = buttons.add(() -> gamepad1.left_bumper);
    private final ButtonDm flywheel   = buttons.add(() -> gamepad1.right_stick_button);
    private final ButtonDm hoodReset  = buttons.add(() -> gamepad1.touchpad);

    @Override
    public void runOpMode() {
        dashboard = new DashboardDm(telemetry);
        shooter = new ShooterDm(hardwareMap);
        hood = new HoodDm(hardwareMap);
        battery = new BatteryDm(hardwareMap);
        recorder = new MatchRecorderDm("dm_hood_speed_test", battery);
        recorder.watchSettings(HoodSpeedTestDm.class, HoodDm.class, ShooterDm.class, ShotPresetsDm.class,
                MatchRecorderDm.class);
        guard = new GuardDm(recorder);
        changes = new CsvLoggerDm("dm_hood_speed", "t_ms", "change", "from_rpm", "to_rpm", "start_rpm_avg",
                "from_hood", "to_hood", "hood_guess_ms", "ready_ms", "at_speed_ms", "battery_v");
        LogDm.info("Hood Speed Test INIT, changes to %s", changes.file());
        try {
            while (opModeInInit()) {
                buttons.update();
                dashboard.addLine("Hood Speed Test: robot still, nothing moves until a button after PLAY.");
                dashboard.addLine("Shot presets: " + presets.loadResult());
                showPresets();
                showHelp();
                dashboard.update();
                recordLoop();
            }
            if (isStopRequested()) {
                return;
            }
            hood.enable();
            recorder.setPhase("RUN");
            while (opModeIsActive()) {
                buttons.update();
                handleButtons();
                runAuto();
                guard.run("hood", hood::update);
                guard.run("shooter", shooter::update);
                timeChange();
                show();
                recordLoop();
            }
            guard.run("shooter", shooter::stop);
            recorder.setPhase("STOP");
            recorder.endLoop();
        } finally {
            finishRow();
            changes.close();
            recorder.close();
            LogDm.info("Hood Speed Test ended: %d changes", changeCount);
        }
    }

    private void handleButtons() {
        if (hoodReset.pressed() && hood.present()) {
            autoSwing = autoCycle = false;
            hood.reset();
            spot = null;
            recorder.event(String.format("hood RESET: servo to %.3f for re-meshing", hood.position()));
            return;
        }
        if (swingAuto.pressed()) {
            autoSwing = !autoSwing;
            autoCycle = false;
            nextAutoNanos = System.nanoTime();   // first move now
            recorder.event("auto-swing " + (autoSwing ? "on" : "off"));
        }
        if (cycleAuto.pressed()) {
            autoCycle = !autoCycle;
            autoSwing = false;
            cycleIndex = 0;
            nextAutoNanos = System.nanoTime();
            recorder.event("auto-cycle " + (autoCycle ? "on" : "off"));
        }
        if (swing.pressed()) {
            swingHood();
        } else if (close.pressed()) {
            goTo(Spot.CLOSE);
        } else if (medium.pressed()) {
            goTo(Spot.MEDIUM);
        } else if (far.pressed()) {
            goTo(Spot.FAR);
        }
        if (flywheel.pressed()) {
            shooter.setSpinning(!shooter.isSpinning());
            recorder.event(shooter.isSpinning() ? "flywheel on" : "flywheel off");
        }
    }

    private void runAuto() {
        if (!(autoSwing || autoCycle) || System.nanoTime() < nextAutoNanos) {
            return;
        }
        if (autoSwing) {
            swingHood();
            nextAutoNanos = System.nanoTime() + (long) (SWING_PERIOD_MS * 1e6);
        } else {
            goTo(CYCLE[cycleIndex]);
            cycleIndex = (cycleIndex + 1) % CYCLE.length;
            nextAutoNanos = System.nanoTime() + (long) (PRESET_PERIOD_MS * 1e6);
        }
    }

    /** Hood to the other end stop. The flywheel is left as it is. */
    private void swingHood() {
        boolean toTop = !hood.started() || hood.atReset() || !hoodAtTop;
        double target = toTop ? Math.max(HoodDm.MIN_POS, HoodDm.MAX_POS) : Math.min(HoodDm.MIN_POS, HoodDm.MAX_POS);
        startChange(toTop ? "SWING_UP" : "SWING_DOWN", ShooterDm.TARGET_RPM, target);
        hoodAtTop = toTop;
        spot = null;
    }

    /** Hood and flywheel to a preset, flywheel on. */
    private void goTo(Spot to) {
        double rpm = rpmFor(to);
        double hoodPos = hoodFor(to);
        startChange((spot == null ? "?" : spot.name()) + "->" + to, rpm, hoodPos);
        spot = to;
        hoodAtTop = !Double.isNaN(hoodPos) && hoodPos >= (HoodDm.MIN_POS + HoodDm.MAX_POS) / 2;
    }

    private void startChange(String what, double rpm, double hoodPos) {
        finishRow();   // the previous change, if it never got there
        changeCount++;
        changeWhat = what;
        changeNanos = System.nanoTime();
        fromRpm = shooter.isSpinning() ? ShooterDm.TARGET_RPM : 0;
        fromHood = hood.started() ? hood.position() : Double.NaN;
        startAvgRpm = shooter.getAvgRPM();
        boolean presetChange = !what.startsWith("SWING");
        if (presetChange) {
            ShooterDm.TARGET_RPM = rpm;
            shooter.setSpinning(true);
        }
        toRpm = shooter.isSpinning() ? ShooterDm.TARGET_RPM : 0;
        if (!Double.isNaN(hoodPos)) {
            hood.goToPosition(hoodPos);
        }
        toHood = hood.started() ? hood.position() : Double.NaN;
        hoodGuessMs = Double.isNaN(fromHood) || Double.isNaN(toHood) ? Double.NaN
                : HoodDm.SETTLE_MS + HoodDm.SETTLE_MS_PER_DEG * Math.abs(HoodDm.angleFor(toHood) - HoodDm.angleFor(fromHood));
        readyMs = atSpeedMs = Double.NaN;
        timing = shooter.isSpinning();   // only the flywheel can be timed
        rowWritten = false;
        recorder.event(String.format("CHANGE %d %s: hood %.3f -> %.3f, rpm %.0f -> %.0f", changeCount, what,
                fromHood, toHood, fromRpm, toRpm));
        if (!timing) {
            finishRow();   // a swing with the flywheel off: nothing to wait for
        }
    }

    /** Watches the flywheel after a change; writes the row once it's at speed or gives up. */
    private void timeChange() {
        if (!timing) {
            return;
        }
        double ms = sinceChangeMs();
        if (Double.isNaN(readyMs) && Math.abs(shooter.getAvgRPM() - ShooterDm.TARGET_RPM) < READY_RPM) {
            readyMs = ms;
        }
        if (Double.isNaN(atSpeedMs) && shooter.atSpeed()) {
            atSpeedMs = ms;
        }
        if ((!Double.isNaN(readyMs) && !Double.isNaN(atSpeedMs)) || ms > TIMEOUT_MS || !shooter.isSpinning()) {
            finishRow();
        }
    }

    private void finishRow() {
        timing = false;
        if (rowWritten) {
            return;
        }
        rowWritten = true;
        lastResult = String.format("%s: flywheel %s ready (within %.0f), %s at speed; hood guess %s",
                changeWhat, ms(readyMs), READY_RPM, ms(atSpeedMs), ms(hoodGuessMs));
        changes.writeRow(Math.round((System.nanoTime() - startNanos) / 1e6), changeWhat, fromRpm, toRpm, Math.round(startAvgRpm),
                round3(fromHood), round3(toHood), nanToBlank(hoodGuessMs), nanToBlank(readyMs),
                nanToBlank(atSpeedMs), Math.round(battery.getVoltage() * 100) / 100.0);
        recorder.event("RESULT " + lastResult);
    }

    private double sinceChangeMs() {
        return (System.nanoTime() - changeNanos) / 1e6;
    }

    private double rpmFor(Spot s) {
        ShotPresetsDm.Preset p = presets.get(s);
        if (p.set) {
            return p.rpm;
        }
        return s == Spot.CLOSE ? FALLBACK_CLOSE_RPM : s == Spot.MEDIUM ? FALLBACK_MEDIUM_RPM : FALLBACK_FAR_RPM;
    }

    private double hoodFor(Spot s) {
        ShotPresetsDm.Preset p = presets.get(s);
        if (p.set) {
            return p.hoodPos;   // NaN if the hood wasn't moved when it was saved: leave the hood
        }
        return s == Spot.CLOSE ? FALLBACK_CLOSE_HOOD : s == Spot.MEDIUM ? FALLBACK_MEDIUM_HOOD : FALLBACK_FAR_HOOD;
    }

    private void show() {
        String mode = autoSwing ? String.format("AUTO-SWING every %.1f s (R1 stops)", SWING_PERIOD_MS / 1000)
                : autoCycle ? String.format("AUTO-CYCLE presets every %.1f s (L1 stops)", PRESET_PERIOD_MS / 1000)
                : "manual";
        dashboard.addLine(String.format("HOOD SPEED TEST   %s", mode));
        dashboard.addLine(String.format("NOW: %s   %.2f s since press", spot != null ? spot.name()
                : hood.atReset() ? "RESET" : !hood.started() ? "hood not moved yet" : hoodAtTop ? "TOP" : "BOTTOM",
                changeCount == 0 ? 0 : sinceChangeMs() / 1000));
        dashboard.addLine(String.format("Flywheel %s  %.0f / %.0f RPM%s", shooter.isSpinning() ? "ON" : "off",
                shooter.getAvgRPM(), ShooterDm.TARGET_RPM, timing ? "  timing..." : ""));
        dashboard.addLine("LAST: " + (lastResult.isEmpty() ? "no change yet" : lastResult));
        showPresets();
        showHelp();
        guard.run("hood", () -> hood.report(dashboard));
        guard.run("shooter", () -> shooter.report(dashboard));
        dashboard.update();
    }

    private void showPresets() {
        for (Spot s : Spot.values()) {
            dashboard.addLine(String.format("  %-6s %4.0f RPM, hood %.3f  (%s)", s, rpmFor(s), hoodFor(s),
                    presets.get(s).set ? "saved" : "fallback"));
        }
    }

    private void showHelp() {
        dashboard.addLine("Cross = hood end to end, R1 = auto-swing");
        dashboard.addLine("Square / Triangle / Circle = CLOSE / MEDIUM / FAR, L1 = auto-cycle");
        dashboard.addLine("Right stick click = flywheel on/off, Touchpad = hood reset");
    }

    private void recordLoop() {
        guard.run("hood", () -> hood.record(recorder));
        guard.run("shooter", () -> shooter.record(recorder));
        recorder.put("spot", spot == null ? "" : spot.name());
        recorder.put("change", changeCount);
        recorder.put("auto", autoSwing ? "SWING" : autoCycle ? "CYCLE" : "");
        recorder.put("buttons", (gamepad1.a ? "CROSS " : "") + (gamepad1.x ? "SQUARE " : "")
                + (gamepad1.y ? "TRIANGLE " : "") + (gamepad1.b ? "CIRCLE " : "") + (gamepad1.left_bumper ? "L1 " : "")
                + (gamepad1.right_bumper ? "R1 " : "") + (gamepad1.right_stick_button ? "RSB " : "")
                + (gamepad1.touchpad ? "TOUCHPAD" : ""));
        recorder.endLoop();
    }

    private static String ms(double v) {
        return Double.isNaN(v) ? "--" : String.format("%.0f ms", v);
    }

    private static Object nanToBlank(double v) {
        return Double.isNaN(v) ? "" : Math.round(v);
    }

    private static Object round3(double v) {
        return Double.isNaN(v) ? "" : Math.round(v * 1000) / 1000.0;
    }
}
