package org.firstinspires.ftc.teamcode.dustin.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.dustin.lib.BatteryDm;
import org.firstinspires.ftc.teamcode.dustin.lib.ButtonDm;
import org.firstinspires.ftc.teamcode.dustin.lib.CsvLoggerDm;
import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.HardwareDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.HoodDm;

import java.util.ArrayList;
import java.util.List;

/**
 * Finds the hood's natural range: step the hood servo through its whole travel (0-100% of the
 * servo's range, no software end stops), and mark where the hood reaches its lowest and highest
 * point. Mark each end several times, going back and forth, to see whether it drifts.
 *
 * Nothing moves until the first D-pad press, which sends the servo to START_PERCENT; before that
 * the hood can still be turned by hand. Go slowly near the ends: the torque servo can force the
 * hood or the gearing past a hard stop. Stop a few steps short of anything that strains.
 *
 * GAMEPAD 1:
 *   D-pad Up / Down     servo + / - STEP_PERCENT; hold to repeat every REPEAT_MS
 *   D-pad Right / Left  servo + / - FINE_STEP_PERCENT (no repeat), for the last bit to a stop
 *   Square (x)          mark this position as the hood's MIN (the gamepad rumbles)
 *   Triangle (y)        mark this position as the hood's MAX
 *   Circle (b)          forget all marks
 *   Touchpad (press)    reset: servo to HoodDm.RESET_POS and hold, for re-meshing the hood gear
 *                       (gear out, carrier down on its bottom stop, gear back in; see HoodDm)
 * (PlayStation names; the SDK calls them x / y / b.)
 *
 * Marks go to /sdcard/FIRST/analysis/dm_hood_range_*.csv (one row each) and the robot log; every
 * loop goes to dm_hood_range_test_*.csv. Then set HoodDm.MIN_POS / MAX_POS a little inside the
 * marked ends (the screen shows the mean of each end as a servo position).
 */
@Configurable
@Disabled   // hidden from the Driver Station list 2026-12-12 for competition; delete this line to bring it back
@TeleOp(name = "Hood Range Test (Dustin)", group = "Dustin")
public class HoodRangeTestDm extends LinearOpMode {

    /**
     * Middle of the rebuilt hood's range found 2026-12-01 (65-79% with HoodDm.REVERSED = true).
     * This test follows HoodDm.REVERSED too, so its percentages match HoodDm's positions.
     */
    public static double START_PERCENT = 72;
    public static double STEP_PERCENT = 1;
    public static double FINE_STEP_PERCENT = 0.2;
    public static double REPEAT_MS = 250;

    private DashboardDm dashboard;
    private MatchRecorderDm recorder;
    private CsvLoggerDm marks;
    private Servo servo;
    private boolean started;
    private double percent;
    private final List<Double> mins = new ArrayList<>();
    private final List<Double> maxes = new ArrayList<>();
    private final ElapsedTime sinceStart = new ElapsedTime();

    private final ButtonDm.Group buttons = new ButtonDm.Group();
    private final ButtonDm up        = buttons.add(() -> gamepad1.dpad_up);
    private final ButtonDm down      = buttons.add(() -> gamepad1.dpad_down);
    private final ButtonDm fineUp    = buttons.add(() -> gamepad1.dpad_right);
    private final ButtonDm fineDown  = buttons.add(() -> gamepad1.dpad_left);
    private final ButtonDm markMin   = buttons.add(() -> gamepad1.x);
    private final ButtonDm markMax   = buttons.add(() -> gamepad1.y);
    private final ButtonDm clearAll  = buttons.add(() -> gamepad1.b);
    private final ButtonDm reset     = buttons.add(() -> gamepad1.touchpad);

    @Override
    public void runOpMode() {
        dashboard = new DashboardDm(telemetry);
        servo = HardwareDm.get(hardwareMap, Servo.class, HoodDm.NAME, s -> s.setDirection(
                HoodDm.REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD));
        recorder = new MatchRecorderDm("dm_hood_range_test", new BatteryDm(hardwareMap));
        recorder.watchSettings(HoodRangeTestDm.class, HoodDm.class, MatchRecorderDm.class);
        marks = new CsvLoggerDm("dm_hood_range", "t_ms", "mark", "percent", "servo_position", "mark_number");
        percent = START_PERCENT;
        try {
            while (opModeInInit()) {
                dashboard.addLine("Hood Range Test: press PLAY. Nothing moves until the first D-pad press.");
                dashboard.addLine(servo == null ? "NO SERVO: '" + HoodDm.NAME + "' isn't in the robot config"
                        : String.format("The first press sends the servo to %.1f%%.", START_PERCENT));
                dashboard.update();
                record();
            }
            recorder.setPhase("RUN");
            while (opModeIsActive()) {
                buttons.update();
                move();
                markEnds();
                show();
                record();
            }
            recorder.setPhase("STOP");
            recorder.endLoop();
        } finally {
            marks.close();
            recorder.close();
        }
    }

    private void move() {
        if (reset.pressed()) {
            started = true;
            percent = HoodDm.RESET_POS * 100;
            recorder.event(String.format("RESET: servo to %.1f%% for re-meshing", percent));
            send();
            return;
        }
        double step = 0;
        if (up.repeated(REPEAT_MS)) {
            step = STEP_PERCENT;
        } else if (down.repeated(REPEAT_MS)) {
            step = -STEP_PERCENT;
        } else if (fineUp.pressed()) {
            step = FINE_STEP_PERCENT;
        } else if (fineDown.pressed()) {
            step = -FINE_STEP_PERCENT;
        }
        if (step == 0) {
            return;
        }
        if (!started) {
            started = true;   // first press: go to the start, don't step
            recorder.event(String.format("first press: servo to %.1f%%", percent));
        } else {
            percent = Range.clip(percent + step, 0, 100);
        }
        send();
    }

    private void send() {
        if (servo != null) {
            try {
                servo.setPosition(percent / 100.0);
            } catch (RuntimeException error) {
                recorder.event("ERROR hood servo: " + error);
            }
        }
    }

    private void markEnds() {
        if (markMin.pressed() && started) {
            mark("MIN", mins);
        } else if (markMax.pressed() && started) {
            mark("MAX", maxes);
        } else if (clearAll.pressed()) {
            mins.clear();
            maxes.clear();
            recorder.event("marks cleared");
        }
    }

    private void mark(String which, List<Double> list) {
        list.add(percent);
        marks.writeRow(Math.round(sinceStart.milliseconds()), which, round(percent), round(percent / 100.0),
                list.size());
        recorder.event(String.format("%s mark %d at %.1f%%", which, list.size(), percent));
        try {
            gamepad1.rumble(200);
        } catch (RuntimeException ignored) {
            // a gamepad without rumble
        }
    }

    private void show() {
        dashboard.addLine(started
                ? String.format("HOOD SERVO  %.1f%%  (position %.3f)", percent, percent / 100.0)
                : String.format("HOOD SERVO  not moved yet: the first D-pad press goes to %.1f%%", START_PERCENT));
        dashboard.addLine(String.format("D-pad Up/Down %.1f%% (hold: every %.0f ms), Right/Left %.1f%%",
                STEP_PERCENT, REPEAT_MS, FINE_STEP_PERCENT));
        dashboard.addLine("Square = mark MIN, Triangle = mark MAX, Circle = forget marks");
        dashboard.addLine(String.format("Touchpad = RESET (servo to %.1f%%): gear out, carrier down on its bottom stop,"
                + " gear back in with the marks lined up", HoodDm.RESET_POS * 100));
        dashboard.addLine("MIN " + summary(mins));
        dashboard.addLine("MAX " + summary(maxes));
        if (!mins.isEmpty() && !maxes.isEmpty()) {
            dashboard.addLine(String.format("Range %.1f%% of the servo's travel; set HoodDm.MIN_POS / MAX_POS"
                    + " a little inside %.3f / %.3f", mean(maxes) - mean(mins), mean(mins) / 100, mean(maxes) / 100));
        }
        if (servo == null) {
            dashboard.addLine("NO SERVO: '" + HoodDm.NAME + "' isn't in the robot config");
        }
        dashboard.update();
    }

    private static String summary(List<Double> values) {
        if (values.isEmpty()) {
            return "no marks yet";
        }
        double lo = values.get(0), hi = values.get(0);
        StringBuilder all = new StringBuilder();
        for (double v : values) {
            lo = Math.min(lo, v);
            hi = Math.max(hi, v);
            all.append(String.format("%.1f ", v));
        }
        return String.format("%d marks, mean %.1f%%, spread %.1f%%:  %s", values.size(), mean(values), hi - lo,
                all.toString().trim());
    }

    private static double mean(List<Double> values) {
        double sum = 0;
        for (double v : values) {
            sum += v;
        }
        return values.isEmpty() ? Double.NaN : sum / values.size();
    }

    private void record() {
        recorder.put("started", started);
        recorder.put("hood_percent", started ? percent : null);
        recorder.put("buttons", (gamepad1.dpad_up ? "DU " : "") + (gamepad1.dpad_down ? "DD " : "")
                + (gamepad1.dpad_right ? "DR " : "") + (gamepad1.dpad_left ? "DL " : "")
                + (gamepad1.x ? "X " : "") + (gamepad1.y ? "Y " : "") + (gamepad1.b ? "B " : "")
                + (gamepad1.touchpad ? "TOUCHPAD" : ""));
        recorder.put("min_marks", mins.size());
        recorder.put("max_marks", maxes.size());
        recorder.endLoop();
    }

    private static double round(double value) {
        return Math.round(value * 1000) / 1000.0;
    }
}
