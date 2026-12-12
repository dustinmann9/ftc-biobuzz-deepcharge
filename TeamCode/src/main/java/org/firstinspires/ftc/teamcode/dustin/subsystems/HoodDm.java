package org.firstinspires.ftc.teamcode.dustin.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.HardwareDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;

/**
 * The adjustable launch hood: a torque servo (position mode) turning the hood through gearing,
 * configured as a Servo named "hoodGears" (Expansion Hub 2, servo port 5).
 *
 * The TeleOps move it 1 degree per press (0.1 was too small to see). With the placeholder
 * calibration that's a servo step of 0.0035, so end to end is 30 presses.
 *
 * A position servo reports nothing back: the code knows only where it last told the hood to go,
 * not where it is. The servo's own positions are absolute (0.5 is always the same shaft angle),
 * so moving the hood by hand doesn't change the calibration -- at PLAY the servo simply drives
 * back to the commanded spot. But sliding the hood gear out and back in can re-mesh it a tooth or
 * more away, and then every number here (end stops, calibration, presets) is off.
 *
 * Re-meshing the same way every time (reset()): slide the hood gear out, press the touchpad (the
 * servo goes to RESET_POS and holds), push the carrier down onto its bottom stop, slide the gear
 * back in, lining up the marks drawn across both gears. RESET_POS is where the Hood Range Test
 * found the bottom, so after this the carrier's bottom stop is at RESET_POS again.
 *
 * Angles come from a two-point calibration: set the hood to two servo positions, measure the
 * launch angle at each with a protractor, and enter them as CAL_POS_A / CAL_ANGLE_A and
 * CAL_POS_B / CAL_ANGLE_B. Until then CALIBRATED is false and every angle shown is a guess; the
 * servo position (always recorded) is the number to trust.
 *
 * MIN_POS / MAX_POS are software end stops. A torque servo is strong enough to break the hood or
 * its gearing if it drives into a hard stop, so they start narrow: widen them a little at a time,
 * checking by eye that the hood moves freely the whole way.
 *
 * Nothing is sent to the servo until the first nudge after enable() (PLAY): the first press moves
 * the hood to START_ANGLE_DEG, and each press after that steps from there. The servo reports no
 * position, so the code can't start "from where the hood is"; waiting for a press means INIT and
 * PLAY never drive it anywhere on their own (for instance past a natural stop not yet found).
 * (The match TeleOp doesn't nudge: from PLAY it sends the hood to the shot table's angle plus
 * the operator's correction, with goToPosition().)
 * Hold the button to repeat, every HOLD_REPEAT_MS. Missing servo: nothing moves; angles still
 * work as numbers, so the shooting test can still record a hand-set angle.
 */
@Configurable
public class HoodDm implements SubsystemDm {

    public static boolean ENABLED = true;
    public static String NAME = "hoodGears";
    /**
     * true: a higher servo position raises the hood. Measured 2026-11-27 (Hood Range Test): with
     * it false, the hood's top was at servo 0.21 and its bottom at 0.46, i.e. backwards.
     */
    public static boolean REVERSED = true;

    // Two-point calibration. PLACEHOLDER angles (30 and 60 degrees, the release angles the new
    // hood was designed for) put on the end stops until a protractor gives the real ones.
    public static boolean CALIBRATED = false;
    public static double CAL_POS_A = 0.67, CAL_ANGLE_A = 30;
    public static double CAL_POS_B = 0.775, CAL_ANGLE_B = 60;

    /**
     * Software end stops, servo position 0-1 (with REVERSED = true). From the Hood Range Test on
     * the rebuilt hood (carrier with a floor interleaved with the transport), 2026-12-01: bottom
     * marked at 0.652 / 0.652 / 0.662, top at 0.782 / 0.792. Each stop is about 1% inside the
     * nearer mark. Re-measure after any change to the hood or the gearbox.
     *
     * 2026-12-11: the hood gears were re-installed about 13 degrees off, so every stop is moved
     * down 13 degrees' worth of servo travel (0.0455; was 0.67 / 0.775 / 0.655). With the same
     * calibration that makes the range 17-47 degrees instead of 30-60. An estimate: check the
     * stops with the Hood Range Test before driving the hood to either end.
     */
    public static double MIN_POS = 0.6245;
    public static double MAX_POS = 0.7295;
    /**
     * Servo position for re-meshing the hood gear with the carrier on its bottom stop (reset()).
     * The bottom marks of 2026-12-01 (0.652 / 0.652 / 0.662), lowered 0.0455 on 2026-12-11.
     * Just below MIN_POS on purpose: the only time the servo goes past the end stops.
     */
    public static double RESET_POS = 0.6095;
    /** Where the first press after PLAY sends the hood, as an angle (degrees). Was 45 before 12-11. */
    public static double START_ANGLE_DEG = 32;
    /** Holding a hood button repeats the step this often, ms. */
    public static double HOLD_REPEAT_MS = 250;
    /** Time to treat the hood as still moving after a change: fixed plus per degree, ms. */
    public static double SETTLE_MS = 150;
    public static double SETTLE_MS_PER_DEG = 15;

    private final Servo servo;   // null if missing
    private final String status;
    private boolean enabled;
    private boolean started;     // the first press has happened: the servo is being driven
    private double position;     // what is (or will be) sent, 0-1
    private double sentPosition = Double.NaN;
    private boolean atReset;     // holding RESET_POS for re-meshing, until the next move
    private long settleUntilNanos;

    public HoodDm(HardwareMap hardwareMap) {
        servo = ENABLED ? HardwareDm.get(hardwareMap, Servo.class, NAME, s -> s.setDirection(
                REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD)) : null;
        status = !ENABLED ? "disabled" : servo == null ? "MISSING '" + NAME + "' in robot config" : "active";
        position = clampPos(positionFor(START_ANGLE_DEG));
    }

    /** Start moving the servo (call at PLAY). Until then nothing is sent. */
    public void enable() {
        enabled = true;
    }

    /** Degrees per unit of servo position, from the calibration. */
    private static double degPerPos() {
        double span = CAL_POS_B - CAL_POS_A;
        return Math.abs(span) < 1e-6 ? 100 : (CAL_ANGLE_B - CAL_ANGLE_A) / span;
    }

    public static double angleFor(double pos) {
        return CAL_ANGLE_A + (pos - CAL_POS_A) * degPerPos();
    }

    public static double positionFor(double angleDeg) {
        return CAL_POS_A + (angleDeg - CAL_ANGLE_A) / degPerPos();
    }

    private static double clampPos(double pos) {
        return Range.clip(pos, Math.min(MIN_POS, MAX_POS), Math.max(MIN_POS, MAX_POS));
    }

    /** Hood to this angle (clamped to the end stops). */
    public void setAngle(double angleDeg) {
        setPosition(positionFor(angleDeg));
    }

    /**
     * Hood up (+) or down (-) by this many degrees. The first nudge after enable() goes to
     * START_ANGLE_DEG instead: until then the hood's real position is unknown.
     */
    public void nudge(double deltaDeg) {
        if (enabled && !started) {
            started = true;
            setAngle(START_ANGLE_DEG);
            return;
        }
        setAngle(angleDeg() + deltaDeg);
    }

    /** Hood straight to this servo position (clamped to the end stops), e.g. from a shot preset. */
    public void goToPosition(double pos) {
        if (enabled) {
            started = true;
        }
        setPosition(pos);
    }

    /**
     * Servo to RESET_POS and hold, for re-meshing the hood gear (see the class comment). Outside
     * the end stops on purpose; the next nudge comes back inside them.
     */
    public void reset() {
        if (enabled) {
            started = true;
        }
        position = RESET_POS;
        atReset = true;
        settleUntilNanos = System.nanoTime() + (long) (SETTLE_MS * 1e6);
    }

    /** Holding RESET_POS for re-meshing (until the next move). */
    public boolean atReset() {
        return atReset;
    }

    /** True once the first press has sent the hood somewhere; before that, nothing is driven. */
    public boolean started() {
        return started;
    }

    public void setPosition(double pos) {
        double next = clampPos(pos);
        atReset = false;
        if (next != position) {
            double movedDeg = Math.abs(angleFor(next) - angleFor(position));
            settleUntilNanos = System.nanoTime() + (long) ((SETTLE_MS + SETTLE_MS_PER_DEG * movedDeg) * 1e6);
            position = next;
        }
    }

    /** The commanded angle (from the calibration; a guess while CALIBRATED is false). */
    public double angleDeg() {
        return angleFor(position);
    }

    public double position() {
        return position;
    }

    /** At an end stop: further nudges that way do nothing. */
    public boolean atLimit() {
        return position <= Math.min(MIN_POS, MAX_POS) + 1e-9 || position >= Math.max(MIN_POS, MAX_POS) - 1e-9;
    }

    /** True once the hood has had time to reach the last commanded angle. */
    public boolean settled() {
        return System.nanoTime() >= settleUntilNanos;
    }

    public boolean present() {
        return servo != null;
    }

    @Override
    public void update() {
        if (servo == null || !enabled || !started || position == sentPosition) {
            return;
        }
        servo.setPosition(position);
        sentPosition = position;
    }

    @Override
    public void report(DashboardDm dashboard) {
        dashboard.section("HOOD");
        if (!started) {
            dashboard.addData("Hood", String.format("not driven yet: the first press goes to %.1f deg (servo %.3f)  [%s]",
                    START_ANGLE_DEG, clampPos(positionFor(START_ANGLE_DEG)), status));
        } else if (atReset) {
            dashboard.addData("Hood", String.format("RESET: servo holding %.3f. Gear out, carrier down on its"
                    + " bottom stop, gear back in with the marks lined up  [%s]", position, status));
        } else {
            dashboard.addData("Hood", String.format("%.1f deg%s, servo %.3f%s%s  [%s]", angleDeg(),
                    CALIBRATED ? "" : " (UNCALIBRATED guess)", position, atLimit() ? " AT END STOP" : "",
                    settled() ? "" : " moving", status));
        }
        dashboard.addData("End stops", String.format("%.2f - %.2f (%.1f - %.1f deg)", MIN_POS, MAX_POS,
                angleFor(MIN_POS), angleFor(MAX_POS)));
    }

    @Override
    public void record(MatchRecorderDm recorder) {
        recorder.put("hood_started", started);
        recorder.put("hood_pos", started ? position : null);
        recorder.put("hood_angle", angleDeg());
        recorder.put("hood_calibrated", CALIBRATED);
        recorder.put("hood_settled", settled());
        recorder.put("hood_reset", atReset);
    }

    @Override
    public void stop() {
        // Leave the hood where it is: a position servo holds while powered, and the next PLAY
        // sends START_ANGLE_DEG anyway.
    }
}
