package org.firstinspires.ftc.teamcode.dustin.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.HardwareDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;

/**
 * Shooter: two flywheel motors ("shooterTop", "shooterBottom") geared together with same-size
 * gears, so they always turn at the same speed. An optional gate servo can hold balls back.
 *
 * Both motors get the SAME power from one speed controller that reads shooterTop's encoder:
 *
 *   power = (KV * targetRPM + KS) * NOMINAL_VOLTS / battery  +  KP * (targetRPM - actualRPM)
 *           +  KI * integral   (limited after each shot by ANTI_WINDUP)
 *
 * Same power means they can never fight over the speed. BOTTOM_REVERSED makes shooterBottom
 * push the gears the same way as shooterTop. Port Finder (raw power, one motor at a time)
 * showed shooterBottom spins the flywheels the opposite way to shooterTop, so it is reversed.
 * (An encoder-sign check was misleading here: the two encoder cables appear to be swapped.)
 * Each motor's ENCODER cable must be in the SAME port number as its power cable -- check that
 * by eye; with geared motors, turning the wheel by hand moves both encoders, so it can't tell.
 * NEVER change BOTTOM_REVERSED without re-checking: if it's wrong, the two motors fight through
 * the gears -- they stall, buzz and get hot, and can strip the gears or burn out.
 *
 * BOTTOM_ENABLED = false leaves shooterBottom unpowered (it just turns along through the
 * gears) -- use that to check shooterTop's direction and RPM on its own first.
 *
 * shooterTop's ENCODER cable must be plugged in, in shooterTop's port. If the flywheel reads
 * ~0 RPM while being driven hard, or reads BACKWARDS (negative) while being driven forward,
 * the controller stops and shows ENCODER FAULT instead of pushing full power forever; turn the
 * flywheel off and on again after fixing it.
 *
 * Tuning (Panels > Configurables > Shooter, flywheel spinning, no balls):
 *   1. KP = 0. Adjust KV until actual RPM is close to TARGET_RPM (raise KV if it's slow).
 *   2. Raise KP until it recovers quickly after a shot, without the RPM bouncing.
 *   3. Send the numbers to be saved -- Panels edits are not kept.
 */
@Configurable
public class ShooterDm implements SubsystemDm {

    public static boolean ENABLED = true;
    public static String TOP_NAME = "shooterTop";
    public static String BOTTOM_NAME = "shooterBottom";
    /** Flip if the flywheels spin backwards (balls not shot out). Flip BOTH directions together. */
    public static boolean TOP_REVERSED = false;
    public static boolean BOTTOM_REVERSED = true;
    /** false = only shooterTop is powered (for re-checking directions). Checked: both work together. */
    public static boolean BOTTOM_ENABLED = true;
    /**
     * Which encoder measures the flywheel: AUTO (whichever motor is actually turning, so one
     * motor in either port works), TOP or BOTTOM. The hub can't tell an empty motor port from a
     * working one, but an encoder that never moves gives it away.
     */
    public static String RPM_SOURCE = "AUTO";
    /** Encoder ticks per motor output revolution. goBILDA 5202/5203 bare (6000 RPM) = 28. */
    public static double TICKS_PER_REV = 28;

    // Live-editable in Panels.
    public static double TARGET_RPM = 2550;
    /**
     * Power per RPM at NOMINAL_VOLTS. Measured 2026-11-22 with one motor (shooterBottom) after
     * loosening the hood's shaft collar: KP = KI = 0, 84% power at 11.73 V held 4243 RPM ->
     * (0.838 * 11.73 / 12 - KS) / 4243 = 0.00019. (With the collar tight it took 0.0005: drag.
     * A free-spinning bare 6000 RPM motor would be about 0.00017.) Re-measure after mechanical
     * changes the same way; a KV creeping up means something is rubbing.
     */
    public static double KV = 0.00019;
    /** Extra power to overcome friction. */
    public static double KS = 0.02;
    /** Power per RPM of error -- how hard it pushes to catch up after a shot. */
    public static double KP = 0.0004;
    /**
     * Power per RPM-second of error: keeps adding power while the wheel stays slow, so a
     * steady shortfall (friction, one motor instead of two, a tight hood) goes away. 0 = off.
     */
    public static double KI = 0.0003;
    /** The integral term never adds or removes more than this much power. */
    public static double MAX_I_POWER = 0.4;
    /**
     * Anti-windup. A shot drops the wheel a few hundred RPM; while it is low, the integral keeps
     * adding power, which helps it recover quickly. But that extra power is still there once the
     * wheel is back up, so it overshoots (2026-12-05: up to +200 RPM for ~2 s; balls fed 1.5-3 s
     * after a shot hit a wheel ~40 RPM fast). With this on, the recovery is unchanged (the
     * integral still builds during the dip), but the moment the wheel is back up to the target,
     * the integral goes back to what it was before the shot. false = the old behaviour.
     */
    public static boolean ANTI_WINDUP = true;
    /** Further below the target than this (fast reading) counts as a dip: a ball went through. */
    public static double DIP_RPM = 75;
    /** The wheel must stay within DIP_RPM of the target this long before its integral counts as "before the shot". */
    public static double STEADY_MS = 300;
    public static double NOMINAL_VOLTS = 12.0;
    public static double MAX_POWER = 1.0;
    /**
     * How close counts as "at speed", judged on the averaged speed (getAvgRPM()). 100 RPM was
     * enough to miss with the old flat launch angle; a higher arc may forgive more.
     */
    public static double RPM_TOLERANCE = 10;
    /**
     * The averaged speed counts encoder ticks over this long. The hub's own speed reading moves
     * in steps of about 43 RPM (28 ticks per turn), too coarse for a 10 RPM tolerance; 250 ms
     * gives steps of about 9 RPM, at the cost of trailing the real speed by ~125 ms.
     */
    public static double AVG_WINDOW_MS = 250;

    /** false = no gate fitted (the transport alone feeds the wheels). */
    public static boolean USE_GATE = false;
    public static String GATE_NAME = "shooterGate";
    public static boolean GATE_REVERSED = true;
    public static double GATE_FEED_POWER = 1.0;

    private final DcMotorEx top;      // null if missing
    private final DcMotorEx bottom;   // null if missing
    private final CRServo gate;       // null if missing or USE_GATE is false
    private final VoltageSensor battery;
    private final String status;

    private boolean spinning = false;
    private boolean fireRequested = false;
    private boolean gateTestOpen = false;

    private double power = 0;
    private double integral = 0;   // RPM-seconds of error
    // Anti-windup: the integral while the wheel was steady, put back when a dip has recovered.
    private double steadyIntegral = 0;
    private boolean steadyKnown = false;   // false until the wheel has been steady once since spin-up
    private boolean inDip = false;
    private final ElapsedTime steadyTimer = new ElapsedTime();
    private double windupCut = 0;          // power taken off this loop (0 = none)
    private double lastWindupCut = 0;      // power taken off at the last cut
    private int windupCuts = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private boolean powerMaxed = false;
    // This loop's readings, kept for the match recording so it doesn't ask the hub again.
    private double measuredRpm = 0;
    private double topRpm = 0, bottomRpm = 0;
    private double avgRpm = 0;
    private final java.util.ArrayDeque<long[]> ticks = new java.util.ArrayDeque<>();   // {nanos, position}
    private String ticksFrom = "";
    private boolean autoBottom = false;
    private String rpmFrom = "none";
    private boolean gateOpen = false;
    private double volts = NOMINAL_VOLTS;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime stalledTimer = new ElapsedTime();
    private boolean encoderFault = false;
    private String faultReason = "";
    private boolean recordedFault = false;   // what record() last reported
    private final boolean topReversedUsed = TOP_REVERSED;      // what INIT actually used
    private final boolean bottomReversedUsed = BOTTOM_REVERSED;

    public ShooterDm(HardwareMap hardwareMap) {
        top = ENABLED ? HardwareDm.get(hardwareMap, DcMotorEx.class, TOP_NAME, m -> setUp(m, TOP_REVERSED)) : null;
        bottom = ENABLED ? HardwareDm.get(hardwareMap, DcMotorEx.class, BOTTOM_NAME, m -> setUp(m, BOTTOM_REVERSED)) : null;

        gate = ENABLED && USE_GATE ? HardwareDm.get(hardwareMap, CRServo.class, GATE_NAME, s -> s.setDirection(
                GATE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD)) : null;

        VoltageSensor found = null;
        try {
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                found = sensor;
                break;
            }
        } catch (RuntimeException ignored) {
            // no battery reading: assume NOMINAL_VOLTS
        }
        battery = found;

        if (!ENABLED) {
            status = "disabled";
        } else if (top == null && bottom == null) {
            status = "MISSING both '" + TOP_NAME + "' and '" + BOTTOM_NAME + "' in robot config";
        } else if (top == null || bottom == null || (USE_GATE && gate == null)) {
            status = "MISSING" + (top == null ? " '" + TOP_NAME + "'" : "")
                    + (bottom == null ? " '" + BOTTOM_NAME + "'" : "")
                    + (USE_GATE && gate == null ? " '" + GATE_NAME + "'" : "") + " in robot config";
        } else {
            status = "active" + (USE_GATE ? " (gate)" : " (fed by transport)");
        }
    }

    private static void setUp(DcMotorEx motor, boolean reversed) {
        if (motor == null) {
            return;
        }
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Power is computed here, not by the hub; the encoder still counts in this mode.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setSpinning(boolean spinning) {
        if (spinning && !this.spinning) {
            encoderFault = false;   // turning it on again retries after a fault
            stalledTimer.reset();
            integral = 0;
            steadyKnown = false;
            inDip = false;
            steadyTimer.reset();
        }
        this.spinning = spinning;
    }

    public boolean isSpinning() {
        return spinning;
    }

    /** Hold true to shoot. Ignored until the flywheel is at speed. */
    public void setFire(boolean fire) {
        this.fireRequested = fire;
    }

    /**
     * The hub's fast speed reading as of the last update(), from the encoder RPM_SOURCE picks.
     * Quick to react (the controller uses it, and shot dips show in it) but in ~43 RPM steps.
     */
    public double getRPM() {
        return measuredRpm;
    }

    /**
     * Speed averaged over AVG_WINDOW_MS, in ~9 RPM steps: the number to trust for "at speed"
     * and for recording what the flywheel was doing at a shot. Trails the real speed slightly.
     */
    public double getAvgRPM() {
        return avgRpm;
    }

    /** shooterBottom's encoder as of the last update() (0 = missing or not plugged in). */
    public double getBottomRPM() {
        return bottomRpm;
    }

    /** Full power and still well short of the target: friction or the motor, not the settings. */
    public boolean isPowerMaxed() {
        return powerMaxed;
    }

    /** The encoder stopped making sense: speeds aren't to be trusted until the flywheel is turned on again. */
    public boolean hasEncoderFault() {
        return encoderFault;
    }

    /** Power sent to the motors in the last update(), 0 to 1. */
    public double getPower() {
        return power;
    }

    /** Which encoder getRPM() used last: TOP_NAME, BOTTOM_NAME or "none". */
    public String rpmFrom() {
        return rpmFrom;
    }

    private boolean noWheel() {
        return top == null && bottom == null;
    }

    /** Reads both encoders and picks one (RPM_SOURCE). */
    private void readEncoders() {
        topRpm = read(top);
        bottomRpm = read(bottom);
        boolean useBottom;
        if ("BOTTOM".equals(RPM_SOURCE)) {
            useBottom = true;
        } else if ("TOP".equals(RPM_SOURCE)) {
            useBottom = false;
        } else {
            // AUTO: the one that is turning; if neither is, keep the last choice.
            if (Math.abs(bottomRpm) > Math.abs(topRpm) + 50) {
                autoBottom = true;
            } else if (Math.abs(topRpm) > Math.abs(bottomRpm) + 50) {
                autoBottom = false;
            }
            useBottom = autoBottom || top == null;
        }
        if (useBottom && bottom == null) {
            useBottom = false;
        }
        measuredRpm = useBottom ? bottomRpm : topRpm;
        rpmFrom = noWheel() ? "none" : useBottom ? BOTTOM_NAME : TOP_NAME;
        averageTicks(useBottom ? bottom : top);
    }

    private static String ticks(DcMotorEx motor) {
        if (motor == null) {
            return "--";
        }
        try {
            return String.valueOf(motor.getCurrentPosition());
        } catch (RuntimeException error) {
            return "?";
        }
    }

    /** Ticks counted over the last AVG_WINDOW_MS, as RPM. Falls back to the fast reading. */
    private void averageTicks(DcMotorEx motor) {
        if (motor == null) {
            avgRpm = 0;
            ticks.clear();
            return;
        }
        if (!rpmFrom.equals(ticksFrom)) {
            ticks.clear();   // switched encoders: their counts don't match
            ticksFrom = rpmFrom;
        }
        long now = System.nanoTime();
        long position;
        try {
            position = motor.getCurrentPosition();
        } catch (RuntimeException error) {
            avgRpm = measuredRpm;
            return;
        }
        ticks.addLast(new long[] {now, position});
        long windowNanos = (long) (AVG_WINDOW_MS * 1e6);
        while (ticks.size() > 2 && now - ticks.peekFirst()[0] > windowNanos) {
            ticks.removeFirst();
        }
        long[] oldest = ticks.peekFirst();
        double seconds = (now - oldest[0]) / 1e9;
        avgRpm = seconds < AVG_WINDOW_MS / 2000.0
                ? measuredRpm   // not enough history yet
                : (position - oldest[1]) / seconds * 60.0 / TICKS_PER_REV;
    }

    private double read(DcMotorEx motor) {
        if (motor == null) {
            return 0;
        }
        try {
            return motor.getVelocity() * 60.0 / TICKS_PER_REV;
        } catch (RuntimeException error) {
            return 0;
        }
    }

    public boolean atSpeed() {
        if (noWheel()) {
            return spinning;   // no wheel to measure: pretend, so the controls stay testable
        }
        return spinning && !encoderFault && Math.abs(avgRpm - TARGET_RPM) < RPM_TOLERANCE;
    }

    /** True while a piece should go into the wheel: gate open, transport feeding. */
    public boolean isFiring() {
        return fireRequested && spinning && atSpeed();
    }

    /** Run the gate regardless of flywheel speed (TeleOp X, Mechanism Check, auto's timed shooting). */
    public void setGateTestOpen(boolean open) {
        this.gateTestOpen = open;
    }

    public boolean isGateOpen() {
        return isFiring() || gateTestOpen;
    }

    @Override
    public void update() {
        if (battery != null && voltageTimer.milliseconds() > 250) {
            volts = Math.max(8, battery.getVoltage());   // ignore glitchy low readings
            voltageTimer.reset();
        }

        readEncoders();
        double rpm = measuredRpm;
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        windupCut = 0;
        if (!spinning || TARGET_RPM <= 0 || noWheel() || encoderFault) {
            power = 0;
            integral = 0;
            powerMaxed = false;
            steadyKnown = false;
            inDip = false;
        } else {
            double feedforward = (KV * TARGET_RPM + KS) * NOMINAL_VOLTS / volts;
            double error = TARGET_RPM - rpm;
            limitWindup(error);
            double unclipped = feedforward + KP * error + KI * integral;
            // Integrate only while it can help: not while the power is already flat out in the
            // direction the error wants (that would wind up and overshoot later).
            boolean saturated = (unclipped >= MAX_POWER && error > 0) || (unclipped <= 0 && error < 0);
            if (!saturated && KI > 0) {
                integral += error * dt;
                integral = Range.clip(integral, -MAX_I_POWER / KI, MAX_I_POWER / KI);
            }
            power = Range.clip(feedforward + KP * error + KI * integral, 0, MAX_POWER);
            powerMaxed = power >= MAX_POWER && error > 50;   // well short, not reading noise

            // Driven forward but reading backwards: wrong encoder cable/direction. Stop at once,
            // or the controller would push harder and harder to "catch up".
            if (rpm < -100) {
                encoderFault = true;
                faultReason = "'" + rpmFrom + "' reads BACKWARDS (" + Math.round(rpm)
                        + " RPM) -- flip its _REVERSED setting, or the encoder cable is in the wrong port";
                power = 0;
            }
            // Driven hard but not turning: the encoder cable is probably out. Stop, don't run away.
            if (power < 0.5 || Math.abs(rpm) > 100) {
                stalledTimer.reset();
            } else if (stalledTimer.seconds() > 1.5) {
                encoderFault = true;
                faultReason = "no shooter encoder turns (top " + Math.round(topRpm) + ", bottom "
                        + Math.round(bottomRpm) + " RPM) -- check the motor and its encoder cable";
                power = 0;
            }
        }

        if (top != null) {
            top.setPower(power);
        }
        if (bottom != null) {
            bottom.setPower(BOTTOM_ENABLED ? power : 0);
        }
        gateOpen = isGateOpen();
        if (gate != null) {
            gate.setPower(gateOpen ? GATE_FEED_POWER : 0);
        }
    }

    /**
     * Anti-windup (see ANTI_WINDUP): remember the integral while the wheel is steady; when a dip
     * has climbed back to the target, take back whatever the integral gained during the dip.
     * Uses the fast reading, so the cut comes as soon as the wheel is back, not ~125 ms later.
     */
    private void limitWindup(double error) {
        if (Math.abs(error) >= DIP_RPM) {
            steadyTimer.reset();
        }
        if (error > DIP_RPM) {
            inDip = true;
        } else if (inDip) {
            if (error <= 0) {   // back up to the target
                inDip = false;
                if (ANTI_WINDUP && steadyKnown && integral > steadyIntegral) {
                    windupCut = KI * (integral - steadyIntegral);
                    lastWindupCut = windupCut;
                    windupCuts++;
                    integral = steadyIntegral;
                }
            }
        } else if (steadyTimer.milliseconds() > STEADY_MS) {
            steadyIntegral = integral;
            steadyKnown = true;
        }
    }

    @Override
    public void report(DashboardDm dashboard) {
        dashboard.section("SHOOTER");
        dashboard.addData("Shooter", (spinning ? "SPINNING" : "OFF") + "  [" + status + "]");
        if (encoderFault) {
            dashboard.addData("ENCODER FAULT", faultReason + "; flywheel stopped. Fix, then turn it off and on");
        }
        dashboard.addData("RPM (averaged / target)", Math.round(avgRpm) + " / " + Math.round(TARGET_RPM)
                + "  (fast " + Math.round(measuredRpm) + ")  from " + rpmFrom + " (" + RPM_SOURCE + ")");
        dashboard.addData("Encoders top / bottom", Math.round(topRpm) + " / " + Math.round(bottomRpm)
                + " RPM  (0 = no motor there, or cable out)");
        // To find TICKS_PER_REV: flywheel off, turn it 10 turns by hand, change / 10.
        dashboard.addData("Encoder ticks top / bottom", ticks(top) + " / " + ticks(bottom)
                + "  (TICKS_PER_REV now " + TICKS_PER_REV + ")");
        dashboard.addData("Power / battery", Math.round(power * 100) / 100.0 + " / " + Math.round(volts * 10) / 10.0 + " V"
                + (KI > 0 ? "  (integral " + Math.round(KI * integral * 100) / 100.0 + ")" : ""));
        dashboard.addData("Anti-windup", !ANTI_WINDUP ? "OFF" : windupCuts == 0 ? "on, no cuts yet"
                : "on, " + windupCuts + " cuts, last took off " + Math.round(lastWindupCut * 1000) / 1000.0 + " power");
        if (powerMaxed) {
            dashboard.addData("POWER MAXED", "full power and still " + Math.round(TARGET_RPM - measuredRpm)
                    + " RPM slow: friction (hood?) or a weak motor -- settings can't fix this");
        }
        dashboard.addData("Bottom motor", BOTTOM_ENABLED ? "powered" : "OFF (BOTTOM_ENABLED = false)");
        dashboard.addData("TOP / BOTTOM_REVERSED (used at INIT)", topReversedUsed + " / " + bottomReversedUsed);
        dashboard.addData("Ready to fire", atSpeed());
        if (USE_GATE) {
            dashboard.addData("Gate", gate == null ? "--" : isGateOpen() ? "FEEDING" : "STOPPED");
        }
    }

    /**
     * Each shot shows up as a dip in shooter_rpm; how deep it goes and how long it takes to get
     * back within RPM_TOLERANCE is what limits how fast the robot can shoot. shooter_power shows
     * how hard the controller pushed to recover (1.0 = flat out, so a higher KP can't help).
     */
    @Override
    public void record(MatchRecorderDm recorder) {
        recorder.put("shooter_spinning", spinning);
        recorder.put("shooter_target_rpm", spinning ? TARGET_RPM : 0.0);
        recorder.put("shooter_rpm", noWheel() ? null : measuredRpm);
        recorder.put("shooter_rpm_avg", noWheel() ? null : avgRpm);
        recorder.put("shooter_rpm_top", topRpm);
        recorder.put("shooter_rpm_bottom", bottomRpm);
        recorder.put("shooter_rpm_from", rpmFrom);
        recorder.put("shooter_at_speed", !noWheel() && spinning && !encoderFault
                && Math.abs(avgRpm - TARGET_RPM) < RPM_TOLERANCE);
        recorder.put("shooter_power", power);
        recorder.put("shooter_i_power", KI * integral);
        recorder.put("shooter_windup_cut", windupCut);
        recorder.put("shooter_power_maxed", powerMaxed);
        recorder.put("shooter_encoder_fault", encoderFault);
        if (encoderFault != recordedFault) {
            recorder.event(encoderFault ? "SHOOTER ENCODER FAULT: " + faultReason : "shooter encoder fault cleared");
            recordedFault = encoderFault;
        }
        recorder.put("shooter_fire_requested", fireRequested);
        recorder.put("gate_override", gateTestOpen);
        recorder.put("gate_open", gateOpen);
    }

    @Override
    public void stop() {
        spinning = false;
        fireRequested = false;
        gateTestOpen = false;
        update();
    }
}
