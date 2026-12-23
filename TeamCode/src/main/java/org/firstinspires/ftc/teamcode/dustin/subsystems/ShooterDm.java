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
 * Shooter: ONE flywheel motor, configured as "shooterBottom" (Control Hub motor port 3, encoder
 * in encoder port 3). An optional gate servo can hold balls back.
 *
 * One speed controller reads the motor's encoder and sets its power:
 *
 *   power = (KV * targetRPM + KS) * NOMINAL_VOLTS / battery  +  KP * (targetRPM - actualRPM)
 *           +  KI * integral   (limited after each shot by ANTI_WINDUP)
 *
 * There used to be a second motor ("shooterTop") geared to it; it was removed from the robot in
 * late November 2026 and from the code on 2026-12-09. The config name stays "shooterBottom" so
 * the robot configuration doesn't have to change.
 *
 * The motor's ENCODER cable must be plugged in, in the same port number as its power cable. If
 * the flywheel reads ~0 RPM while being driven hard, or reads BACKWARDS (negative) while being
 * driven forward, the controller stops and shows ENCODER FAULT instead of pushing full power
 * forever; turn the flywheel off and on again after fixing it.
 *
 * Tuning (Panels > Configurables > Shooter, flywheel spinning, no balls):
 *   1. KP = 0. Adjust KV until actual RPM is close to TARGET_RPM (raise KV if it's slow).
 *   2. Raise KP until it recovers quickly after a shot, without the RPM bouncing.
 *   3. Send the numbers to be saved -- Panels edits are not kept.
 */
@Configurable
public class ShooterDm implements SubsystemDm {

    public static boolean ENABLED = true;
    /** The flywheel motor's name in the robot configuration. */
    public static String MOTOR_NAME = "shooterBottom";
    /** Flip if the flywheel spins backwards (balls not shot out). */
    public static boolean REVERSED = true;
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
    /**
     * Recovery boost: once the wheel has been at speed, falling more than this far below the
     * target (fast reading) runs it at MAX_POWER until it's back within this much. 0 = off (the
     * controller alone, ~0.55 power in a dip). 2026-12-22: added for back-to-back feeding with
     * the transport2 motor, where the third ball came out weak. Readings step ~43 RPM, so keep
     * it above that or noise alone triggers it.
     */
    public static double BOOST_BELOW_RPM = 60;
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

    /**
     * Feed only while the flywheel is at speed: holding the shoot button runs the feed
     * (transportRight, and the gate if fitted) only while readyToFeed(), so a ball never goes
     * into a wheel that hasn't recovered from the last one. false = the button feeds at any
     * speed (the old behaviour). 2026-12-10: balls fed within 1 s of the last one hit a wheel
     * 28-75 RPM slow on average (worst 133); balls 1.5 s or more apart were on target.
     */
    public static boolean FEED_ONLY_AT_SPEED = true;
    /**
     * How close the averaged speed must be to the target to feed, RPM, either way: too fast
     * (the overshoot after a recovery) misses too. Looser than RPM_TOLERANCE, which is for the
     * SHOT light.
     */
    public static double FEED_RPM_TOLERANCE = 30;
    /**
     * The feed waits at most this long for the flywheel, ms, counted from the shoot button (or
     * the auto's feed) starting and again from each ball: then it feeds anyway. So a wheel that
     * can't reach its target (low battery, target set too high) slows shooting down but never
     * stops it. 0 = never wait.
     */
    public static double FEED_WAIT_TIMEOUT_MS = 750;

    /** false = no gate fitted (the transport alone feeds the wheels). */
    public static boolean USE_GATE = false;
    public static String GATE_NAME = "shooterGate";
    public static boolean GATE_REVERSED = true;
    public static double GATE_FEED_POWER = 1.0;

    private final DcMotorEx motor;    // null if missing
    private final CRServo gate;       // null if missing or USE_GATE is false
    private final VoltageSensor battery;
    private final String status;

    private boolean spinning = false;
    private boolean fireRequested = false;
    private boolean gateTestOpen = false;
    // feedAllowed(): waiting for the wheel, and whether the wait has timed out.
    private final ElapsedTime feedWaitTimer = new ElapsedTime();
    private boolean feedWaiting = false;
    private boolean feedForced = false;
    private boolean lastFeedDip = false;
    private int feedForcedCount = 0;
    private boolean reachedSpeed = false;   // within FEED_RPM_TOLERANCE once since the wheel was turned on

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
    private boolean boosting = false;      // recovery boost running this loop (BOOST_BELOW_RPM)
    // This loop's readings, kept for the match recording so it doesn't ask the hub again.
    private double measuredRpm = 0;
    private double avgRpm = 0;
    private final java.util.ArrayDeque<long[]> ticks = new java.util.ArrayDeque<>();   // {nanos, position}
    private boolean gateOpen = false;
    private double volts = NOMINAL_VOLTS;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime stalledTimer = new ElapsedTime();
    private boolean encoderFault = false;
    private String faultReason = "";
    private boolean recordedFault = false;   // what record() last reported
    private final boolean reversedUsed = REVERSED;   // what INIT actually used

    public ShooterDm(HardwareMap hardwareMap) {
        motor = ENABLED ? HardwareDm.get(hardwareMap, DcMotorEx.class, MOTOR_NAME, m -> setUp(m, REVERSED)) : null;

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
        } else if (motor == null || (USE_GATE && gate == null)) {
            status = "MISSING" + (motor == null ? " '" + MOTOR_NAME + "'" : "")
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
     * The hub's fast speed reading as of the last update().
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

    private boolean noWheel() {
        return motor == null;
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
    private void averageTicks() {
        if (motor == null) {
            avgRpm = 0;
            ticks.clear();
            return;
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

    private double readRpm() {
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

    /**
     * May a ball go into the wheel now? The averaged speed within FEED_RPM_TOLERANCE of the target,
     * and the fast reading not in a dip. The averaged speed trails by ~125 ms, so without the
     * second check the next ball would follow straight into the dip the last one just made.
     * Always true when FEED_ONLY_AT_SPEED is false; with no wheel to measure, true while spinning.
     */
    public boolean readyToFeed() {
        if (!FEED_ONLY_AT_SPEED) {
            return true;
        }
        if (noWheel()) {
            return spinning;
        }
        return spinning && !encoderFault && TARGET_RPM > 0
                && Math.abs(avgRpm - TARGET_RPM) <= FEED_RPM_TOLERANCE
                && TARGET_RPM - measuredRpm < DIP_RPM;
    }

    /**
     * Should the feed run this loop? Call once per loop with whether feeding is wanted (shoot
     * button held, auto feeding). True when readyToFeed(), or when it has waited
     * FEED_WAIT_TIMEOUT_MS since feeding was first wanted or since the last ball's dip began.
     * No timeout while spinning up: until the wheel has reached speed once since it was turned
     * on, the feed waits for it (a ball into a half-speed wheel is wasted).
     */
    public boolean feedAllowed(boolean wanted) {
        boolean dip = !noWheel() && spinning && TARGET_RPM - measuredRpm >= DIP_RPM;
        boolean newDip = dip && !lastFeedDip;
        lastFeedDip = dip;
        if (!wanted) {
            feedWaiting = false;
            feedForced = false;
            return false;
        }
        if (readyToFeed()) {
            feedWaiting = false;
            feedForced = false;
            return true;
        }
        if (!feedWaiting || newDip || !reachedSpeed) {   // first loop held, a ball just hit the wheel, or still spinning up
            feedWaiting = true;
            feedWaitTimer.reset();
        }
        boolean forced = feedWaitTimer.milliseconds() >= FEED_WAIT_TIMEOUT_MS;
        if (forced && !feedForced) {
            feedForcedCount++;
        }
        feedForced = forced;
        return forced;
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

        measuredRpm = readRpm();
        averageTicks();
        if (!spinning || encoderFault) {
            reachedSpeed = false;
        } else if (noWheel() || Math.abs(avgRpm - TARGET_RPM) <= FEED_RPM_TOLERANCE) {
            reachedSpeed = true;
        }
        double rpm = measuredRpm;
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        windupCut = 0;
        if (!spinning || TARGET_RPM <= 0 || noWheel() || encoderFault) {
            power = 0;
            integral = 0;
            powerMaxed = false;
            boosting = false;
            steadyKnown = false;
            inDip = false;
        } else {
            double feedforward = (KV * TARGET_RPM + KS) * NOMINAL_VOLTS / volts;
            double error = TARGET_RPM - rpm;
            limitWindup(error);
            // Recovery boost: once the wheel has been at speed, a dip of more than BOOST_BELOW_RPM
            // (a ball went through) gets full power until it's back, instead of the ~0.55 the
            // controller alone gives.
            boosting = BOOST_BELOW_RPM > 0 && reachedSpeed && error > BOOST_BELOW_RPM;
            double unclipped = feedforward + KP * error + KI * integral;
            // Integrate only while it can help: not while the power is already flat out in the
            // direction the error wants (that would wind up and overshoot later), nor while boosting.
            boolean saturated = boosting || (unclipped >= MAX_POWER && error > 0) || (unclipped <= 0 && error < 0);
            if (!saturated && KI > 0) {
                integral += error * dt;
                integral = Range.clip(integral, -MAX_I_POWER / KI, MAX_I_POWER / KI);
            }
            power = boosting ? MAX_POWER : Range.clip(feedforward + KP * error + KI * integral, 0, MAX_POWER);
            powerMaxed = !boosting && power >= MAX_POWER && error > 50;   // well short, not reading noise

            // Driven forward but reading backwards: wrong encoder cable/direction. Stop at once,
            // or the controller would push harder and harder to "catch up".
            if (rpm < -100) {
                encoderFault = true;
                faultReason = "'" + MOTOR_NAME + "' reads BACKWARDS (" + Math.round(rpm)
                        + " RPM) -- flip REVERSED, or the encoder cable is in the wrong port";
                power = 0;
            }
            // Driven hard but not turning: the encoder cable is probably out. Stop, don't run away.
            if (power < 0.5 || Math.abs(rpm) > 100) {
                stalledTimer.reset();
            } else if (stalledTimer.seconds() > 1.5) {
                encoderFault = true;
                faultReason = "'" + MOTOR_NAME + "' reads " + Math.round(rpm)
                        + " RPM at power " + Math.round(power * 100) / 100.0
                        + " -- check the motor and its encoder cable";
                power = 0;
            }
        }

        if (motor != null) {
            motor.setPower(power);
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
                + "  (fast " + Math.round(measuredRpm) + ")");
        // To find TICKS_PER_REV: flywheel off, turn it 10 turns by hand, change / 10.
        dashboard.addData("Encoder ticks", ticks(motor)
                + "  (TICKS_PER_REV now " + TICKS_PER_REV + ")");
        dashboard.addData("Power / battery", Math.round(power * 100) / 100.0 + " / " + Math.round(volts * 10) / 10.0 + " V"
                + (KI > 0 ? "  (integral " + Math.round(KI * integral * 100) / 100.0 + ")" : ""));
        dashboard.addData("Anti-windup", !ANTI_WINDUP ? "OFF" : windupCuts == 0 ? "on, no cuts yet"
                : "on, " + windupCuts + " cuts, last took off " + Math.round(lastWindupCut * 1000) / 1000.0 + " power");
        if (powerMaxed) {
            dashboard.addData("POWER MAXED", "full power and still " + Math.round(TARGET_RPM - measuredRpm)
                    + " RPM slow: friction (hood?) or a weak motor -- settings can't fix this");
        }
        dashboard.addData("REVERSED (used at INIT)", reversedUsed);
        dashboard.addData("Ready to fire", atSpeed());
        dashboard.addData("Feed", !FEED_ONLY_AT_SPEED ? "any speed (FEED_ONLY_AT_SPEED off)"
                : readyToFeed() ? "allowed" : feedForced ? "FORCED: waited " + Math.round(FEED_WAIT_TIMEOUT_MS) + " ms"
                : "HELD: flywheel not within " + Math.round(FEED_RPM_TOLERANCE) + " RPM");
        if (feedForcedCount > 0) {
            dashboard.addData("Feed timeouts", feedForcedCount + " (fed without the flywheel at speed)");
        }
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
        recorder.put("shooter_at_speed", !noWheel() && spinning && !encoderFault
                && Math.abs(avgRpm - TARGET_RPM) < RPM_TOLERANCE);
        recorder.put("shooter_power", power);
        recorder.put("shooter_i_power", KI * integral);
        recorder.put("shooter_windup_cut", windupCut);
        recorder.put("shooter_power_maxed", powerMaxed);
        recorder.put("shooter_boost", boosting);
        recorder.put("shooter_encoder_fault", encoderFault);
        if (encoderFault != recordedFault) {
            recorder.event(encoderFault ? "SHOOTER ENCODER FAULT: " + faultReason : "shooter encoder fault cleared");
            recordedFault = encoderFault;
        }
        recorder.put("shooter_fire_requested", fireRequested);
        recorder.put("shooter_ready_to_feed", readyToFeed());
        recorder.put("shooter_feed_forced", feedForced);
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
