package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.lib.Dashboard;

/**
 * Shooter: ONE flywheel motor, configured as "shooterBottom" (Control Hub motor port 3, encoder
 * in encoder port 3). An optional gate servo can hold balls back.
 *
 * One speed controller reads the motor's encoder and sets its power:
 *
 *   power = (KV * targetRPM + KS) * NOMINAL_VOLTS / battery  +  KP * (targetRPM - actualRPM)
 *           +  KI * integral   (limited after each shot by ANTI_WINDUP)
 *
 * History: there used to be two motors ("shooterTop" + "shooterBottom") geared together. The
 * robot has had only the one on shooterBottom since late November 2026; this class read only
 * shooterTop's (empty) encoder, saw 0 RPM, pushed full power and stopped with ENCODER FAULT
 * after 1.5 s. The second motor was removed from the code on 2026-12-09. The config name stays
 * "shooterBottom" so the robot configuration doesn't have to change.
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
public class Shooter implements Subsystem {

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
     * Power per RPM at NOMINAL_VOLTS. Measured 2026-11-22 on this robot (one motor, shooterBottom,
     * hood shaft collar loosened): 84% power at 11.73 V held 4243 RPM -> 0.00019. A free 6000 RPM
     * motor would be about 0.00017; a KV creeping up means something is rubbing.
     */
    public static double KV = 0.00019;
    /** Extra power to overcome friction. */
    public static double KS = 0.02;
    /** Power per RPM of error -- how hard it pushes to catch up after a shot. */
    public static double KP = 0.0004;
    /**
     * Power per RPM-second of error: keeps adding power while the wheel stays slow, so a steady
     * shortfall (friction, one motor instead of two) goes away. Without it the wheel settled
     * ~100 RPM short. 0 = off.
     */
    public static double KI = 0.0003;
    /** The integral term never adds or removes more than this much power. */
    public static double MAX_I_POWER = 0.4;
    /**
     * Anti-windup. A shot drops the wheel a few hundred RPM; the integral builds during the dip,
     * which helps it recover quickly, but would then make it overshoot (2026-12-05: up to +200 RPM
     * for ~2 s). With this on, once the wheel is back up to the target the integral goes back to
     * what it was before the shot. false = no limit.
     */
    public static boolean ANTI_WINDUP = true;
    /** Further below the target than this counts as a dip: a ball went through. */
    public static double DIP_RPM = 75;
    /** The wheel must stay within DIP_RPM this long before its integral counts as "before the shot". */
    public static double STEADY_MS = 300;
    public static double NOMINAL_VOLTS = 12.0;
    public static double MAX_POWER = 1.0;
    /** How close counts as "at speed". */
    public static double RPM_TOLERANCE = 10;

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

    private double power = 0;
    private double integral = 0;          // RPM-seconds of error
    private double steadyIntegral = 0;    // the integral while the wheel was last steady
    private boolean steadyKnown = false;
    private boolean inDip = false;
    private final ElapsedTime steadyTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double measuredRpm = 0;       // this loop's encoder reading
    private double volts = NOMINAL_VOLTS;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime stalledTimer = new ElapsedTime();
    private boolean encoderFault = false;
    private String faultReason = "";
    private final boolean reversedUsed = REVERSED;   // what INIT actually used

    public Shooter(HardwareMap hardwareMap) {
        motor = ENABLED ? hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAME) : null;
        setUp(motor, REVERSED);

        gate = ENABLED && USE_GATE ? hardwareMap.tryGet(CRServo.class, GATE_NAME) : null;
        if (gate != null) {
            gate.setDirection(GATE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }

        VoltageSensor found = null;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            found = sensor;
            break;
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

    /** Measured flywheel speed as of the last update(). */
    public double getRPM() {
        return measuredRpm;
    }

    private boolean noWheel() {
        return motor == null;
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
        return spinning && !encoderFault && Math.abs(getRPM() - TARGET_RPM) < RPM_TOLERANCE;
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
        double rpm = measuredRpm;
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        if (!spinning || TARGET_RPM <= 0 || noWheel() || encoderFault) {
            power = 0;
            integral = 0;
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
        if (gate != null) {
            gate.setPower(isGateOpen() ? GATE_FEED_POWER : 0);
        }
    }

    /**
     * Anti-windup (see ANTI_WINDUP): remember the integral while the wheel is steady; when a dip
     * has climbed back to the target, take back whatever the integral gained during the dip.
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
                    integral = steadyIntegral;
                }
            }
        } else if (steadyTimer.milliseconds() > STEADY_MS) {
            steadyIntegral = integral;
            steadyKnown = true;
        }
    }

    @Override
    public void report(Dashboard dashboard) {
        dashboard.section("SHOOTER");
        dashboard.addData("Shooter", (spinning ? "SPINNING" : "OFF") + "  [" + status + "]");
        if (encoderFault) {
            dashboard.addData("ENCODER FAULT", faultReason + "; flywheel stopped. Fix, then turn it off and on");
        }
        dashboard.addData("RPM (actual / target)", Math.round(measuredRpm) + " / " + Math.round(TARGET_RPM)
                + "  (" + MOTOR_NAME + ")");
        dashboard.addData("Power / battery", Math.round(power * 100) / 100.0 + " / " + Math.round(volts * 10) / 10.0 + " V"
                + (KI > 0 ? "  (integral " + Math.round(KI * integral * 100) / 100.0 + ")" : ""));
        dashboard.addData("REVERSED (used at INIT)", reversedUsed);
        dashboard.addData("Ready to fire", atSpeed());
        if (USE_GATE) {
            dashboard.addData("Gate", gate == null ? "--" : isGateOpen() ? "FEEDING" : "STOPPED");
        }
    }

    @Override
    public void stop() {
        spinning = false;
        fireRequested = false;
        gateTestOpen = false;
        update();
    }
}
