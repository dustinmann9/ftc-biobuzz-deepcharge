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
 * Shooter: ONE flywheel motor, "shooterBottom" (shooterTop was taken off the robot; nothing
 * looks for it any more). An optional gate servo can hold balls back.
 *
 * Speed control, reading this motor's own encoder:
 *
 *   power = (KV * targetRPM + KS) * NOMINAL_VOLTS / battery  +  KP * (targetRPM - actualRPM)
 *
 * The flywheel NEVER stops by itself. If the encoder reading looks wrong -- about 0 RPM while
 * being driven hard (encoder cable out), or backwards (cable in the wrong port) -- it keeps
 * running on the first part only (battery-adjusted feedforward, no KP), and the dashboard
 * says "NO ENCODER READING". It goes back to full speed control by itself as soon as the
 * reading looks right again. Only D-pad Down (or the OpMode ending) turns it off.
 *
 * REVERSED = true is the direction shooterBottom used when there were two motors. If the
 * flywheel now spins the wrong way (balls not shot out), flip REVERSED.
 *
 * Tuning (Panels > Configurables > Shooter, flywheel spinning, no balls):
 *   1. KP = 0. Adjust KV until actual RPM is close to TARGET_RPM (raise KV if it's slow).
 *      With one motor instead of two, KV will probably need to go UP.
 *   2. Raise KP until it recovers quickly after a shot, without the RPM bouncing.
 *   3. Send the numbers to be saved -- Panels edits are not kept.
 */
@Configurable
public class Shooter implements Subsystem {

    public static boolean ENABLED = true;
    public static String MOTOR_NAME = "shooterBottom";
    /** Flip if the flywheel spins backwards (balls not shot out). */
    public static boolean REVERSED = true;
    /** Encoder ticks per motor output revolution. goBILDA 5202/5203 bare (6000 RPM) = 28. */
    public static double TICKS_PER_REV = 28;

    // Live-editable in Panels.
    public static double TARGET_RPM = 2550;
    /** Power per RPM at NOMINAL_VOLTS. ~1 / free speed: 6000 RPM motor -> about 0.00017. */
    public static double KV = 0.00017;
    /** Extra power to overcome friction. */
    public static double KS = 0.02;
    /** Power per RPM of error -- how hard it pushes to catch up after a shot. */
    public static double KP = 0.0004;
    /**
     * Integral: keeps adding power while the wheel stays under target, so it reaches the target
     * whatever the battery or drag (feedforward + KP alone settles short). 0 = off, as before;
     * Dustin's auto helper (dustin/auto/AutoShotDm) turns it on during the autos with his
     * ShooterDm's tuned value. Only builds within I_ZONE_RPM of the target (not the whole
     * spin-up), never adds more than MAX_I_POWER, and after a shot's dip it goes back to what it
     * was before the shot (ANTI_WINDUP), so the wheel doesn't overshoot.
     */
    public static double KI = 0;
    public static double MAX_I_POWER = 0.4;
    public static double I_ZONE_RPM = 300;
    public static boolean ANTI_WINDUP = true;
    /** Further below target than this = a dip (a ball went through), for ANTI_WINDUP. */
    public static double DIP_RPM = 75;
    /** Within DIP_RPM this long = steady: its integral is the one to go back to after a dip. ms */
    public static double STEADY_MS = 300;
    public static double NOMINAL_VOLTS = 12.0;
    public static double MAX_POWER = 1.0;
    /** How close counts as "at speed". */
    public static double RPM_TOLERANCE = 10;
    /**
     * Encoder looks wrong after this long reading under 100 RPM while spinning (seconds).
     * Then it runs without KP -- it does NOT stop.
     */
    public static double NO_READING_SEC = 1.5;

    /** false = no gate fitted (the transport alone feeds the wheel). */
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
    private double volts = NOMINAL_VOLTS;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime lowReadingTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime steadyTimer = new ElapsedTime();
    private double integral = 0;        // RPM-seconds of error
    private double steadyIntegral = 0;  // the integral while the wheel was last steady
    private boolean steadyKnown = false;
    private boolean inDip = false;
    /** true while the encoder reading can't be trusted: feedforward only, no KP. */
    private boolean noReading = false;
    private String noReadingReason = "";
    private final boolean reversedUsed = REVERSED;   // what INIT actually used

    public Shooter(HardwareMap hardwareMap) {
        motor = ENABLED ? hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAME) : null;
        if (motor != null) {
            motor.setDirection(REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            // Power is computed here, not by the hub; the encoder still counts in this mode.
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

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
            status = "active, one motor '" + MOTOR_NAME + "'" + (USE_GATE ? " (gate)" : " (fed by transport)");
        }
    }

    public void setSpinning(boolean spinning) {
        if (spinning && !this.spinning) {
            lowReadingTimer.reset();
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

    /** Measured flywheel speed (the motor's encoder), or 0 if the motor is missing. */
    public double getRPM() {
        return motor == null ? 0 : motor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    /** The motor's encoder count (for averaging speed over time), or 0 if it's missing. */
    public long getEncoderPosition() {
        return motor == null ? 0 : motor.getCurrentPosition();
    }

    /** true if the flywheel motor was found in the robot config. */
    public boolean hasMotor() {
        return motor != null;
    }

    /** true while the encoder reading looks wrong and the flywheel runs on feedforward only. */
    public boolean hasNoReading() {
        return noReading;
    }

    public boolean atSpeed() {
        if (motor == null || noReading) {
            return spinning;   // can't measure: pretend, so the controls stay usable
        }
        return spinning && Math.abs(getRPM() - TARGET_RPM) < RPM_TOLERANCE;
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

    /**
     * ANTI_WINDUP: remember the integral while the wheel is steady; when a dip has climbed back
     * to the target, take back whatever the integral gained during the dip (else it overshoots).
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

    /** Power the integral adds right now (0 while KI is 0). */
    public double getIntegralPower() {
        return KI * integral;
    }

    /** Power sent to the flywheel motor last loop, 0-1. */
    public double getPower() {
        return power;
    }

    /** Battery voltage as last read (every 250 ms), volts. */
    public double getVolts() {
        return volts;
    }

    @Override
    public void update() {
        if (battery != null && voltageTimer.milliseconds() > 250) {
            volts = Math.max(8, battery.getVoltage());   // ignore glitchy low readings
            voltageTimer.reset();
        }

        double rpm = getRPM();
        if (!spinning || TARGET_RPM <= 0 || motor == null) {
            power = 0;
            noReading = false;
            lowReadingTimer.reset();
            integral = 0;
            steadyKnown = false;
            inDip = false;
            loopTimer.reset();
        } else {
            double feedforward = (KV * TARGET_RPM + KS) * NOMINAL_VOLTS / volts;

            // Is the encoder reading believable? Backwards, or ~0 while driven hard, is not.
            if (rpm < -100) {
                noReading = true;
                noReadingReason = "reads BACKWARDS (" + Math.round(rpm) + " RPM): encoder cable in the wrong port?";
            } else if (TARGET_RPM > 300 && Math.abs(rpm) < 100) {
                // A powered flywheel is well past 100 RPM within NO_READING_SEC.
                if (lowReadingTimer.seconds() > NO_READING_SEC) {
                    noReading = true;
                    noReadingReason = "reads ~0 RPM: encoder cable not plugged in?";
                }
            } else {
                lowReadingTimer.reset();
                if (rpm > 100) {
                    noReading = false;   // reading looks right again: back to full control
                }
            }

            double error = TARGET_RPM - rpm;
            double correction = 0;
            if (!noReading) {
                double dt = Math.min(loopTimer.seconds(), 0.1);
                limitWindup(error);
                // Integrate only near the target (not the whole spin-up from 0), and not while
                // the power is already flat out the way the error wants.
                if (KI > 0 && Math.abs(error) < I_ZONE_RPM) {
                    double unclipped = feedforward + KP * error + KI * integral;
                    boolean saturated = (unclipped >= MAX_POWER && error > 0) || (unclipped <= 0 && error < 0);
                    if (!saturated) {
                        integral = Range.clip(integral + error * dt, -MAX_I_POWER / KI, MAX_I_POWER / KI);
                    }
                }
                correction = KP * error + KI * integral;
            }
            loopTimer.reset();
            power = Range.clip(feedforward + correction, 0, MAX_POWER);
        }

        if (motor != null) {
            motor.setPower(power);
        }
        if (gate != null) {
            gate.setPower(isGateOpen() ? GATE_FEED_POWER : 0);
        }
    }

    @Override
    public void report(Dashboard dashboard) {
        dashboard.section("SHOOTER");
        dashboard.addData("Shooter", (spinning ? "SPINNING" : "OFF") + "  [" + status + "]");
        if (noReading) {
            dashboard.addData("NO ENCODER READING", "'" + MOTOR_NAME + "' " + noReadingReason
                    + " Still running, on battery-adjusted power only (no KP).");
        }
        dashboard.addData("RPM (actual / target)", Math.round(getRPM()) + " / " + Math.round(TARGET_RPM));
        dashboard.addData("Power / battery", Math.round(power * 100) / 100.0 + " / " + Math.round(volts * 10) / 10.0 + " V");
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
