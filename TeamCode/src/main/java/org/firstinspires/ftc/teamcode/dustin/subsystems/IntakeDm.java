package org.firstinspires.ftc.teamcode.dustin.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.HardwareDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;

/**
 * Intake: one motor, plus an optional second one (e.g. a top and bottom roller).
 *
 * Devices are looked up with tryGet(), so a robot without an intake still runs -- the
 * dashboard shows MISSING instead of crashing. That lets the same code run on every robot.
 * The second motor is optional: if "intake2" isn't in the config it is simply not used.
 *
 * Names must match the Driver Station robot configuration exactly (case-sensitive).
 */
@Configurable
public class IntakeDm implements SubsystemDm {

    /** Read once at init. false = never touch the hardware (pure placeholder). */
    public static boolean ENABLED = true;
    public static String MOTOR_NAME = "intake";
    public static String MOTOR_2_NAME = "intake2";
    public static boolean REVERSED = true;    // checked in Port Finder on the new robot
    public static boolean REVERSED_2 = false;

    // Live-editable in Panels.
    public static double INTAKE_POWER = 0.55;   // 0.6 was too fast (club, 2026-12-05)
    public static double EJECT_POWER = -1.0;

    public enum State { OFF, INTAKE, EJECT }

    private final DcMotorEx motor;    // null if missing
    private final DcMotorEx motor2;   // null if missing or not fitted
    private final String status;
    private State state = State.OFF;
    /** Power used for INTAKE; NaN = INTAKE_POWER. Autos set their own. */
    private double intakePower = Double.NaN;
    private final boolean reversedUsed = REVERSED;   // what INIT actually used
    private double power = 0;
    /** The intake encoder's speed as of the last update(), ticks per second (NaN = can't read). */
    private double ticksPerSec = Double.NaN;

    public IntakeDm(HardwareMap hardwareMap) {
        motor = ENABLED ? HardwareDm.get(hardwareMap, DcMotorEx.class, MOTOR_NAME, m -> setUp(m, REVERSED)) : null;
        motor2 = ENABLED ? HardwareDm.get(hardwareMap, DcMotorEx.class, MOTOR_2_NAME, m -> setUp(m, REVERSED_2)) : null;

        if (!ENABLED) {
            status = "disabled";
        } else if (motor == null) {
            status = "MISSING '" + MOTOR_NAME + "' in robot config";
        } else {
            status = motor2 == null ? "active (1 motor)" : "active (2 motors)";
        }
    }

    private static void setUp(DcMotorEx m, boolean reversed) {
        if (m == null) {
            return;
        }
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setState(State state) {
        this.state = state;
    }

    public State getState() {
        return state;
    }

    /** Run INTAKE at this power instead of INTAKE_POWER (autos use a gentler speed). */
    public void setIntakePower(double power) {
        this.intakePower = power;
    }

    @Override
    public void update() {
        switch (state) {
            case INTAKE: power = Double.isNaN(intakePower) ? INTAKE_POWER : intakePower; break;
            case EJECT:  power = EJECT_POWER;  break;
            default:     power = 0;            break;
        }
        if (motor != null) {
            motor.setPower(power);
            // Is there an encoder? A cable in gives a speed while it runs; none reads 0.
            try {
                ticksPerSec = motor.getVelocity();
            } catch (RuntimeException error) {
                ticksPerSec = Double.NaN;
            }
        }
        if (motor2 != null) {
            motor2.setPower(power);
        }
    }

    @Override
    public void report(DashboardDm dashboard) {
        dashboard.section("INTAKE");
        dashboard.addData("Intake", state + "  [" + status + "]");
        dashboard.addData("Intake REVERSED (used at INIT)", reversedUsed);
        dashboard.addData("Intake power / encoder", Math.round(power * 100) / 100.0 + " / "
                + (Double.isNaN(ticksPerSec) ? "--" : Math.round(ticksPerSec) + " ticks/s")
                + (power != 0 && ticksPerSec == 0 ? "  (0 while running: no encoder cable)" : ""));
    }

    @Override
    public void record(MatchRecorderDm recorder) {
        recorder.put("intake", state);
        recorder.put("intake_power", power);
        recorder.put("intake_ticks_per_s", ticksPerSec);
    }

    @Override
    public void stop() {
        state = State.OFF;
        update();
    }
}
