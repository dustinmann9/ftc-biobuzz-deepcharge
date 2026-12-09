package org.firstinspires.ftc.teamcode.dustin.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.HardwareDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;

/**
 * Transport: two sides that carry pieces from the intake into the flywheel. transportLeft
 * carries balls in (they wait at the shooting gate); transportRight pushes them into the
 * flywheel.
 *
 * EACH SIDE MAY BE A MOTOR OR A CONTINUOUS-ROTATION SERVO: whatever the robot configuration
 * says under that name. A motor is looked for first, then a servo. So swapping a side to a motor
 * needs no code change, only the configuration: delete the "Continuous Rotation Servo" named
 * transportLeft (or transportRight) and add a motor with the same name.
 *
 *   servo: FEED_POWER / REVERSE_POWER (full power), direction LEFT_ / RIGHT_REVERSED
 *   motor: LEFT_ / RIGHT_MOTOR_POWER (start low: a 1150 RPM motor at full power is far faster
 *          than the servos), reverse at the same power, direction LEFT_ / RIGHT_MOTOR_REVERSED,
 *          brakes when stopped (holds the balls at the gate)
 *
 * A motor on transportLeft pushes against the balls waiting at the gate, like the servo that
 * burned out did. Keep LEFT_MOTOR_POWER low; transport_left_tps in the recording shows whether
 * it is stalled (about 0 while FEED).
 *
 * Missing parts are reported on the dashboard, never a crash.
 */
@Configurable
public class TransportDm implements SubsystemDm {

    public static boolean ENABLED = true;
    public static String LEFT_NAME = "transportLeft";
    public static String RIGHT_NAME = "transportRight";
    public static boolean LEFT_REVERSED = true;   // replacement servo (2026-11-25) turns the other way
    public static boolean RIGHT_REVERSED = false;

    /** Servo sides. */
    public static double FEED_POWER = 1.0;
    public static double REVERSE_POWER = -1.0;

    /** Motor sides: power while feeding; reversing uses the same power backwards. */
    public static double LEFT_MOTOR_POWER = 0.3;
    public static double RIGHT_MOTOR_POWER = 0.3;
    /** Motor sides: flip if that side pushes balls the wrong way. */
    public static boolean LEFT_MOTOR_REVERSED = false;
    public static boolean RIGHT_MOTOR_REVERSED = false;

    /**
     * true = also run while the intake is on, carrying balls up to the closed shooter gate,
     * where they wait. Right for a robot WITH a gate.
     * false = only run while firing (and ejecting). Use this if there is NO gate, otherwise
     * balls are shot as soon as they're picked up.
     */
    public static boolean RUN_WITH_INTAKE = false;   // this robot has no gate

    public enum State { OFF, FEED, REVERSE }

    private final DcMotorSimple left;    // a DcMotorEx or a CRServo; null if missing
    private final DcMotorSimple right;
    private final boolean leftIsMotor, rightIsMotor;
    private final String status;
    private State state = State.OFF;        // left side (and both, when set with setState)
    private State rightState = State.OFF;
    private boolean rightStopped = false;
    private final String leftDirectionUsed, rightDirectionUsed;   // what INIT actually used

    public TransportDm(HardwareMap hardwareMap) {
        left = ENABLED ? open(hardwareMap, LEFT_NAME, LEFT_REVERSED, LEFT_MOTOR_REVERSED) : null;
        right = ENABLED ? open(hardwareMap, RIGHT_NAME, RIGHT_REVERSED, RIGHT_MOTOR_REVERSED) : null;
        leftIsMotor = left instanceof DcMotor;
        rightIsMotor = right instanceof DcMotor;
        leftDirectionUsed = leftIsMotor ? "motor " + LEFT_MOTOR_REVERSED : "servo " + LEFT_REVERSED;
        rightDirectionUsed = rightIsMotor ? "motor " + RIGHT_MOTOR_REVERSED : "servo " + RIGHT_REVERSED;

        if (!ENABLED) {
            status = "disabled";
        } else if (left == null || right == null) {
            status = "MISSING" + (left == null ? " '" + LEFT_NAME + "'" : "")
                    + (right == null ? " '" + RIGHT_NAME + "'" : "") + " in robot config";
        } else {
            status = "active";
        }
    }

    /** The motor by this name if there is one, else the CR servo, else null. */
    private static DcMotorSimple open(HardwareMap hardwareMap, String name, boolean servoReversed,
                                      boolean motorReversed) {
        DcMotorEx motor = HardwareDm.get(hardwareMap, DcMotorEx.class, name, m -> {
            m.setDirection(motorReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power; the encoder still counts
        });
        if (motor != null) {
            return motor;
        }
        return HardwareDm.get(hardwareMap, CRServo.class, name, s -> s.setDirection(
                servoReversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD));
    }

    /** Both sides the same. */
    public void setState(State state) {
        this.state = state;
        this.rightState = state;
    }

    /** Each side on its own, e.g. left carrying balls in while right only feeds the shooter. */
    public void setSides(State left, State right) {
        this.state = left;
        this.rightState = right;
    }

    public State getState() {
        return state;
    }

    /**
     * true = the right side stays still whatever the state, so balls wait in the transport
     * (used by auto while the flywheel spins up). TeleOp never sets this.
     */
    public void setRightStopped(boolean stopped) {
        this.rightStopped = stopped;
    }

    @Override
    public void update() {
        if (left != null) {
            left.setPower(powerFor(state, leftIsMotor, LEFT_MOTOR_POWER));
        }
        if (right != null) {
            right.setPower(rightStopped ? 0 : powerFor(rightState, rightIsMotor, RIGHT_MOTOR_POWER));
        }
    }

    private static double powerFor(State state, boolean isMotor, double motorPower) {
        switch (state) {
            case FEED:    return isMotor ? motorPower : FEED_POWER;
            case REVERSE: return isMotor ? -motorPower : REVERSE_POWER;
            default:      return 0;
        }
    }

    /** Encoder ticks per second of a motor side; NaN for a servo or a missing part. */
    private static double ticksPerSecond(DcMotorSimple side) {
        if (!(side instanceof DcMotorEx)) {
            return Double.NaN;
        }
        try {
            return ((DcMotorEx) side).getVelocity();
        } catch (RuntimeException error) {
            return Double.NaN;
        }
    }

    private static String kind(DcMotorSimple side, boolean isMotor) {
        return side == null ? "missing" : isMotor ? "motor" : "servo";
    }

    @Override
    public void report(DashboardDm dashboard) {
        dashboard.section("TRANSPORT");
        dashboard.addData("Transport L / R", state + " / " + (rightStopped ? "held" : rightState) + "  [" + status + "]");
        dashboard.addData("Left / right is a", kind(left, leftIsMotor) + " / " + kind(right, rightIsMotor));
        dashboard.addData("Direction reversed L / R (used at INIT)", leftDirectionUsed + " / " + rightDirectionUsed);
        if (leftIsMotor || rightIsMotor) {
            dashboard.addData("Motor encoder L / R (ticks/s)",
                    Math.round(ticksPerSecond(left)) + " / " + Math.round(ticksPerSecond(right)));
        }
    }

    @Override
    public void record(MatchRecorderDm recorder) {
        recorder.put("transport_left", state);
        recorder.put("transport_right", rightStopped ? "HELD" : rightState);
        recorder.put("transport_left_kind", kind(left, leftIsMotor));
        recorder.put("transport_right_kind", kind(right, rightIsMotor));
        recorder.put("transport_left_tps", leftIsMotor ? ticksPerSecond(left) : null);
        recorder.put("transport_right_tps", rightIsMotor ? ticksPerSecond(right) : null);
    }

    @Override
    public void stop() {
        state = State.OFF;
        rightState = State.OFF;
        rightStopped = false;
        update();
    }
}
