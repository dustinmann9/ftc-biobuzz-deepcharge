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
 * Transport: two continuous-rotation servos that carry pieces from the intake into the
 * flywheel. Configure them on the Driver Station as "Continuous Rotation Servo", NOT "Servo".
 *
 * Set each side so both push balls toward the shooter (new robot: neither reversed; the old
 * robot had both REVERSED).
 * If pieces get pushed the wrong way by one side, flip that side's REVERSED flag.
 *
 * STAGE 2 MOTOR (2026-12-19 test): the flywheel-side stage can be a motor instead of the
 * transportRight servo. If the robot configuration has a motor named STAGE2_MOTOR_NAME
 * ("transport2"), it runs the right side with the MOTOR_* powers; otherwise the transportRight
 * servo is used as before. Nothing else changes: "right" below means whichever one is fitted.
 *
 * Missing servos are reported on the dashboard, never a crash.
 */
@Configurable
public class TransportDm implements SubsystemDm {

    public static boolean ENABLED = true;
    public static String LEFT_NAME = "transportLeft";
    public static String RIGHT_NAME = "transportRight";
    public static boolean LEFT_REVERSED = true;   // replacement servo (2026-11-25) turns the other way
    public static boolean RIGHT_REVERSED = false;

    /** The flywheel-side stage as a motor; used instead of RIGHT_NAME when it's in the config. */
    public static String STAGE2_MOTOR_NAME = "transport2";
    /** Flip if the motor pushes balls away from the flywheel. */
    public static boolean STAGE2_MOTOR_REVERSED = true;    // 2026-12-19: FORWARD pushed balls away from the flywheel
    public static double MOTOR_FEED_POWER = 1.0;
    public static double MOTOR_REVERSE_POWER = -1.0;

    public static double FEED_POWER = 1.0;
    public static double REVERSE_POWER = -1.0;
    /**
     * true = also run while the intake is on, carrying balls up to the closed shooter gate,
     * where they wait. Right for a robot WITH a gate.
     * false = only run while firing (and ejecting). Use this if there is NO gate, otherwise
     * balls are shot as soon as they're picked up.
     */
    public static boolean RUN_WITH_INTAKE = false;   // this robot has no gate

    public enum State { OFF, FEED, REVERSE }

    private final CRServo left;
    private final DcMotorSimple right;      // the stage 2 motor, or the transportRight servo
    private final boolean rightIsMotor;
    private final String status;
    private State state = State.OFF;        // left side (and both, when set with setState)
    private State rightState = State.OFF;
    private boolean rightStopped = false;
    private final boolean leftReversedUsed = LEFT_REVERSED;    // what INIT actually used
    private final boolean rightReversedUsed = RIGHT_REVERSED;

    public TransportDm(HardwareMap hardwareMap) {
        left = ENABLED ? HardwareDm.get(hardwareMap, CRServo.class, LEFT_NAME, s -> s.setDirection(
                LEFT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD)) : null;
        DcMotorEx motor = ENABLED ? HardwareDm.get(hardwareMap, DcMotorEx.class, STAGE2_MOTOR_NAME, m -> {
            m.setDirection(STAGE2_MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }) : null;
        rightIsMotor = motor != null;
        right = rightIsMotor ? motor : ENABLED ? HardwareDm.get(hardwareMap, CRServo.class, RIGHT_NAME, s -> s.setDirection(
                RIGHT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD)) : null;

        if (!ENABLED) {
            status = "disabled";
        } else if (left == null || right == null) {
            status = "MISSING" + (left == null ? " '" + LEFT_NAME + "'" : "")
                    + (right == null ? " '" + STAGE2_MOTOR_NAME + "' or '" + RIGHT_NAME + "'" : "") + " in robot config";
        } else {
            status = rightIsMotor ? "active, stage 2 = motor '" + STAGE2_MOTOR_NAME + "'" : "active";
        }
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
     * true = the right servo stays still whatever the state, so balls wait in the transport
     * (used by auto while the flywheel spins up). TeleOp never sets this.
     */
    public void setRightStopped(boolean stopped) {
        this.rightStopped = stopped;
    }

    @Override
    public void update() {
        if (left != null) {
            left.setPower(powerFor(state));
        }
        if (right != null) {
            right.setPower(rightStopped ? 0 : rightPowerFor(rightState));
        }
    }

    private static double powerFor(State state) {
        switch (state) {
            case FEED:    return FEED_POWER;
            case REVERSE: return REVERSE_POWER;
            default:      return 0;
        }
    }

    /** The right side's power: the MOTOR_* powers when it's the stage 2 motor. */
    private double rightPowerFor(State state) {
        if (!rightIsMotor) {
            return powerFor(state);
        }
        switch (state) {
            case FEED:    return MOTOR_FEED_POWER;
            case REVERSE: return MOTOR_REVERSE_POWER;
            default:      return 0;
        }
    }

    @Override
    public void report(DashboardDm dashboard) {
        dashboard.section("TRANSPORT");
        dashboard.addData("Transport L / R", state + " / " + (rightStopped ? "held" : rightState) + "  [" + status + "]");
        dashboard.addData("LEFT / RIGHT_REVERSED (used at INIT)", leftReversedUsed + " / " + rightReversedUsed);
    }

    @Override
    public void record(MatchRecorderDm recorder) {
        recorder.put("transport_left", state);
        recorder.put("transport_right", rightStopped ? "HELD" : rightState);
    }

    @Override
    public void stop() {
        state = State.OFF;
        rightState = State.OFF;
        rightStopped = false;
        update();
    }
}
