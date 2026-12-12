package org.firstinspires.ftc.teamcode.dustin.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

/**
 * Ends a drive early when the robot is pushing but not getting anywhere: the drive motors are
 * being driven (average |power| at least MIN_POWER) while odometry has moved less than MOVE_IN
 * and turned less than TURN_DEG for STALL_MS. Typical case: at a flower the robot is as far in
 * as it can go, but the path's end point is a little further, so Pedro keeps pushing until the
 * path timeout. With this the auto leaves after STALL_MS instead.
 *
 * Use in Raj's autos: stall.drive(follow(follower, path), PATH_TIMEOUT_MS, () -> step), which also
 * logs how every drive ended ("auto drive '<step>': reached the end / TIMEOUT / STALLED").
 * Every early exit is logged: "auto drive stalled: <step> ...". ENABLED = false: drives end only
 * at the path's end or its timeout, as before.
 */
@Configurable
public class DriveStallDm {

    public static boolean ENABLED = true;
    /** Average |drive motor power| that counts as "the wheels are being driven". */
    public static double MIN_POWER = 0.08;   // 0.15 never caught the flower pushes (2026-12-11 20:02); Pedro eases off near the end
    /** Moving less than this ... inches */
    public static double MOVE_IN = 0.5;
    /** ... and turning less than this ... degrees */
    public static double TURN_DEG = 2;
    /** ... for this long while driven = stalled, ms. */
    public static double STALL_MS = 500;

    public static String[] MOTOR_NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};

    private final Follower follower;
    private final List<DcMotor> motors = new ArrayList<>();

    private Pose anchor;
    private long anchorNanos;
    private long startNanos;
    private long driveStartNanos;
    private boolean stalledOut;

    public DriveStallDm(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
        for (String name : MOTOR_NAMES) {
            DcMotor motor = hardwareMap.tryGet(DcMotor.class, name);
            if (motor != null) {
                motors.add(motor);
            }
        }
    }

    /**
     * A drive with both exits: race(follow, timeout, stall), then one log line saying how it
     * ended -- "reached the end", "TIMEOUT" or "STALLED" -- with how long it took and the drive
     * power at that moment (to tune MIN_POWER if pushing at a flower isn't caught).
     */
    public Command drive(Command follow, double timeoutMs, Supplier<String> step) {
        return sequential(
                instant(() -> {
                    stalledOut = false;
                    driveStartNanos = System.nanoTime();
                }),
                race(follow, waitMs(timeoutMs), watch(step)),
                instant(() -> {
                    double s = (System.nanoTime() - driveStartNanos) / 1e9;
                    String how = stalledOut ? "STALLED" : s * 1000 >= timeoutMs - 30 ? "TIMEOUT" : "reached the end";
                    LogDm.info("auto drive '%s': %s after %.1f s (power %.2f, moved %.1f in in the last %.0f ms)",
                            step.get(), how, s, averagePower(), movedSinceAnchor(), (System.nanoTime() - anchorNanos) / 1e6);
                }));
    }

    /** Finishes when the robot stalls (never, while ENABLED is false). Race it with the drive. */
    public Command watch(Supplier<String> name) {
        return sequential(
                instant(() -> {
                    startNanos = System.nanoTime();
                    restart(startNanos);
                }),
                waitUntil(this::stalled),
                instant(() -> {
                    stalledOut = true;
                    LogDm.info("auto drive stalled: %s, pushing (power %.2f) but moved < %.1f in"
                                    + " for %.0f ms; leaving after %.1f s", name.get(), averagePower(), MOVE_IN, STALL_MS,
                            (System.nanoTime() - startNanos) / 1e9);
                }));
    }

    private double movedSinceAnchor() {
        Pose pose = follower.pose();
        return anchor == null ? 0 : Math.hypot(pose.x() - anchor.x(), pose.y() - anchor.y());
    }

    private void restart(long now) {
        anchor = follower.pose();
        anchorNanos = now;
    }

    private boolean stalled() {
        if (!ENABLED || motors.isEmpty()) {
            return false;
        }
        long now = System.nanoTime();
        Pose pose = follower.pose();
        double moved = Math.hypot(pose.x() - anchor.x(), pose.y() - anchor.y());
        double turned = Math.abs(Math.toDegrees(Math.atan2(Math.sin(pose.heading() - anchor.heading()),
                Math.cos(pose.heading() - anchor.heading()))));
        if (moved >= MOVE_IN || turned >= TURN_DEG || averagePower() < MIN_POWER) {
            restart(now);   // moving, or not really pushing: start the clock again
            return false;
        }
        return (now - anchorNanos) / 1e6 >= STALL_MS;
    }

    private double averagePower() {
        double sum = 0;
        for (DcMotor motor : motors) {
            sum += Math.abs(motor.getPower());
        }
        return motors.isEmpty() ? 0 : sum / motors.size();
    }
}
