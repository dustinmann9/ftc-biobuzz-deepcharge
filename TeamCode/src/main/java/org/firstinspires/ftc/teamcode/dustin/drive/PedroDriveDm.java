package org.firstinspires.ftc.teamcode.dustin.drive;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.lib.PoseStorageDm;
import org.firstinspires.ftc.teamcode.dustin.drive.ConstantsDm;

/**
 * Normal teleop drive: Pedro's Follower in manual mode. Motor names/directions come from
 * pedro/Constants.java, heading from the Pinpoint.
 *
 * Independent of autonomous by default: it starts at START_X/Y/HEADING, whatever ran before.
 * Turn USE_AUTO_POSE on once the auto is finished, to continue from where auto stopped.
 * (Field-centric driving works either way -- it uses the heading at PLAY, not the pose.)
 *
 * follower.update() sends the motor powers, so update() MUST run every loop -- if it is
 * skipped the motors keep their last power.
 */
@Configurable
public class PedroDriveDm implements DriveTrainDm {

    /** false = ignore auto completely. true = start where the last auto ended (if one ran). */
    public static boolean USE_AUTO_POSE = false;
    /** Where teleop thinks the robot starts when not using the auto pose. Read once at init. */
    public static double START_X = 72;
    public static double START_Y = 72;
    public static double START_HEADING_DEG = 0;

    // The match starts: touching the wall, centered on the up HIVE, facing it. In the frame the
    // Panels field draws: (0,0) bottom-left, +x right, +y up, heading 0 = facing right. Red starts
    // on the bottom wall facing north, blue on the top wall facing south.
    // Raj's autos use the same spots in a frame turned 90 degrees ((0,0) bottom-right, red at
    // (9, 80) heading 0): ours = (144 - his y, his x), heading + 90.
    public static double RED_START_X = 64, RED_START_Y = 9, RED_START_HEADING_DEG = 90;
    public static double BLUE_START_X = 80, BLUE_START_Y = 135, BLUE_START_HEADING_DEG = 270;

    /**
     * A pose change bigger than this in one loop, not made by setPose(), is recorded as a pose
     * jump: a slipping or bouncing odometry pod, a Pinpoint glitch, or a hit. Inches / degrees.
     */
    public static double POSE_JUMP_IN = 6;   // 3 in flagged fast driving (75 in/s at 40 ms loops)
    public static double HEADING_JUMP_DEG = 20;

    private final Follower follower;
    private final String startSource;
    private Pose lastRecordedPose;   // null = don't check the next loop for a jump

    public PedroDriveDm(HardwareMap hardwareMap) {
        follower = ConstantsDm.create(hardwareMap);
        if (USE_AUTO_POSE && PoseStorageDm.hasPose()) {
            follower.setPose(PoseStorageDm.load());
            startSource = "from last auto";
        } else {
            follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
            startSource = USE_AUTO_POSE ? "fixed (no auto pose saved)" : "fixed (auto pose off)";
        }
        PoseStorageDm.clear();
    }

    @Override
    public void drive(double forward, double left, double turn) {
        follower.manual(forward, left, turn);
    }

    /** Pedro holds the pose from the moment the button went down, and pushes back if bumped. */
    @Override
    public void lock(boolean justPressed) {
        if (justPressed) {
            follower.hold(follower.pose());
        }
    }

    @Override
    public double heading() {
        return follower.pose().heading();
    }

    /** Pedro's pose as of the last update(): inches, heading in radians. */
    @Override
    public Pose pose() {
        return follower.pose();
    }

    /** Puts Pedro at the red or blue match start (RED_START_* / BLUE_START_*). */
    @Override
    public void setMatchStart(boolean blue) {
        lastRecordedPose = null;
        follower.setPose(blue
                ? new Pose(BLUE_START_X, BLUE_START_Y, Math.toRadians(BLUE_START_HEADING_DEG))
                : new Pose(RED_START_X, RED_START_Y, Math.toRadians(RED_START_HEADING_DEG)));
    }

    /** Moves Pedro's idea of where the robot is (e.g. a camera correction). */
    @Override
    public void setPose(Pose pose) {
        lastRecordedPose = null;   // a deliberate move, not a jump
        follower.setPose(pose);
    }

    /** How fast the robot is turning, deg/s, counter-clockwise positive. */
    @Override
    public double turnRateDegS() {
        return Math.toDegrees(follower.velocity().omega);
    }

    @Override
    public void update() {
        follower.update();
    }

    @Override
    public void stop() {
        follower.stop();
        follower.update();
    }

    @Override
    public void report(DashboardDm dashboard) {
        dashboard.addData("Start pose", startSource);
        dashboard.showPose(follower.pose());
    }

    @Override
    public void record(MatchRecorderDm recorder) {
        Pose pose = follower.pose();
        boolean empty = pose.x() == 0 && pose.y() == 0 && pose.heading() == 0;
        if (empty && lastRecordedPose != null) {
            // Exactly (0, 0, 0) is an empty Pinpoint read (e.g. the last loop at STOP, logged as
            // "placeholder: readTimestamped"), not the robot moving.
            recorder.event("pose read empty (0, 0, 0): Pinpoint returned no data");
        } else if (lastRecordedPose != null) {
            double moved = Math.hypot(pose.x() - lastRecordedPose.x(), pose.y() - lastRecordedPose.y());
            double turned = Math.abs(Math.toDegrees(Math.atan2(Math.sin(pose.heading() - lastRecordedPose.heading()),
                    Math.cos(pose.heading() - lastRecordedPose.heading()))));
            if (moved > POSE_JUMP_IN || turned > HEADING_JUMP_DEG) {
                recorder.event(String.format("POSE JUMP %.1f in, %.1f deg in one loop", moved, turned));
            }
        }
        lastRecordedPose = empty ? lastRecordedPose : pose;
        recorder.put("x", pose.x());
        recorder.put("y", pose.y());
        recorder.put("heading_deg", Math.toDegrees(pose.heading()));
        recorder.put("pedro_mode", modeName(follower));
    }

    /** What the Follower is doing: MANUAL, HOLD, FOLLOW or IDLE. For the dashboard and recordings. */
    public static String modeName(Follower follower) {
        return follower.manual() ? "MANUAL" : follower.holding() ? "HOLD"
                : follower.following() ? "FOLLOW" : "IDLE";
    }

    @Override
    public String name() {
        return "PEDRO";
    }
}
