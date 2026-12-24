package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.dustin.auto.AutoShotDm;
import org.firstinspires.ftc.teamcode.dustin.auto.DriveStallDm;
import org.firstinspires.ftc.teamcode.lib.Dashboard;
import org.firstinspires.ftc.teamcode.lib.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transport;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * Blue, shoot late and park: BiobuzzRedPark turned half a turn around the field center --
 * every point (x, y) -> (144 - x, 144 - y), heading + 180. The robot moves the same way
 * relative to itself as in Red (mostly to its right). Stays at START the whole time it shoots:
 *
 *   1  flywheel spins up at PLAY, then waits WAIT_MS (e.g. for the alliance partner)
  *   2  intake + transport + gate run -> shoot, until 4 shots are counted (AutoShotDm.volley; ejects if short)
 *   3  everything stops; park at PARK along the curve that bows through PARK_CONTROL
 *
 * The heading stays 0 (Red's 180 + 180) throughout: the robot's back (and the surgical tube)
 * toward the x = 0 wall.
 *
 * Same field coordinates as the Red programs: (0,0) is the bottom-right corner, poses are the
 * robot's CENTER, heading 0 = forward points +x. The drive has a time limit, so the robot never
 * pushes forever at a point it can't reach.
 *
 * All values are live-editable in Panels (Configurables > BiobuzzBluePark), read at PLAY.
 * Needs this robot's Pedro tuning finished first.
 */
@Configurable
@Autonomous(name = "2 BLUE SECONDARY - Wait, Shoot, Park", group = "Autonomous", preselectTeleOp = "BLUE TeleOp (Dustin)")
public class BiobuzzBluePark extends OpMode {

    public static double HEADING_DEG = 0;

    /** Where the robot is placed. */
    public static double START_X = 22, START_Y = 60;
    /** Parking spot (turned from Red's field-tuned one), and the point the curve bows through. */
    public static double PARK_X = 36, PARK_Y = 14;
    public static double PARK_CONTROL_X = 44, PARK_CONTROL_Y = 66;

    /** Time from PLAY (flywheel already spinning) until the balls are fed in. */
    public static double WAIT_MS = 8000;    // 2026-12-12: 8 s, after a fast partner's first tip and before its second load (was 12000)
    /** Long enough for ALL balls to go through. Raise it if a ball is left behind. */
    public static double SHOOT_MS = 2000;   // NOT USED since 2026-12-11: shooting waits for the shots (AutoShotDm.volley: SHOTS_PER_VOLLEY, VOLLEY_TIMEOUT_MS)
    /** Intake power during this auto (TeleOp uses Intake.INTAKE_POWER). */
    public static double INTAKE_POWER = 0.55;   // 0.6 was too fast (club, 2026-12-05)
    /** Safety limit: give up on the drive after this long. */
    public static double PATH_TIMEOUT_MS = 5000;

    private final PoseFactory p = PoseFactory.degrees();

    private Follower follower;
    private Dashboard dashboard;
    private Intake intake;
    private Transport transport;
    private Shooter shooter;
    /** Flywheel speed and hood angle from the shot table (dustin/auto/AutoShotDm). */
    private AutoShotDm shot;
    /** Ends a drive early when the robot pushes but odometry doesn't move (dustin/auto/DriveStallDm). */
    private DriveStallDm stall;

    private String step = "waiting for PLAY";
    /** Where the robot really ended up -- stays on screen. */
    private String parkedAt = "--";

    private Pose pose(double x, double y) {
        return p.of(x, y, HEADING_DEG);
    }

    @Override
    public void init() {
        Scheduler.reset();
        dashboard = new Dashboard(telemetry);
        follower = Constants.create(hardwareMap);
        stall = new DriveStallDm(hardwareMap, follower);
        follower.setPose(pose(START_X, START_Y));

        intake = new Intake(hardwareMap);
        transport = new Transport(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shot = new AutoShotDm(hardwareMap);
    }

    @Override
    public void init_loop() {
        follower.update();
        follower.setPose(pose(START_X, START_Y));

        dashboard.addLine("Biobuzz Blue Park -- robot at the start pose, heading " + HEADING_DEG + ".");
        dashboard.addData("Start (x, y, heading)", START_X + ", " + START_Y + ", " + HEADING_DEG);
        dashboard.showPose(follower.pose());
        intake.report(dashboard);
        transport.report(dashboard);
        shooter.report(dashboard);
        dashboard.addData("Shot table", shot.describe());
        dashboard.update();
    }

    @Override
    public void start() {
        Pose start = pose(START_X, START_Y);
        Pose park = pose(PARK_X, PARK_Y);
        follower.setPose(start);

        Path toPark = curve(start, pose(PARK_CONTROL_X, PARK_CONTROL_Y), park).constant(start);

        intake.setIntakePower(INTAKE_POWER);
        shot.aim(START_X);   // flywheel + hood for the start spot, from the shot table
        shooter.setSpinning(true);
        step = "flywheel on, waiting";

        schedule(sequential(
                // 1. Wait with the flywheel spinning.
                waitMs(WAIT_MS),
                shot.waitForSpeed("preloads"),   // and the flywheel up to speed

                // 2. Shoot.
                instant(() -> {
                    intake.setState(Intake.State.INTAKE);
                    transport.setState(Transport.State.FEED);
                    shooter.setGateTestOpen(true);
                    step = "shooting";
                }),
                shot.volley("preloads", intake, transport, true, false),   // waits for the shots (was waitMs(SHOOT_MS))

                // 3. Park.
                instant(() -> {
                    shooter.setGateTestOpen(false);
                    shooter.setSpinning(false);
                    intake.setState(Intake.State.OFF);
                    transport.setState(Transport.State.OFF);
                    step = "parking";
                }),
                driveWithTimeout(toPark),
                instant(() -> {
                    follower.hold(follower.pose());
                    parkedAt = where();
                    step = "done -- parked";
                })
        ));
    }

    /** The robot's pose right now, as "x, y, heading" (inches, degrees). */
    private String where() {
        Pose pose = follower.pose();
        return String.format("%.1f, %.1f, %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    /** Follows a path, but moves on after PATH_TIMEOUT_MS even if the end is never reached. */
    private Command driveWithTimeout(Path path) {
        return stall.drive(follow(follower, path), PATH_TIMEOUT_MS, () -> step);
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        intake.update();
        transport.update();
        shooter.update();
        shot.update(shooter);

        Pose pose = follower.pose();
        PoseStorage.save(pose);

        dashboard.addData("Step", step);
        dashboard.addData("Parked at", parkedAt);
        dashboard.showPose(pose);
        intake.report(dashboard);
        transport.report(dashboard);
        shooter.report(dashboard);
        dashboard.addData("Shot table", shot.describe());
        dashboard.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        follower.stop();
        intake.stop();
        transport.stop();
        shooter.stop();
        shot.stop();
    }
}
