package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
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

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

/**
 * Blue, far side: shoot the preloads, drive straight to the flower, turn around.
 *
 *   0 s      intake, transportLeft and flywheel start; transportRight held still
 *   3 s      transportRight and the gate start too -> balls go into the shooter
 *   10 s     all balls shot: everything stops; drive straight toward the audience
 *   end      turn 180 in place and hold
 *
 * Field (seen from the audience): x = 0 audience wall, x = 144 far wall, y = 0 right wall.
 * Heading 0 = facing the far wall, 180 = facing the audience. Poses are the robot's CENTER.
 * Robot is 18" x 18": START_X 134 puts its back ~1" from the far wall; END_X 19 puts its
 * front 10" from the audience wall.
 *
 * Everything below is live-editable in Panels; it is read when PLAY is pressed (the start
 * pose also during INIT).
 *
 * Needs this robot's Pedro tuning finished (Localization Check + AutoTune) first.
 */
@Configurable
// @Autonomous(name = "Blue Far Shoot + Park", group = "Autonomous")   // hidden from the Driver Station list 2026-12-12 for competition (MAIN = Flower Shoot, SECONDARY = Park); uncomment to bring back
public class BlueFarShootAuto extends OpMode {

    public static double START_X = 134;
    public static double START_Y = 60;
    public static double START_HEADING_DEG = 180;

    public static double END_X = 19;
    public static double END_Y = 60;

    /** Flywheel spin-up time, with transportRight held still. */
    public static double SPIN_UP_MS = 3000;   // NOT USED since 2026-12-11: waits for the flywheel instead (AutoShotDm.waitForSpeed: READY_RPM, SPIN_UP_TIMEOUT_MS)
    /** How long transportRight feeds the shooter before driving off. Long enough for ALL balls. */
    public static double SHOOT_MS = 7000;   // NOT USED since 2026-12-11: shooting waits for the shots (AutoShotDm.volley: SHOTS_PER_VOLLEY, VOLLEY_TIMEOUT_MS)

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

    private Pose startPose() {
        return p.of(START_X, START_Y, START_HEADING_DEG);
    }

    @Override
    public void init() {
        Scheduler.reset();
        dashboard = new Dashboard(telemetry);
        follower = Constants.create(hardwareMap);
        stall = new DriveStallDm(hardwareMap, follower);
        follower.setPose(startPose());

        intake = new Intake(hardwareMap);
        transport = new Transport(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shot = new AutoShotDm(hardwareMap);
    }

    @Override
    public void init_loop() {
        follower.update();
        follower.setPose(startPose());

        dashboard.addLine("Blue Far Shoot + Park -- place the robot at the start, facing the audience.");
        dashboard.addData("Start (x, y, heading)", START_X + ", " + START_Y + ", " + START_HEADING_DEG);
        dashboard.addData("End (x, y)", END_X + ", " + END_Y);
        dashboard.showPose(follower.pose());
        intake.report(dashboard);
        transport.report(dashboard);
        shooter.report(dashboard);
        dashboard.addData("Shot table", shot.describe());
        dashboard.update();
    }

    @Override
    public void start() {
        Pose start = startPose();
        follower.setPose(start);

        // Drive keeping the start heading, then turn around in place at the end.
        Pose end = p.of(END_X, END_Y, START_HEADING_DEG);
        Pose endTurned = p.of(END_X, END_Y, START_HEADING_DEG - 180);
        Path toFlower = line(start, end).constant(start);

        // Spin up first: balls wait in the transport because the right side is held.
        intake.setState(Intake.State.INTAKE);
        transport.setState(Transport.State.FEED);
        transport.setRightStopped(true);
        shot.aim(START_X);   // flywheel + hood for the start spot, from the shot table
        shooter.setSpinning(true);
        step = "spinning up";

        schedule(sequential(
                shot.waitForSpeed("preloads"),   // was waitMs(SPIN_UP_MS): feed once the flywheel is up to speed
                instant(() -> {
                    transport.setRightStopped(false);
                    shooter.setGateTestOpen(true);   // timed: feed whatever the RPM reads
                    step = "shooting";
                }),
                shot.volley("preloads", intake, transport, true, true),   // waits for the shots (was waitMs(SHOOT_MS))
                instant(() -> {
                    intake.setState(Intake.State.OFF);
                    transport.setState(Transport.State.OFF);
                    shooter.setGateTestOpen(false);
                    shooter.setSpinning(false);
                    step = "driving to the flower";
                }),
                stall.drive(follow(follower, toFlower), 30000, () -> step),   // leaves the flower spot if stuck; logs how it ended
                instant(() -> step = "turning 180 and holding"),
                hold(follower, endTurned)
        ));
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
        intake.stop();
        transport.stop();
        shooter.stop();
        shot.stop();
    }
}
