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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.dustin.auto.AutoShotDm;
import org.firstinspires.ftc.teamcode.dustin.auto.DriveStallDm;
import org.firstinspires.ftc.teamcode.dustin.lib.BatteryDm;
import org.firstinspires.ftc.teamcode.dustin.lib.CsvLoggerDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShotDetectorDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm.Alliance;
import org.firstinspires.ftc.teamcode.lib.Dashboard;
import org.firstinspires.ftc.teamcode.lib.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transport;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
// Every drive/servo/timing value comes from the match auto, so this test always runs exactly
// what Biobuzz Red Flower runs. Change them in Panels under BiobuzzRedFlower.
import static org.firstinspires.ftc.teamcode.pedro.BiobuzzRedFlower.*;

/**
 * TEST copy of "Biobuzz Red Flower": the same drive, the same steps and the same values (read
 * from BiobuzzRedFlower, so Panels edits there apply here too), plus two things watched the
 * whole time, to see how reliable they are:
 *
 * 1. HIVE STATE (Dustin's vision/HiveStateDm, camera "Webcam 1"): which CELL of each HIVE is up,
 *    from how high the camera sees its tags. Every time the robot goes to pick up balls, and
 *    every time it starts shooting, it notes which CELL it thinks is up and how sure it is:
 *      "in view"  = seen this second
 *      "Ns ago"   = last seen N seconds ago, the HIVE may have tipped since
 *      "inferred" = only one CELL was seen, the other one is assumed to be the opposite
 *      "?"        = never seen yet
 *    Every tip (a change of which CELL is up) is counted and logged.
 *
 * 2. BALLS SHOT PER PLACE (Dustin's subsystems/ShotDetectorDm): each ball through the flywheel
 *    makes its speed dip, and each dip is one ball. A "volley" is one stay at one place: the
 *    counter starts at 0 when the robot starts shooting there, counts every ball, and closes
 *    when it goes back to picking up (VOLLEY_LATE_MS later, so the last ball still counts).
 *    Then it starts again from 0 at the next place. Balls seen outside a volley are counted as
 *    "stray" (e.g. a ball knocked into the flywheel while driving).
 *
 * Two files, under /sdcard/FIRST/analysis/ (fetch: adb pull /sdcard/FIRST/analysis/):
 *   red_flower_hive_summary_<time>.csv  one row per event: hive seen / tipped, pick-up, volley
 *                                       start, ball, ball done (dip depth), volley end
 *   red_flower_hive_<time>.csv          one row per loop (Dustin's recorder): pose, flywheel RPM,
 *                                       camera state, CELL heights, hive answer, volley counter
 *
 * Panels: Configurables > BiobuzzRedFlowerHive (this class), HiveStateDm (up/down heights,
 * sightings needed), ShotDetectorDm (dip size), TagCameraDm (camera position/tilt).
 */
@Configurable
// @Autonomous(name = "Biobuzz Red Flower Hive (test)", group = "Autonomous")   // hidden from the Driver Station list 2026-12-12 for competition (MAIN = Flower Shoot, SECONDARY = Park); uncomment to bring back
public class BiobuzzRedFlowerHive extends OpMode {

    /** Our alliance, for the hive shown first and the "red" columns of the summary. */
    public static boolean RED_ALLIANCE = true;
    /** After a volley's feeding stops, balls still count for it for this long (ms). */
    public static double VOLLEY_LATE_MS = 400;
    /** Flywheel speed for the shot detector is averaged over this long (ms). */
    public static double AVG_WINDOW_MS = 250;
    /** Volleys listed on the Driver Station. */
    public static int VOLLEYS_SHOWN = 5;

    private final PoseFactory p = PoseFactory.degrees();

    private Follower follower;
    private Dashboard dashboard;
    private Servo flowerServo;   // null if missing from the robot config
    private Intake intake;
    private Transport transport;
    private Shooter shooter;
    /** Flywheel speed and hood angle from the shot table (dustin/auto/AutoShotDm). */
    private AutoShotDm autoShot;
    /** Ends a drive early when the robot pushes but odometry doesn't move (dustin/auto/DriveStallDm). */
    private DriveStallDm stall;
    private TagCameraDm camera;
    private final HiveStateDm hive = new HiveStateDm();
    private final ShotDetectorDm detector = new ShotDetectorDm();
    private MatchRecorderDm recorder;
    private CsvLoggerDm summary;
    private final ElapsedTime autoTimer = new ElapsedTime();

    private String step = "waiting for PLAY";
    private String endedAt = "--";

    // Hive tips.
    private Alliance ours;
    private TagCameraDm.Cell lastOurUp, lastTheirUp;
    private int ourTips, theirTips;
    private String lastTip = "none yet";

    // Volleys: one stay at one place, shooting.
    private static final class Volley {
        final int number;
        final String place;
        final String hiveAtStart;
        int balls;
        String hiveAtEnd = "";

        Volley(int number, String place, String hiveAtStart) {
            this.number = number;
            this.place = place;
            this.hiveAtStart = hiveAtStart;
        }
    }

    private final List<Volley> volleys = new ArrayList<>();
    private Volley volley;          // open (counting) volley, or null
    private long volleyClosingAtMs = -1;   // >= 0: closes once VOLLEY_LATE_MS has passed
    private int strayBalls;
    private int pickups;

    // Averaged flywheel speed, from encoder ticks.
    private final ArrayDeque<long[]> ticks = new ArrayDeque<>();   // {nanos, position}
    private double avgRpm = Double.NaN;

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
        flowerServo = hardwareMap.tryGet(Servo.class, FLOWER_SERVO_NAME);
        intake = new Intake(hardwareMap);
        transport = new Transport(hardwareMap);
        shooter = new Shooter(hardwareMap);
        autoShot = new AutoShotDm(hardwareMap);

        ours = RED_ALLIANCE ? Alliance.RED : Alliance.BLUE;
        camera = new TagCameraDm(hardwareMap);
        recorder = new MatchRecorderDm("red_flower_hive", new BatteryDm(hardwareMap));
        recorder.watchSettings(BiobuzzRedFlowerHive.class, BiobuzzRedFlower.class, HiveStateDm.class,
                ShotDetectorDm.class, TagCameraDm.class, Shooter.class);
        summary = new CsvLoggerDm("red_flower_hive_summary",
                "t_s", "event", "step", "place", "volley", "balls_in_volley", "hit_rpm", "dip_rpm",
                "recovery_ms", "our_up", "our_how", "our_tips", "their_up", "their_tips",
                "camera_working", "x", "y", "heading_deg", "note");
    }

    @Override
    public void init_loop() {
        follower.update();
        follower.setPose(startPose());
        watchHive();
        recorder.setPhase("INIT");
        record();

        dashboard.addLine("Biobuzz Red Flower Hive (TEST) -- same drive as Biobuzz Red Flower,"
                + " plus hive state and balls per place.");
        dashboard.addData("Start (x, y, heading)", START_X + ", " + START_Y + ", " + START_HEADING_DEG);
        dashboard.addData("Flower servo", flowerServo == null
                ? "MISSING '" + FLOWER_SERVO_NAME + "' in robot config" : "found (not moved until step 3)");
        showHive();
        dashboard.addData("Summary file", summary.isLogging() ? summary.file().getName() : "COULD NOT OPEN");
        dashboard.showPose(follower.pose());
        dashboard.update();
    }

    @Override
    public void start() {
        Pose start = startPose();
        Pose offWall = p.of(OFF_WALL_X, OFF_WALL_Y, START_HEADING_DEG);
        double flowerHeading = START_HEADING_DEG + TURN_DEG;
        Pose atFlower = p.of(FLOWER_X, FLOWER_Y, flowerHeading);
        double h = Math.toRadians(flowerHeading);
        Pose behind = p.of(FLOWER_X - BACKWARD_IN * Math.cos(h), FLOWER_Y - BACKWARD_IN * Math.sin(h), flowerHeading);
        Pose behind2 = p.of(behind.x() - BACKWARD_2_IN * Math.cos(h), behind.y() - BACKWARD_2_IN * Math.sin(h), flowerHeading);
        Pose away = p.of(behind2.x() + FORWARD_IN * Math.cos(h), behind2.y() + FORWARD_IN * Math.sin(h), flowerHeading);
        double shootHeading = flowerHeading + SHOOT_TURN_DEG;
        Pose shoot = p.of(SHOOT_X, SHOOT_Y, shootHeading);
        double hs = Math.toRadians(shootHeading);
        Pose shootAhead = p.of(SHOOT_X + SHOOT_FORWARD_IN * Math.cos(hs), SHOOT_Y + SHOOT_FORWARD_IN * Math.sin(hs), shootHeading);
        Pose flower2 = p.of(SHOOT_X, SHOOT_Y + FLOWER_2_DY, shootHeading);
        Pose flower2Ahead = p.of(SHOOT_X + FLOWER_2_FORWARD_IN * Math.cos(hs),
                SHOOT_Y + FLOWER_2_DY + FLOWER_2_FORWARD_IN * Math.sin(hs), shootHeading);
        follower.setPose(start);

        Path awayFromWall = line(start, offWall).constant(start);
        Path toFlower = curve(offWall, p.of(CURVE_CONTROL_X, CURVE_CONTROL_Y, flowerHeading), atFlower)
                .linear(offWall, atFlower);
        Path backward = line(atFlower, behind).constant(atFlower);
        Path backward2 = line(behind, behind2).constant(atFlower);
        Path offTheWall = line(behind2, away).constant(atFlower);
        Pose cross = p.of(CROSS_X, CROSS_Y, flowerHeading);
        Path across = line(away, cross).constant(away);
        Path toShoot = curve(cross, p.of(SHOOT_CONTROL_X, SHOOT_CONTROL_Y, flowerHeading), shoot)
                .linear(cross, shoot);
        Path shootForward = line(shoot, shootAhead).constant(shoot);
        Path toFlower2 = line(shootAhead, flower2).constant(shoot);
        Path flower2Forward = line(flower2, flower2Ahead).constant(shoot);
        Path backToShoot = line(flower2Ahead, shoot).constant(shoot);
        Pose park = p.of(PARK_X, PARK_Y, shootHeading);
        Path toPark = curve(shoot, p.of(PARK_CONTROL_X, PARK_CONTROL_Y, shootHeading), park).constant(shoot);

        autoTimer.reset();
        recorder.setPhase("RUN");
        intake.setIntakePower(INTAKE_POWER);
        autoShot.aim(START_X);   // flywheel + hood for the start spot, from the shot table
        shooter.setSpinning(true);
        step = "flywheel spinning up";
        schedule(sequential(
                // 0. Shoot the preloads, then go into pick-up mode (right side holds the balls).
                autoShot.waitForSpeed("preloads"),   // was waitMs(SPIN_UP_MS): feed once the flywheel is up to speed
                instant(() -> {
                    feed("preloads @ start");
                    step = "shooting the preloads";
                }),
                autoShot.volley("preloads", intake, transport, true, true),   // waits for the shots (was waitMs(PRELOAD_SHOOT_MS))
                instant(this::pickUp),
                // The rest is shot from SHOOT: flywheel + hood for it now, while driving there.
                instant(() -> autoShot.aim(SHOOT_X)),

                // 1. Straight off the wall.
                instant(() -> step = "off the wall"),
                driveWithTimeout(awayFromWall),

                // 2. Curve to the flower, turning on the way.
                instant(() -> step = "curving to the flower"),
                driveWithTimeout(toFlower),

                // 3. Flower servo -- picking up at flower 1.
                instant(() -> {
                    follower.hold(follower.pose());
                    if (flowerServo != null) {
                        flowerServo.setPosition(FLOWER_POSITION);
                    }
                    step = "flower servo to " + FLOWER_POSITION;
                    notePickup("flower 1");
                }),
                waitMs(FLOWER_WAIT_MS),

                // 4. Straight backward.
                instant(() -> step = "backward " + BACKWARD_IN + " in"),
                driveWithTimeout(backward),

                // 5. Stay.
                instant(() -> {
                    follower.hold(follower.pose());
                    step = "staying " + STAY_MS + " ms";
                }),
                waitMs(STAY_MS),

                // 6. Further backward.
                instant(() -> step = "backward " + BACKWARD_2_IN + " in"),
                driveWithTimeout(backward2),

                // 7. Forward, off the wall and the flower, still not turning.
                instant(() -> step = "forward " + FORWARD_IN + " in"),
                driveWithTimeout(offTheWall),

                // 8. Flower servo back.
                instant(() -> {
                    follower.hold(follower.pose());
                    if (flowerServo != null) {
                        flowerServo.setPosition(FLOWER_REST_POSITION);
                    }
                    step = "flower servo to " + FLOWER_REST_POSITION;
                }),
                waitMs(FLOWER_WAIT_MS),
                instant(() -> feedNowIfNotOnArrival("load 1 @ shoot")),

                // 9. Across at a high y, then curve down to the shooting spot.
                instant(() -> step = "crossing (high, past the hive)"),
                driveWithTimeout(across),
                instant(() -> step = "curving to the shooting spot"),
                driveWithTimeout(toShoot),
                autoShot.waitForSpeed("load1"),   // flywheel up to speed before feeding
                instant(() -> {
                    follower.hold(follower.pose());
                    feed("load 1 @ shoot");
                    step = "shooting load 1";
                }),
                autoShot.volley("load1", intake, transport, false, true),   // waits for the shots (was waitMs(SHOOT_MS))
                instant(this::pickUp),

                // 10. Forward.
                instant(() -> step = "forward " + SHOOT_FORWARD_IN + " in"),
                driveWithTimeout(shootForward),

                // 11. Flower servo down again.
                instant(() -> {
                    follower.hold(follower.pose());
                    if (flowerServo != null) {
                        flowerServo.setPosition(FLOWER_POSITION);
                    }
                    step = "flower servo to " + FLOWER_POSITION;
                }),
                waitMs(FLOWER_WAIT_MS),

                // 12. To the second flower spot -- picking up at flower 2.
                instant(() -> step = "to the second flower spot"),
                driveWithTimeout(toFlower2),
                instant(() -> {
                    follower.hold(follower.pose());
                    step = "staying at flower 2, " + FLOWER_2_STAY_MS + " ms";
                    notePickup("flower 2");
                }),
                waitMs(FLOWER_2_STAY_MS),

                // 13. Forward.
                instant(() -> step = "forward " + FLOWER_2_FORWARD_IN + " in"),
                driveWithTimeout(flower2Forward),

                // 14. Flower servo up.
                instant(() -> {
                    follower.hold(follower.pose());
                    if (flowerServo != null) {
                        flowerServo.setPosition(FLOWER_REST_POSITION);
                    }
                    step = "flower servo to " + FLOWER_REST_POSITION;
                }),
                waitMs(FLOWER_WAIT_MS),
                instant(() -> feedNowIfNotOnArrival("load 2 @ shoot")),

                // 15. Back to the shooting spot and shoot; then everything off for parking.
                instant(() -> step = "back to the shooting spot"),
                driveWithTimeout(backToShoot),
                autoShot.waitForSpeed("load2"),   // flywheel up to speed before feeding
                instant(() -> {
                    follower.hold(follower.pose());
                    feed("load 2 @ shoot");
                    step = "shooting load 2";
                }),
                autoShot.volley("load2", intake, transport, false, false),   // waits for the shots (was waitMs(SHOOT_MS))
                instant(() -> {
                    closeVolley();
                    shooter.setSpinning(false);
                    intake.setState(Intake.State.OFF);
                    transport.setState(Transport.State.OFF);
                }),

                // 16. Park, then hold.
                instant(() -> step = "parking"),
                driveWithTimeout(toPark),
                instant(() -> {
                    follower.hold(follower.pose());
                    endedAt = where();
                    step = "done -- parked at " + Math.round(autoTimer.seconds() * 10) / 10.0 + " s";
                    summaryRow("done", "", "", "", "", "total volleys " + volleys.size()
                            + ", stray balls " + strayBalls + ", our tips " + ourTips);
                })
        ));
    }

    /** Pick-up mode: intake + transportLeft pull balls in; transportRight still, so they wait. */
    private void pickUp() {
        closeVolley();
        intake.setState(Intake.State.INTAKE);
        transport.setSides(Transport.State.FEED, Transport.State.HOLD);   // right side holds the balls back (they crept into the flywheel at the flowers)
    }

    /** Shoot: transportRight joins in and carries the balls into the (spinning) flywheel. */
    private void feed(String place) {
        openVolley(place);
        intake.setState(Intake.State.INTAKE);
        transport.setSides(Transport.State.FEED, Transport.State.FEED);
    }

    /** FEED_ON_ARRIVAL = false: start feeding as soon as the pick-up is done. */
    private void feedNowIfNotOnArrival(String place) {
        if (!FEED_ON_ARRIVAL) {
            feed(place);
        }
    }

    // ---------------------------------------------------------------- hive

    /** Updates the camera and the hive answer, and counts tips. Every loop. */
    private void watchHive() {
        camera.update();
        hive.update(camera);
        Alliance theirs = ours == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        TagCameraDm.Cell ourUp = hive.up(ours);
        TagCameraDm.Cell theirUp = hive.up(theirs);
        if (ourUp != lastOurUp) {
            if (lastOurUp == null) {
                summaryRow("hive_first", "", "", "", "", ours + " " + HiveStateDm.shortName(ourUp) + " up");
            } else {
                ourTips++;
                lastTip = HiveStateDm.shortName(ourUp) + " up at " + round1(autoSeconds()) + " s";
                summaryRow("hive_tip", "", "", "", "", ours + " tipped: " + HiveStateDm.shortName(ourUp) + " now up");
            }
            lastOurUp = ourUp;
        }
        if (theirUp != lastTheirUp) {
            if (lastTheirUp != null) {
                theirTips++;
            }
            summaryRow(lastTheirUp == null ? "hive_first" : "hive_tip", "", "", "", "",
                    theirs + " " + HiveStateDm.shortName(theirUp) + " up");
            lastTheirUp = theirUp;
        }
    }

    /** "SCORING (in view)", "AUDIENCE (3s ago, inferred)", "? (never seen)". */
    private String hiveText(Alliance alliance) {
        TagCameraDm.Cell up = hive.up(alliance);
        if (up == null) {
            return "? (never seen)";
        }
        return HiveStateDm.shortName(up) + " (" + howSure(alliance) + ")";
    }

    private String howSure(Alliance alliance) {
        if (hive.up(alliance) == null) {
            return "never seen";
        }
        double seen = hive.lastSeenSec(alliance);
        String when = seen < 1 ? "in view" : Math.round(seen) + "s ago";
        return when + (hive.inferred(alliance) ? ", inferred" : "");
    }

    /** Going to pick up balls: note which CELL is up. */
    private void notePickup(String place) {
        pickups++;
        summaryRow("pickup", place, "", "", "", "pickup " + pickups);
        recorder.event("pickup at " + place + ": " + ours + " hive " + hiveText(ours));
    }

    // ---------------------------------------------------------------- balls per place

    private void openVolley(String place) {
        if (volley != null && volley.place.equals(place) && volleyClosingAtMs < 0) {
            return;   // already shooting here (FEED_ON_ARRIVAL = false starts it early)
        }
        finishVolley();
        volley = new Volley(volleys.size() + 1, place, hiveText(ours));
        volleys.add(volley);
        summaryRow("volley_start", place, "", "", "", "hive " + volley.hiveAtStart);
        recorder.event("volley " + volley.number + " start at " + place);
    }

    /** Stop feeding: the volley still counts balls for VOLLEY_LATE_MS, then finishes. */
    private void closeVolley() {
        if (volley != null && volleyClosingAtMs < 0) {
            volleyClosingAtMs = nowMs();
        }
    }

    private void finishVolley() {
        if (volley == null) {
            return;
        }
        volley.hiveAtEnd = hiveText(ours);
        summaryRow("volley_end", volley.place, "", "", "",
                volley.balls + " balls, hive at start " + volley.hiveAtStart + ", at end " + volley.hiveAtEnd);
        recorder.event("volley " + volley.number + " end: " + volley.balls + " balls at " + volley.place);
        volley = null;
        volleyClosingAtMs = -1;
    }

    /** Watches the flywheel for ball dips. Every loop, after shooter.update(). */
    private void watchBalls() {
        averageRpm();
        long now = nowMs();
        ShotDetectorDm.Shot shot = detector.update(now, shooter.isSpinning() && Shooter.TARGET_RPM > 0,
                Shooter.TARGET_RPM, shooter.getRPM(), avgRpm);
        if (shot != null) {
            if (volley != null) {
                volley.balls++;
                summaryRow("ball", volley.place, round1(shot.hitRpm), "", "", "");
            } else {
                strayBalls++;
                summaryRow("stray_ball", "", round1(shot.hitRpm), "", "", "ball outside a volley");
                recorder.event("stray ball");
            }
        }
        ShotDetectorDm.Shot done = detector.finished();
        if (done != null) {
            summaryRow("ball_done", volley == null ? "" : volley.place, round1(done.hitRpm),
                    round1(done.dipRpm()), done.recoveryMs(), "shot " + done.number);
        }
        if (volley != null && volleyClosingAtMs >= 0 && now - volleyClosingAtMs >= VOLLEY_LATE_MS) {
            finishVolley();
        }
    }

    /** Ticks over the last AVG_WINDOW_MS, as RPM (the hub's own reading moves in ~43 RPM steps). */
    private void averageRpm() {
        if (!shooter.hasMotor()) {
            avgRpm = Double.NaN;
            return;
        }
        long now = System.nanoTime();
        long position = shooter.getEncoderPosition();
        ticks.addLast(new long[] {now, position});
        while (ticks.size() > 2 && now - ticks.peekFirst()[0] > AVG_WINDOW_MS * 1e6) {
            ticks.removeFirst();
        }
        long[] oldest = ticks.peekFirst();
        double seconds = (now - oldest[0]) / 1e9;
        avgRpm = seconds < AVG_WINDOW_MS / 2000.0
                ? shooter.getRPM()
                : (position - oldest[1]) / seconds * 60.0 / Shooter.TICKS_PER_REV;
    }

    // ---------------------------------------------------------------- files and screen

    private void summaryRow(String event, String place, Object hitRpm, Object dipRpm, Object recoveryMs,
                            String note) {
        Pose pose = follower.pose();
        Alliance theirs = ours == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        summary.writeRow(round1(autoSeconds()), event, clean(step), clean(place),
                volley == null ? "" : volley.number, volley == null ? "" : volley.balls,
                hitRpm, dipRpm, recoveryMs,
                HiveStateDm.shortName(hive.up(ours)), clean(howSure(ours)), ourTips,
                HiveStateDm.shortName(hive.up(theirs)), theirTips,
                camera.working(), round1(pose.x()), round1(pose.y()),
                Math.round(Math.toDegrees(pose.heading())), clean(note));
    }

    private void record() {
        Pose pose = follower.pose();
        recorder.put("step", step);
        recorder.put("x", pose.x());
        recorder.put("y", pose.y());
        recorder.put("heading_deg", Math.toDegrees(pose.heading()));
        recorder.put("target_rpm", Shooter.TARGET_RPM);
        recorder.put("rpm", shooter.getRPM());
        recorder.put("avg_rpm", avgRpm);
        recorder.put("volley", volley == null ? null : volley.number);
        recorder.put("balls_in_volley", volley == null ? null : volley.balls);
        recorder.put("stray_balls", strayBalls);
        recorder.put("our_tips", ourTips);
        camera.record(recorder);
        hive.record(recorder);
        recorder.endLoop();
    }

    private void showHive() {
        dashboard.section("HIVE");
        dashboard.addData("Camera", camera.working() ? "working"
                : "NOT WORKING" + (camera.problem().isEmpty() ? "" : ": " + camera.problem()));
        dashboard.addData(ours + " (ours) up", hiveText(ours));
        Alliance theirs = ours == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        dashboard.addData(theirs + " (theirs) up", hiveText(theirs));
        dashboard.addData("Our tips", ourTips + "  (last: " + lastTip + ")");
    }

    private void showVolleys() {
        dashboard.section("BALLS PER PLACE");
        dashboard.addData("Now", volley == null ? "not shooting"
                : volley.place + ": " + volley.balls + " balls" + (volleyClosingAtMs >= 0 ? " (closing)" : ""));
        for (int i = Math.max(0, volleys.size() - VOLLEYS_SHOWN); i < volleys.size(); i++) {
            Volley v = volleys.get(i);
            if (v == volley) {
                continue;
            }
            dashboard.addLine(v.number + ". " + v.place + ": " + v.balls + " balls  (hive " + v.hiveAtStart + ")");
        }
        dashboard.addData("Stray balls", strayBalls);
    }

    private long nowMs() {
        return System.nanoTime() / 1_000_000L;
    }

    private double autoSeconds() {
        return recorder == null || step.equals("waiting for PLAY") ? 0 : autoTimer.seconds();
    }

    private static String clean(String text) {
        return text == null ? "" : text.replace(',', ';').replace('\n', ' ');
    }

    private static double round1(double value) {
        return Math.round(value * 10) / 10.0;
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
        autoShot.update(shooter);
        watchBalls();
        watchHive();
        record();

        Pose pose = follower.pose();
        PoseStorage.save(pose);

        dashboard.addData("Step", step);
        dashboard.addData("Time (s)", Math.round(autoTimer.seconds() * 10) / 10.0 + "  (auto is 30 s)");
        dashboard.addData("Ended at", endedAt);
        showVolleys();
        showHive();
        dashboard.addData("Flywheel RPM (now / avg / target)", Math.round(shooter.getRPM()) + " / "
                + (Double.isNaN(avgRpm) ? "--" : Math.round(avgRpm)) + " / " + Math.round(Shooter.TARGET_RPM));
        dashboard.showPose(pose);
        dashboard.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        follower.stop();
        intake.stop();
        transport.stop();
        shooter.stop();
        autoShot.stop();
        finishVolley();
        try {
            recorder.setPhase("STOP");
            recorder.endLoop();
        } finally {
            recorder.close();
            summary.close();
            camera.stop();
        }
    }
}
