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
import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;
import org.firstinspires.ftc.teamcode.lib.Dashboard;
import org.firstinspires.ftc.teamcode.lib.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transport;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * BLUE copy of BiobuzzRedFlowerShootAtFlower (2026-12-12): the same routine with every field
 * position turned 180 degrees around the field center (x -> 144 - x, y -> 144 - y, heading + 180),
 * the same way Raj's BiobuzzBlueFlower relates to BiobuzzRedFlower. All the shot trims are
 * Red's, tuned on red only -- check them on the field. Keep the two files in step when tuning.
 *
 * TEST (Dustin, 2026-12-11): BiobuzzRedFlower, except the second load is shot from where the
 * second flower pick-up ends, instead of driving back to SHOOT. Step 15 becomes:
 *
 *  15  turn in place to face the cell (it's off to the side: about 36 deg from SHOOT's heading),
 *      flywheel + hood from the shot table for that distance (about 29 in), wait for speed,
 *      shoot; flywheel, intake, transport off. Then park from there.
 *
 * Aim and distance come from where the auto planned to be (the end of step 13), not odometry,
 * and the cell from AutoShotDm's model (straight on from SHOOT). Adjust on the field in Panels
 * (Configurables > BiobuzzBlueFlowerShootAtFlower): FLOWER_SHOT_AIM_TRIM_DEG (+ = turn further
 * anti-clockwise), FLOWER_SHOT_DISTANCE_TRIM_IN. The rest is the same as BiobuzzRedFlower,
 * whose description follows; its settings here are separate copies.
 *
 * Red, flower: shoot the preloads, pick up balls at two flowers, shoot each load, park.
 *
 * Mechanisms (this robot has no gate): the flywheel runs from PLAY until parking. While
 * picking up, the intake + transportLeft run and transportRight stays still, so the balls
  * wait. Shooting = transportRight on (with the intake + transportLeft) until 4 shots are counted (AutoShotDm.volley; ejects if short).
 * FEED_ON_ARRIVAL = true starts transportRight when the robot reaches the shooting spot;
 * false starts it as soon as a flower pick-up is done, i.e. while still driving.
 *
  *   0  at START: wait SPIN_UP_MS for the flywheel, shoot the preloads until 4 shots are counted (AutoShotDm.volley; ejects if short)
 *
 *   1  from START (same as BiobuzzRedAuto, pressed against the x = 0 wall), drive straight
 *      off the wall to OFF_WALL without turning -- turning right at the wall would swing a
 *      corner into it
 *   2  curve to FLOWER through CURVE_CONTROL, turning TURN_DEG on the way (negative =
 *      clockwise) -- a curve, not a straight line, so it stays clear of the basket floor
 *   3  flower servo to FLOWER_POSITION, then wait FLOWER_WAIT_MS for it to get there
 *   4  drive BACKWARD_IN straight backward (away from the way the robot now faces)
 *   5  stay there for STAY_MS
 *   6  drive BACKWARD_2_IN further backward
 *   7  drive FORWARD_IN straight forward, still not turning -- it is right by the top wall
 *      and the flower, where turning would swing a corner into them
 *   8  flower servo back to FLOWER_REST_POSITION, wait FLOWER_WAIT_MS
 *   9  straight across at a high y to CROSS, still not turning -- low through the middle it
 *      hits the hive base -- then curve down to SHOOT through SHOOT_CONTROL, turning
 *      SHOOT_TURN_DEG more (negative = clockwise), to where BiobuzzRedAuto shoots its second
 *      load. Coming in low keeps it off the second flower at (144, 96).
 *  10  drive SHOOT_FORWARD_IN straight forward
 *  11  flower servo down again (FLOWER_POSITION), wait FLOWER_WAIT_MS
 *  12  drive to the second flower spot: SHOOT's x, SHOOT's y + FLOWER_2_DY, and stay there for
 *      FLOWER_2_STAY_MS (picking up)
 *  13  drive FLOWER_2_FORWARD_IN straight forward
 *  14  flower servo up (FLOWER_REST_POSITION), wait FLOWER_WAIT_MS
  *  15  drive back to SHOOT and shoot that load until 4 shots are counted (AutoShotDm.volley; ejects if short); flywheel, intake, transport off
 *  16  park at PARK (same as BiobuzzRedAuto's park), curving through PARK_CONTROL, and hold
 * Steps 10-16 keep the heading the robot had at SHOOT.
 *
 * The flower servo is not moved before step 3, so it doesn't jump at INIT or PLAY.
 *
 * Same field coordinates as BiobuzzRedAuto: (0,0) is the bottom-right corner, poses are the
 * robot's CENTER, heading 0 = forward points +x, counter-clockwise positive. Every drive has a
 * time limit, so the robot never pushes forever at a point it can't reach.
 *
 * All values are live-editable in Panels (Configurables > BiobuzzBlueFlowerShootAtFlower), read at PLAY.
 */
@Configurable
@Autonomous(name = "1 BLUE MAIN - Flower Shoot", group = "Autonomous", preselectTeleOp = "BLUE TeleOp (Dustin)")
public class BiobuzzBlueFlowerShootAtFlower extends OpMode {

    /** Where the robot is placed (same as BiobuzzRedAuto). */
    public static double START_X = 135, START_Y = 64, START_HEADING_DEG = 180;
    /** Straight off the wall first, keeping the start heading. */
    public static double OFF_WALL_X = 123, OFF_WALL_Y = 64;
    /** Where the curve ends, and the point it bows through (the robot does not drive through it). */
    public static double FLOWER_X = 90, FLOWER_Y = 32;
    public static double CURVE_CONTROL_X = 125, CURVE_CONTROL_Y = 36;
    /** Turn during the curve. -90 = 90 degrees clockwise; +90 would be anti-clockwise. */
    public static double TURN_DEG = -90;

    public static String FLOWER_SERVO_NAME = "flowerGate";
    /** Down, into the flower. Measured 2026-12-11 (Flower Range Test); was 0.7, past the gate's stop. */
    public static double FLOWER_POSITION = 0.524;
    /** Where the flower servo goes after the second pull back. */
    public static double FLOWER_REST_POSITION = 0.02;   // up; measured 2026-12-11, was 0.1
    /** Time for the servo to reach FLOWER_POSITION before driving on. */
    public static double FLOWER_WAIT_MS = 1000;

    /** How far to drive straight backward after the flower servo moves. */
    public static double BACKWARD_IN = 11;
    /** How long to stay there before the second pull back. */
    public static double STAY_MS = 1000;
    /** Second pull back, after STAY_MS. */
    public static double BACKWARD_2_IN = 0;   // under 0.5 in: step 6 skipped (2026-12-11 21:02: 0.1 in pushed for the full 2 s)

    /** Straight forward after the second pull back, before the servo goes back (no turning). */
    public static double FORWARD_IN = 10;
    /** End of the straight crossing at a high y (same as BiobuzzRedAuto's crossing). */
    public static double CROSS_X = 36, CROSS_Y = 38;
    /** Shooting spot (same as BiobuzzRedAuto's second shot area), and the curve's bend point. */
    public static double SHOOT_X = 10, SHOOT_Y = 74;
    public static double SHOOT_CONTROL_X = 29, SHOOT_CONTROL_Y = 72;
    /** Turn on the way to SHOOT. -90 = another 90 degrees clockwise. */
    public static double SHOOT_TURN_DEG = -90;

    /** After reaching SHOOT: straight forward this far before the flower servo goes down. */
    public static double SHOOT_FORWARD_IN = 12;
    /** Second flower spot: SHOOT's x, and this much more y than SHOOT. */
    public static double FLOWER_2_DY = -17;   // Red's +17, turned
    /** How long to stay at the second flower spot, picking up. */
    public static double FLOWER_2_STAY_MS = 1000;
    /** From the second flower spot: straight forward this far before the servo goes up. */
    public static double FLOWER_2_FORWARD_IN = 12;

    /** Added to the computed turn toward the cell for the flower shot, degrees (+ = anti-clockwise). */
    /** true: step 11's flower servo moves at the start of step 10's drive, so it isn't a stop of its own. */
    public static boolean SERVO_WHILE_DRIVING = true;
    /** true: step 14's flower servo goes up during step 15's turn instead of a FLOWER_WAIT_MS stop. */
    public static boolean SERVO_UP_DURING_TURN = true;
    /** With SERVO_UP_DURING_TURN: feeding waits until this long after the servo started up, ms (raise it if the flower arm is in the way of the shot). */
    public static double FLOWER_UP_BEFORE_SHOT_MS = 0;
    public static double FLOWER_SHOT_AIM_TRIM_DEG = -5;   // Red's value (tuned 2026-12-11); the field is turned, not mirrored, so the sign carries over. Untested on blue.
    /** Added to the computed distance to the cell for the flower shot (shot table lookup), inches. */
    public static double FLOWER_SHOT_DISTANCE_TRIM_IN = 0;
    /** Added to the shot table's hood angle for the flower shot, degrees. */
    public static double FLOWER_SHOT_HOOD_TRIM_DEG = 2;
    /** Added to the shot table's flywheel speed for the flower shot, RPM. */
    public static double FLOWER_SHOT_RPM_TRIM = -25;
    /** Added to the shot table's flywheel speed for load 1 (the first volley at SHOOT), RPM. */
    public static double LOAD1_RPM_TRIM = 25;
    /** The flower volley ends after this long, ms (2026-12-11 20:42: the 4th ball went 3.0 s after its start; balls come too close together to count all of them). */
    public static double FLOWER_SHOT_VOLLEY_MS = 3000;
    /** The turn counts as done within this many degrees ... */
    /** Backs up this far from the end of step 13, straight away from the cell, while turning, inches. */
    public static double FLOWER_SHOT_BACK_IN = 5;
    /** ... and counts as there within this many inches (with the heading tolerance below). */
    public static double FLOWER_SHOT_POSITION_TOLERANCE_IN = 1;
    public static double FLOWER_SHOT_TURN_TOLERANCE_DEG = 2;
    /** ... or after this long, ms. */
    public static double FLOWER_SHOT_TURN_TIMEOUT_MS = 1500;

    /** Parking spot (same as BiobuzzRedAuto), and the point the curve bows through. */
    public static double PARK_X = 48, PARK_Y = 24;   // Red's (96, 120), turned
    public static double PARK_CONTROL_X = 44, PARK_CONTROL_Y = 61;

    /** Flywheel spin-up before the first shot (it starts at PLAY and runs until parking). */
    public static double SPIN_UP_MS = 2000;   // NOT USED since 2026-12-11: waits for the flywheel instead (AutoShotDm.waitForSpeed: READY_RPM, SPIN_UP_TIMEOUT_MS)
    /** How long transportRight feeds the preloads into the flywheel. Raise it if a ball is left. */
    public static double PRELOAD_SHOOT_MS = 3000;   // NOT USED since 2026-12-11: shooting waits for the shots (AutoShotDm.volley: SHOTS_PER_VOLLEY, VOLLEY_TIMEOUT_MS)
    /** How long transportRight feeds the flywheel for each picked-up load. */
    public static double SHOOT_MS = 1500;   // NOT USED since 2026-12-11: shooting waits for the shots (AutoShotDm.volley: SHOTS_PER_VOLLEY, VOLLEY_TIMEOUT_MS)
    /** true = start feeding when the robot reaches the shooting spot; false = right after a pick-up. */
    /** At this many seconds after PLAY, whatever is going on stops and the robot drives to PARK (30 s auto). */
    public static double PARK_BY_S = 28;
    public static boolean FEED_ON_ARRIVAL = true;
    /** true: the intake stops once off the first flower (step 8) and restarts when feeding at SHOOT. */
    public static boolean INTAKE_OFF_AFTER_FLOWER_1 = true;
    /** true: transportLeft also stops once off the first flower (right side keeps holding); feed() restarts it at SHOOT. */
    public static boolean TRANSPORT_LEFT_OFF_AFTER_FLOWER_1 = true;

    /** Intake power during this auto (TeleOp uses Intake.INTAKE_POWER). */
    public static double INTAKE_POWER = 0.55;   // 0.6 was too fast (club, 2026-12-05)

    /** Safety limit: give up on a drive after this long and carry on (e.g. pushing on a wall). */
    public static double PATH_TIMEOUT_MS = 2000;

    private final PoseFactory p = PoseFactory.degrees();

    private Follower follower;
    private Dashboard dashboard;
    private Servo flowerServo;   // null if missing from the robot config
    private Intake intake;
    private Transport transport;
    private Shooter shooter;
    /** Flywheel speed and hood angle from the shot table (dustin/auto/AutoShotDm). */
    private AutoShotDm shot;
    /** Ends a drive early when the robot pushes but odometry doesn't move (dustin/auto/DriveStallDm). */
    private DriveStallDm stall;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime turnTimer = new ElapsedTime();
    private final ElapsedTime servoTimer = new ElapsedTime();

    private String step = "waiting for PLAY";
    /** Where the robot really ended up -- stays on screen. */
    private String endedAt = "--";
    private boolean parking;   // the park has started (normally, or forced at PARK_BY_S)
    private Pose parkPose, parkControl;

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
        shot = new AutoShotDm(hardwareMap);
    }

    @Override
    public void init_loop() {
        follower.update();
        follower.setPose(startPose());

        dashboard.addLine("Biobuzz Blue Flower Shoot -- robot at the start pose, heading " + START_HEADING_DEG + ".");
        dashboard.addData("Start (x, y, heading)", START_X + ", " + START_Y + ", " + START_HEADING_DEG);
        dashboard.addData("Flower servo", flowerServo == null
                ? "MISSING '" + FLOWER_SERVO_NAME + "' in robot config" : "found (not moved until step 2)");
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
        Path backward2 = BACKWARD_2_IN >= 0.5 ? line(behind, behind2).constant(atFlower) : null;   // a zero-length line throws
        Path offTheWall = line(behind2, away).constant(atFlower);
        Pose cross = p.of(CROSS_X, CROSS_Y, flowerHeading);
        Path across = line(away, cross).constant(away);
        Path toShoot = curve(cross, p.of(SHOOT_CONTROL_X, SHOOT_CONTROL_Y, flowerHeading), shoot)
                .linear(cross, shoot);
        Path shootForward = line(shoot, shootAhead).constant(shoot);
        Path toFlower2 = line(shootAhead, flower2).constant(shoot);
        Path flower2Forward = line(flower2, flower2Ahead).constant(shoot);
        // The flower shot: from the end of step 13 (flower2Ahead), facing the cell SHOOT faces.
        double[] cell = AutoShotDm.cellFacing(SHOOT_X, SHOOT_Y);
        double flowerShotBaseDistance = Math.hypot(cell[0] - flower2Ahead.x(), cell[1] - flower2Ahead.y())
                + FLOWER_SHOT_DISTANCE_TRIM_IN;
        double flowerShotHeading = Math.toDegrees(Math.atan2(cell[1] - flower2Ahead.y(), cell[0] - flower2Ahead.x()))
                + FLOWER_SHOT_AIM_TRIM_DEG;
        double fh = Math.toRadians(flowerShotHeading);   // facing the cell: back up = the other way
        Pose flowerShot = p.of(flower2Ahead.x() - FLOWER_SHOT_BACK_IN * Math.cos(fh),
                flower2Ahead.y() - FLOWER_SHOT_BACK_IN * Math.sin(fh), flowerShotHeading);
        double flowerShotDistance = flowerShotBaseDistance + FLOWER_SHOT_BACK_IN;
        Pose park = p.of(PARK_X, PARK_Y, shootHeading);
        parkPose = park;
        parkControl = p.of(PARK_CONTROL_X, PARK_CONTROL_Y, shootHeading);
        parking = false;
        Path toPark = curve(flowerShot, p.of(PARK_CONTROL_X, PARK_CONTROL_Y, shootHeading), park)
                .linear(flowerShot, park);

        step = "off the wall";
        autoTimer.reset();
        intake.setIntakePower(INTAKE_POWER);
        shot.aim(START_X);   // flywheel + hood for the start spot, from the shot table
        shooter.setSpinning(true);
        step = "flywheel spinning up";
        schedule(sequential(
                // 0. Shoot the preloads, then go into pick-up mode (right side holds the balls).
                shot.waitForSpeed("preloads"),   // was waitMs(SPIN_UP_MS): feed once the flywheel is up to speed
                instant(() -> {
                    feed();
                    step = "shooting the preloads";
                }),
                shot.volley("preloads", intake, transport, true, true),   // waits for the shots (was waitMs(PRELOAD_SHOOT_MS))
                instant(this::pickUp),
                // The rest is shot from SHOOT: flywheel + hood for it now, while driving there.
                instant(() -> shot.aimAt(AutoShotDm.distanceFromX(SHOOT_X), "load 1 at x " + SHOOT_X, 0, LOAD1_RPM_TRIM)),

                // 1. Straight off the wall.
                instant(() -> step = "off the wall"),
                driveWithTimeout(awayFromWall),

                // 2. Curve to the flower, turning on the way.
                instant(() -> step = "curving to the flower"),
                driveWithTimeout(toFlower),

                // 3. Flower servo.
                instant(() -> {
                    follower.hold(follower.pose());
                    if (flowerServo != null) {
                        flowerServo.setPosition(FLOWER_POSITION);
                    }
                    step = "flower servo to " + FLOWER_POSITION;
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
                BACKWARD_2_IN >= 0.5 ? driveWithTimeout(backward2) : instant(() -> { }),

                // 7. Forward, off the wall and the flower, still not turning.
                instant(() -> step = "forward " + FORWARD_IN + " in"),
                driveWithTimeout(offTheWall),

                // 8. Flower servo back. INTAKE_OFF_AFTER_FLOWER_1: the intake stops until the shooting spot (feed() restarts it).
                instant(() -> {
                    follower.hold(follower.pose());
                    if (flowerServo != null) {
                        flowerServo.setPosition(FLOWER_REST_POSITION);
                    }
                    if (INTAKE_OFF_AFTER_FLOWER_1) {
                        intake.setState(Intake.State.OFF);   // it spat the last ball out on the way (2026-12-11)
                        LogDm.info("auto: intake off after flower 1, until the shooting spot");
                    }
                    if (TRANSPORT_LEFT_OFF_AFTER_FLOWER_1) {
                        transport.setSides(Transport.State.OFF, Transport.State.HOLD);   // the flywheel shot a ball off while crossing (2026-12-11 21:02, 21:39)
                        LogDm.info("auto: transportLeft off after flower 1, until the shooting spot");
                    }
                    step = "flower servo to " + FLOWER_REST_POSITION;
                }),
                waitMs(FLOWER_WAIT_MS),
                instant(this::feedNowIfNotOnArrival),

                // 9. Across at a high y, then curve down to the shooting spot, turning on the way.
                instant(() -> step = "crossing (past the hive)"),
                driveWithTimeout(across),
                instant(() -> step = "curving to the shooting spot"),
                driveWithTimeout(toShoot),
                shot.waitForSpeed("load1"),   // flywheel up to speed before feeding
                instant(() -> {
                    follower.hold(follower.pose());
                    feed();
                    step = "shooting load 1";
                }),
                shot.volley("load1", intake, transport, false, true),   // waits for the shots (was waitMs(SHOOT_MS))
                instant(this::pickUp),

                // 10. Forward (SERVO_WHILE_DRIVING: the flower servo goes down meanwhile).
                instant(() -> {
                    step = "forward " + SHOOT_FORWARD_IN + " in";
                    if (SERVO_WHILE_DRIVING && flowerServo != null) {
                        flowerServo.setPosition(FLOWER_POSITION);
                    }
                    servoTimer.reset();
                }),
                driveWithTimeout(shootForward),

                // 11. Flower servo down again (only what's left of FLOWER_WAIT_MS, if it started in step 10).
                instant(() -> {
                    follower.hold(follower.pose());
                    if (!SERVO_WHILE_DRIVING) {
                        if (flowerServo != null) {
                            flowerServo.setPosition(FLOWER_POSITION);
                        }
                        servoTimer.reset();
                    }
                    step = "flower servo to " + FLOWER_POSITION;
                }),
                waitUntil(() -> servoTimer.milliseconds() >= FLOWER_WAIT_MS),

                // 12. To the second flower spot.
                instant(() -> step = "to the second flower spot"),
                driveWithTimeout(toFlower2),
                instant(() -> {
                    follower.hold(follower.pose());
                    step = "staying at flower 2, " + FLOWER_2_STAY_MS + " ms";
                }),
                waitMs(FLOWER_2_STAY_MS),

                // 13. Forward.
                instant(() -> step = "forward " + FLOWER_2_FORWARD_IN + " in"),
                driveWithTimeout(flower2Forward),

                // 14. Flower servo up (SERVO_UP_DURING_TURN: no stop here, it goes up while the robot turns).
                instant(() -> {
                    follower.hold(follower.pose());
                    if (flowerServo != null) {
                        flowerServo.setPosition(FLOWER_REST_POSITION);
                    }
                    servoTimer.reset();
                    step = "flower servo to " + FLOWER_REST_POSITION;
                }),
                SERVO_UP_DURING_TURN ? instant(() -> { }) : waitMs(FLOWER_WAIT_MS),   // else the rest of it after the turn (step 15)
                instant(this::feedNowIfNotOnArrival),

                // 15. TEST: shoot from here -- turn to face the cell, aim, shoot; then everything off.
                instant(() -> {
                    follower.hold(flowerShot);
                    turnTimer.reset();
                    shot.aimAt(flowerShotDistance, String.format("flower 2 (%.0f, %.0f), heading %.0f",
                            flowerShot.x(), flowerShot.y(), flowerShotHeading),
                            FLOWER_SHOT_HOOD_TRIM_DEG, FLOWER_SHOT_RPM_TRIM);
                    step = String.format("turning to %.0f deg to shoot from flower 2", flowerShotHeading);
                }),
                waitUntil(() -> (Math.abs(headingErrorDeg(flowerShotHeading)) < FLOWER_SHOT_TURN_TOLERANCE_DEG
                                && Math.hypot(follower.pose().x() - flowerShot.x(), follower.pose().y() - flowerShot.y()) < FLOWER_SHOT_POSITION_TOLERANCE_IN)
                        || turnTimer.milliseconds() > FLOWER_SHOT_TURN_TIMEOUT_MS),
                instant(() -> LogDm.info("flower shot: turned to %.1f deg (wanted %.1f), %.1f in from the spot (backed up %.0f in), after %.1f s",
                        Math.toDegrees(follower.pose().heading()), flowerShotHeading,
                        Math.hypot(follower.pose().x() - flowerShot.x(), follower.pose().y() - flowerShot.y()),
                        FLOWER_SHOT_BACK_IN, turnTimer.seconds())),
                waitUntil(() -> servoTimer.milliseconds() >= (SERVO_UP_DURING_TURN ? FLOWER_UP_BEFORE_SHOT_MS : 0)),   // the flower servo far enough up to shoot
                shot.waitForSpeed("load2 at flower"),   // flywheel up to speed before feeding
                instant(() -> {
                    feed();
                    step = "shooting load 2 from flower 2";
                }),
                shot.volley("load2", intake, transport, false, false, FLOWER_SHOT_VOLLEY_MS),   // waits for the shots (was waitMs(SHOOT_MS))
                instant(() -> {
                    shooter.setSpinning(false);
                    intake.setState(Intake.State.OFF);
                    transport.setState(Transport.State.OFF);
                }),

                // 16. Park, then hold.
                instant(() -> {
                    parking = true;
                    step = "parking";
                }),
                driveWithTimeout(toPark),
                instant(() -> {
                    follower.hold(follower.pose());
                    endedAt = where();
                    step = "done -- parked at " + Math.round(autoTimer.seconds() * 10) / 10.0 + " s";
                })
        ));
    }

    /** Pick-up mode: intake + transportLeft pull balls in; transportRight still, so they wait. */
    private void pickUp() {
        intake.setState(Intake.State.INTAKE);
        transport.setSides(Transport.State.FEED, Transport.State.HOLD);   // right side holds the balls back (they crept into the flywheel at the flowers)
    }

    /** Shoot: transportRight joins in and carries the balls into the (spinning) flywheel. */
    private void feed() {
        intake.setState(Intake.State.INTAKE);
        transport.setSides(Transport.State.FEED, Transport.State.FEED);
    }

    /** FEED_ON_ARRIVAL = false: start feeding as soon as the pick-up is done. */
    private void feedNowIfNotOnArrival() {
        if (!FEED_ON_ARRIVAL) {
            feed();
        }
    }

    /** How far the robot's heading is from this one, degrees, -180..180. */
    private double headingErrorDeg(double wantedDeg) {
        double d = Math.toRadians(wantedDeg) - follower.pose().heading();
        return Math.toDegrees(Math.atan2(Math.sin(d), Math.cos(d)));
    }

    /** The robot's pose right now, as "x, y, heading" (inches, degrees). */
    private String where() {
        Pose pose = follower.pose();
        return String.format("%.1f, %.1f, %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    /**
     * PARK_BY_S reached and not parking yet: drop whatever step is running (volley, pick-up,
     * drive), everything off, and drive from here to PARK the same way the normal park goes.
     */
    private void parkNow() {
        parking = true;
        String was = step;
        Scheduler.reset();
        shooter.setSpinning(false);
        intake.setOverride(null);   // an eject may be running
        transport.setOverride(null);
        intake.setState(Intake.State.OFF);
        transport.setState(Transport.State.OFF);
        Pose here = follower.pose();
        LogDm.info("auto: %.1f s -- PARK NOW, dropping '%s' at %s", autoTimer.seconds(), was, where());
        step = "parking (forced at " + PARK_BY_S + " s)";
        if (Math.hypot(here.x() - parkPose.x(), here.y() - parkPose.y()) < 1) {
            follower.hold(parkPose);
            return;
        }
        Path path = curve(here, parkControl, parkPose).linear(here, parkPose);
        schedule(sequential(
                driveWithTimeout(path),
                instant(() -> {
                    follower.hold(follower.pose());
                    endedAt = where();
                    step = "done -- parked (forced) at " + Math.round(autoTimer.seconds() * 10) / 10.0 + " s";
                })));
    }

    /** Follows a path, but moves on after PATH_TIMEOUT_MS even if the end is never reached. */
    private Command driveWithTimeout(Path path) {
        return stall.drive(follow(follower, path), PATH_TIMEOUT_MS, () -> step);
    }

    @Override
    public void loop() {
        follower.update();
        if (!parking && autoTimer.seconds() >= PARK_BY_S) {
            parkNow();
        }
        Scheduler.execute();

        intake.update();
        transport.update();
        shooter.update();
        shot.update(shooter);

        Pose pose = follower.pose();
        PoseStorage.save(pose);

        dashboard.addData("Step", step);
        dashboard.addData("Time (s)", Math.round(autoTimer.seconds() * 10) / 10.0 + "  (auto is 30 s)");
        dashboard.addData("Ended at", endedAt);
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
