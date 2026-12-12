package org.firstinspires.ftc.teamcode.dustin.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.HoodDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShotDetectorDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotTableDm;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transport;

import java.util.ArrayDeque;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

/**
 * Flywheel speed and hood angle for Raj's autos (pedro/Biobuzz*), from the shot table.
 *
 * The autos shoot from fixed spots, straight on to the HIVE (the way the shot table was
 * recorded), so the distance to the CELL follows from the spot's x alone. In Raj's frame the
 * HIVE's middle is x = FIELD_CENTER_X and each CELL face is CELL_FROM_CENTER_IN in front of it:
 *
 *   distance = |x - FIELD_CENTER_X| - CELL_FROM_CENTER_IN
 *
 * CELL_FROM_CENTER_IN = 27 puts the start spot (x = 9 or 135) at 36 in: the camera's reading
 * from the red start during INIT on 2026-12-10 (36.4 in). No odometry is used: the spot is
 * where the auto is told to drive. Measure a start spot with a tape (robot center to the CELL,
 * along the floor) and change CELL_FROM_CENTER_IN if it's off.
 *
 * Flywheel: the table's RPMs are real speeds, measured by ShooterDm (which has an integral term
 * and reaches its target). Raj's Shooter has only feedforward + KP, and its KV (0.00017) is low,
 * so it settles well under target: asked for 2295 it ran about 2080 (estimate), and the old
 * 2550 gave about 2300. So during the auto Shooter.KV is set to AUTO_KV, the feedforward that
 * really holds the speed: 0.52-0.54 power at ~2300 RPM, scaled to 12 V, in the 2026-12-11
 * Shooting Tests and TeleOp -> (0.52 - KS 0.02) / 2300 = 0.000217. KP is left alone (dips).
 *
 * Use: new AutoShotDm(hardwareMap) in init(); aim(spotX) before each spin-up (it moves the hood
 * at once and sets Shooter.TARGET_RPM / KV); update(shooter) every loop (sends the hood, logs
 * the flywheel); stop() in stop(), which puts Shooter.TARGET_RPM and KV back so the TeleOp that
 * follows is unchanged. USE_SHOT_TABLE = false: the autos run as before (Shooter.TARGET_RPM and
 * KV untouched, hood not moved).
 *
 * The flywheel's real speed goes to the robot log (adb logcat -s DeepCharge) every
 * LOG_EVERY_MS while it spins: "auto flywheel: target / actual / power / integral / battery".
 *
 * Shooting: waitForSpeed(...) before the transport starts (the flywheel climbs to within
 * READY_RPM of its target first, at most SPIN_UP_TIMEOUT_MS), then volley(...) in place of a
 * fixed waitMs(SHOOT_MS). Each ball through the flywheel is counted from the dip in its speed
 * (ShotDetectorDm, the same detector the Tour autos use). It waits until SHOTS_PER_VOLLEY balls
 * are counted, no ball for QUIET_MS, or MAX_VOLLEY_MS (intake at SHOOT_INTAKE_POWER meanwhile). With ejectIfShort (a pick-up follows)
 * and fewer balls counted, the intake and transport run backwards for EJECT_MS while the auto
 * drives on to the pick-up (an override in Intake/Transport; the auto's own settings take over
 * when it ends). Logged: each spin-up, ball, volley, and the eject's start and end with the
 * intake and transport states.
 */
@Configurable
public class AutoShotDm {

    /** Balls in a full volley. */
    public static int SHOTS_PER_VOLLEY = 4;
    /**
     * A volley ends when no new ball has come for this long (since the last ball, or the start),
     * ms. 2026-12-11 20:02: the transport brought balls 1.3-2 s apart; a fixed 2 s cut them off.
     */
    public static double QUIET_MS = 1600;   // 2026-12-11 21:02: balls came up to 1.5 s apart; 2 s left the robot sitting
    /** The same for the preload volley, ms: its balls come up to 2 s apart (2026-12-11: the 4th often never came within 1.6 s). */
    public static double PRELOAD_QUIET_MS = 2500;
    /** ... or after this long whatever happens, ms. */
    public static double MAX_VOLLEY_MS = 6000;
    /**
     * Intake power while shooting, the same as picking up (0.55): at 1.0 the intake brings balls
     * in faster than the servo transport takes them and they pop out (team, 2026-12-12).
     */
    public static double SHOOT_INTAKE_POWER = 0.55;   // was 1.0 (2026-12-11)
    /** Before feeding, the flywheel must be this close to its target (from below), RPM. */
    public static double READY_RPM = 40;
    /** Feed anyway if the flywheel hasn't reached READY_RPM after this long, ms. */
    public static double SPIN_UP_TIMEOUT_MS = 3000;
    /** How long to eject (intake + transport backwards) after a short volley, ms. */
    public static double EJECT_MS = 1500;
    /** Flywheel speed for the shot detector is averaged over this long, ms. */
    public static double AVG_WINDOW_MS = 250;

    public static boolean USE_SHOT_TABLE = true;
    /** The HIVE's middle, x in Raj's frame (field center). */
    public static double FIELD_CENTER_X = 72;
    /** From the HIVE's middle to a CELL face, along x, inches. See the class comment. */
    public static double CELL_FROM_CENTER_IN = 27;
    /** Raj's Shooter.KV during the auto: the feedforward that really reaches the table's RPM. */
    public static double AUTO_KV = 0.000217;
    /**
     * Raj's Shooter.KI during the auto (his TeleOp keeps 0): the integral that makes the wheel
     * actually reach the target when the battery is low or something drags (2026-12-11 19:57:
     * a tired battery left it stuck ~130 RPM short). ShooterDm's tuned value.
     */
    public static double AUTO_KI = 0.0003;
    /** How often the flywheel speed is logged while it spins, ms. */
    public static double LOG_EVERY_MS = 200;

    private final HoodDm hood;
    private final ShotTableDm table = new ShotTableDm();
    private final double rpmBefore = Shooter.TARGET_RPM;
    private final double kvBefore = Shooter.KV;
    private final double kiBefore = Shooter.KI;
    private String last = "not aimed yet";
    private long lastLogNanos = 0;
    private final long startNanos = System.nanoTime();

    private final ShotDetectorDm detector = new ShotDetectorDm();
    private final ArrayDeque<long[]> ticks = new ArrayDeque<>();   // {nanos, encoder position}
    private int volleyStartCount;
    private long lastBallNanos;
    private boolean inVolley;
    private double intakePowerBefore = Double.NaN;
    private long volleyStartNanos;
    private long ejectStartNanos;
    private boolean ejecting;
    private Intake ejectIntake;
    private Transport ejectTransport;
    private long waitStartNanos;
    private double avgRpm;

    public AutoShotDm(HardwareMap hardwareMap) {
        hood = new HoodDm(hardwareMap);
    }

    /** Floor distance from a shooting spot at this x (Raj's frame) to the CELL it faces, inches. */
    public static double distanceFromX(double x) {
        return Math.abs(x - FIELD_CENTER_X) - CELL_FROM_CENTER_IN;
    }

    /** Flywheel and hood for a shot from the spot at this x. Call before the spin-up. */
    public void aim(double spotX) {
        aimAt(distanceFromX(spotX), String.format("x %.0f", spotX));
    }

    /**
     * The cell a spot at this x shoots at, straight on, at this y: {x, y} in Raj's frame. From the
     * same model as distanceFromX (the cell face CELL_FROM_CENTER_IN from the field's middle, on
     * the spot's side).
     */
    public static double[] cellFacing(double spotX, double spotY) {
        double side = Math.signum(spotX - FIELD_CENTER_X);
        return new double[] {FIELD_CENTER_X + side * CELL_FROM_CENTER_IN, spotY};
    }

    /** Flywheel and hood for a shot from this distance to the cell. label says where, for the log. */
    public void aimAt(double distanceIn, String label) {
        aimAt(distanceIn, label, 0, 0);
    }

    /** The same, then hoodTrimDeg added to the table's hood angle and rpmTrim to its speed. */
    public void aimAt(double distanceIn, String label, double hoodTrimDeg, double rpmTrim) {
        if (!USE_SHOT_TABLE) {
            last = String.format("shot table off: %.0f RPM, hood not moved", Shooter.TARGET_RPM);
            LogDm.info("auto shot: %s", last);
            return;
        }
        double hoodDeg = table.hoodAngleDeg(distanceIn) + hoodTrimDeg;
        Shooter.TARGET_RPM = table.targetRpm(distanceIn) + rpmTrim;
        Shooter.KV = AUTO_KV;
        Shooter.KI = AUTO_KI;
        hood.enable();
        hood.goToPosition(HoodDm.positionFor(hoodDeg));
        last = String.format("%s -> %.0f in: %.0f RPM (KV %.6f, KI %.4f), hood %.0f deg (servo %.3f)%s%s",
                label, distanceIn, Shooter.TARGET_RPM, Shooter.KV, Shooter.KI, hoodDeg, hood.position(),
                hoodTrimDeg == 0 && rpmTrim == 0 ? "" : String.format(" [trim %+.0f deg, %+.0f RPM]", hoodTrimDeg, rpmTrim),
                table.isInRange(distanceIn, Double.NaN) ? "" : " OUT OF TABLE RANGE");
        LogDm.info("auto shot: %s", last);
    }

    /**
     * Before feeding: wait until the flywheel has climbed to within READY_RPM of its target (from
     * below; above is fine), at most SPIN_UP_TIMEOUT_MS. Replaces a fixed spin-up wait.
     */
    public Command waitForSpeed(String name) {
        return sequential(
                instant(() -> waitStartNanos = System.nanoTime()),
                waitUntil(() -> avgRpm >= Shooter.TARGET_RPM - READY_RPM
                        || (System.nanoTime() - waitStartNanos) / 1e6 > SPIN_UP_TIMEOUT_MS),
                instant(() -> {
                    boolean ready = avgRpm >= Shooter.TARGET_RPM - READY_RPM;
                    LogDm.info("auto spin-up %s: %.0f of %.0f RPM after %.1f s%s", name, avgRpm,
                            Shooter.TARGET_RPM, (System.nanoTime() - waitStartNanos) / 1e9,
                            ready ? "" : " (TIMED OUT, feeding anyway)");
                }));
    }

    /**
     * Shooting, in place of waitMs(SHOOT_MS): start feeding first, then this waits while balls
     * keep coming: it ends once SHOTS_PER_VOLLEY are counted, or no new ball has come for
     * QUIET_MS (since the last ball, or since the start), or after MAX_VOLLEY_MS. The intake
     * runs at SHOOT_INTAKE_POWER meanwhile, pushing the balls behind into the transport.
     * ejectIfShort (a pick-up follows): after a short volley the intake and transport run
     * backwards for EJECT_MS WHILE THE AUTO GOES ON (it drives to the next pick-up meanwhile).
     * The eject is an override: whatever the auto sets in that time takes over when it ends.
     */
    public Command volley(String name, Intake intake, Transport transport, boolean preload, boolean ejectIfShort) {
        return volley(name, intake, transport, preload, ejectIfShort, -1);
    }

    /** The same, ending after maxMs at the latest (in place of MAX_VOLLEY_MS; <= 0 = MAX_VOLLEY_MS). */
    public Command volley(String name, Intake intake, Transport transport, boolean preload, boolean ejectIfShort,
                          double maxMs) {
        return sequential(
                instant(() -> {
                    volleyStartCount = detector.count();
                    volleyStartNanos = System.nanoTime();
                    intakePowerBefore = intake.getIntakePower();
                    intake.setIntakePower(SHOOT_INTAKE_POWER);
                    inVolley = true;
                }),
                waitUntil(() -> {
                    long now = System.nanoTime();
                    long quietSince = Math.max(volleyStartNanos, lastBallNanos);
                    return volleyShots() >= SHOTS_PER_VOLLEY
                            || (now - quietSince) / 1e6 > (preload ? PRELOAD_QUIET_MS : QUIET_MS)
                            || (now - volleyStartNanos) / 1e6 > (maxMs > 0 ? maxMs : MAX_VOLLEY_MS);
                }),
                instant(() -> {
                    intake.setIntakePower(intakePowerBefore);
                    inVolley = false;
                    int shots = volleyShots();
                    boolean eject = ejectIfShort && shots < SHOTS_PER_VOLLEY;
                    long now = System.nanoTime();
                    String why = shots >= SHOTS_PER_VOLLEY ? "all counted"
                            : (now - volleyStartNanos) / 1e6 > (maxMs > 0 ? maxMs : MAX_VOLLEY_MS) ? "max time"
                            : String.format("no ball for %.1f s", (preload ? PRELOAD_QUIET_MS : QUIET_MS) / 1000);
                    LogDm.info("auto volley %s: %d of %d shots in %.1f s (%s)%s", name, shots, SHOTS_PER_VOLLEY,
                            (now - volleyStartNanos) / 1e9, why, eject ? " -> EJECT while driving" : "");
                    last = String.format("volley %s: %d of %d shots%s", name, shots, SHOTS_PER_VOLLEY,
                            eject ? ", ejecting" : "");
                    if (eject) {
                        ejectIntake = intake;
                        ejectTransport = transport;
                        intake.setOverride(Intake.State.EJECT);
                        transport.setOverride(Transport.State.REVERSE);
                        ejecting = true;
                        ejectStartNanos = System.nanoTime();
                        LogDm.info("auto eject start: intake %s (under it: %s), transport %s (under it: %s / %s)",
                                intake.getOverride(), intake.getState(), transport.getOverride(),
                                transport.getState(), transport.getRightState());
                    }
                }));
    }

    /** Ends the eject once EJECT_MS is up (from update()). */
    private void updateEject() {
        if (ejecting && (System.nanoTime() - ejectStartNanos) / 1e6 > EJECT_MS) {
            ejectIntake.setOverride(null);
            ejectTransport.setOverride(null);
            ejecting = false;
            LogDm.info("auto eject end after %.1f s: intake back to %s, transport %s / %s",
                    (System.nanoTime() - ejectStartNanos) / 1e9, ejectIntake.getState(),
                    ejectTransport.getState(), ejectTransport.getRightState());
        }
    }

    /** Balls counted since the current volley started. */
    public int volleyShots() {
        return detector.count() - volleyStartCount;
    }

    /** Every loop, after shooter.update(): sends the hood its position, counts balls, logs the flywheel. */
    public void update(Shooter shooter) {
        hood.update();
        long now = System.nanoTime();
        boolean spinning = shooter.isSpinning() && Shooter.TARGET_RPM > 0 && !shooter.hasNoReading();
        ShotDetectorDm.Shot ball = detector.update(now / 1_000_000L, spinning, Shooter.TARGET_RPM,
                shooter.getRPM(), avgRpm = averageRpm(shooter, now));
        updateEject();
        if (ball != null) {
            lastBallNanos = now;
            LogDm.info("auto shot %d: flywheel %.0f as the ball hit (target %.0f)%s",
                    ball.number, ball.hitRpm, Shooter.TARGET_RPM, inVolley ? "" : "  OUTSIDE A VOLLEY (picking up?)");
        }
        if (shooter.isSpinning() && (now - lastLogNanos) / 1e6 >= LOG_EVERY_MS) {
            lastLogNanos = now;
            // Balls show up as dips in the actual speed (the Flower autos feed with the
            // transport, not the gate, so there's no "feeding" flag to log).
            LogDm.info("auto flywheel: t %.1f s, target %.0f, actual %.0f, power %.2f (integral %+.2f), battery %.2f V",
                    (now - startNanos) / 1e9, Shooter.TARGET_RPM, shooter.getRPM(), shooter.getPower(),
                    shooter.getIntegralPower(), shooter.getVolts());
        }
    }

    /** Flywheel speed averaged over AVG_WINDOW_MS from the encoder count (steadier than getRPM()). */
    private double averageRpm(Shooter shooter, long now) {
        long position = shooter.getEncoderPosition();
        ticks.addLast(new long[] {now, position});
        while (ticks.size() > 2 && now - ticks.peekFirst()[0] > AVG_WINDOW_MS * 1e6) {
            ticks.removeFirst();
        }
        long[] oldest = ticks.peekFirst();
        double seconds = (now - oldest[0]) / 1e9;
        return seconds < AVG_WINDOW_MS / 2000.0
                ? shooter.getRPM()
                : (position - oldest[1]) / seconds * 60.0 / Shooter.TICKS_PER_REV;
    }

    /** For the dashboard. */
    public String describe() {
        return last + (hood.present() ? "" : "  [hood servo missing]");
    }

    /** Puts Shooter.TARGET_RPM and KV back to what they were before the auto. */
    public void stop() {
        Shooter.TARGET_RPM = rpmBefore;
        Shooter.KV = kvBefore;
        Shooter.KI = kiBefore;
        hood.stop();
        if (ejecting) {
            ejectIntake.setOverride(null);
            ejectTransport.setOverride(null);
            ejecting = false;
        }
    }
}
