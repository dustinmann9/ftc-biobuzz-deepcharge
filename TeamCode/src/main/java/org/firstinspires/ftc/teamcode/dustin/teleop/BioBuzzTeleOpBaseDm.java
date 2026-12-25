package org.firstinspires.ftc.teamcode.dustin.teleop;

import android.os.SystemClock;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dustin.drive.DriveRampDm;
import org.firstinspires.ftc.teamcode.dustin.drive.DriveTrainDm;
import org.firstinspires.ftc.teamcode.dustin.lib.BatteryDm;
import org.firstinspires.ftc.teamcode.dustin.lib.ButtonDm;
import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.GuardDm;
import org.firstinspires.ftc.teamcode.dustin.drive.PedroDriveDm;
import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.FlowerGateDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.HoodDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.IndicatorLightsDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.IntakeDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.ShooterDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TagCameraDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.TransportDm;
import org.firstinspires.ftc.teamcode.dustin.vision.AimingDm;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotTableDm;
import org.firstinspires.ftc.teamcode.dustin.vision.ShotWindowDm;
import org.firstinspires.ftc.teamcode.dustin.vision.TargetTrackerDm;

/**
 * Everything both BioBuzz TeleOps share: controls, field-centric math, mechanisms, dashboard.
 * The OpModes (RED TeleOp, BLUE TeleOp) differ only in alliance() and createDrive(). A control
 * change made here reaches both.
 *
 * Not an OpMode on its own (it's abstract and has no @TeleOp), so it never shows on the DS.
 * The loop never waits for anything.
 *
 * DRIVER -- gamepad 1 (and a controller in the Panels browser tab, only if
 *           DriverSettingsDm.ALLOW_BROWSER_GAMEPAD is on -- keep it off for matches):
 *   left stick        drive (field-centric by default)
 *   right stick X     turn
 *   left trigger      hold for slow mode
 *   right trigger     hold for turbo
 *   A                 press while the robot faces straight away from the drivers: resets its
 *                     heading (field-centric "up" is fixed per alliance, DriverSettingsDm).
 *                     Always works, whatever else is held; from then on the camera fixes x/y only
 *   BACK              switch field-centric / robot-centric (this run; each run starts field-centric)
 *   B                 hold to lock in place (Pedro: holds position; backup: brakes)
 *   L1 (left bumper)  hold: aim at the target CELL (left stick still drives). From the camera
 *                     when the tag is in view, from odometry when it isn't; no target = the
 *                     right stick turns as usual
 *                     SHOT light ("shotLight", optional): RED can't see the target CELL's tags,
 *                     YELLOW sees them but not ready, GREEN ready to shoot (isInRange() &&
 *                     isAtRpm() from vision/ShotTableDm -- stubs for now -- aimed, hood at its
 *                     angle). See AimingDm.updateLights().
 *   R1 (right bumper) hold: drive to the shooting spot and aim (sticks ignored); let go to stop
 *   D-pad Left/Right  unused (the alliance is fixed by the OpMode: RED / BLUE TeleOp)
 *   D-pad Up          target override: SCORING, press again for AUDIENCE...
 *   D-pad Down        target back to automatic (our HIVE's up CELL)
 *   Y                 unused
 *
 * START: run the TeleOp for your alliance, and in INIT put the robot at its start (against the wall, centered on
 * the up HIVE, facing it), and keep it still: the camera learns where the CELLs are from there.
 * Camera, HIVE state, target, lights: vision/AimingDm.
 * No camera: no target, L1/R1 do nothing, the TeleOp drives as before.
 *
 * OPERATOR -- gamepad 2:
 *   right bumper      toggle intake + transportLeft (press on / press off): balls come in
 *                     and wait, since transportRight stays still
 *   left bumper       hold: intake + transportLeft + transportRight all backwards (unjam)
 *   Cross             flywheel on / off (press on, press off; not off while Square is held)
 *   Square (hold)     shoot: turns the flywheel on (it stays on until Cross) and runs
 *                     transportRight into it; also switches intake + transportLeft on if they
 *                     were off (they stay on until right bumper). transportRight runs only
 *                     while the flywheel is at speed (ShooterDm.feedAllowed()): holding Square
 *                     shoots one ball, waits for the wheel to recover (at most
 *                     FEED_WAIT_TIMEOUT_MS, 750 ms), shoots the next.
 *   Triangle (hold)   flower gate down (FlowerGate.ROTATED_POSITION); let go = up
 *   D-pad Right/Left  flywheel +/- RPM_STEP (25 RPM) on top of the shot table
 *   D-pad Up/Down     hood +/- HOOD_STEP_DEG (1 deg) on top of the shot table, hold to repeat
 *   Circle            both corrections back to zero (the shot table's own speed and angle)
 *
 * Flywheel speed and hood angle = vision/ShotTableDm for the current distance + the operator's
 * correction (AimingDm.trimRpm/trimHood). The correction is an offset, so it stays when the
 * driver moves to another spot: the table changes with distance (from the camera and odometry,
 * every loop), the operator's correction rides on top. While the table is a stub (one speed and
 * angle everywhere) the corrections are simply the speed and angle. The driver's screen shows
 * both on the SET line. The hood goes to its angle at PLAY and follows it from then on.
 *
 * Brake/coast is START_IN_BRAKE_MODE in Panels (DirectMecanumDrive).
 *
 * Every loop, from INIT to STOP, is written to /sdcard/FIRST/analysis/dm_teleop_*.csv by
 * MatchRecorderDm: both gamepads, the drive command, pose, every mechanism, and everything the
 * camera and tracker saw and decided. The settings go next to it (_settings.txt), and events
 * plus a snapshot every 2 s go to the robot log too (adb logcat -s DeepCharge).
 */
public abstract class BioBuzzTeleOpBaseDm extends LinearOpMode {

    /** This OpMode's alliance: aiming, match start pose and field-centric "up" all follow it. */
    protected abstract HiveStateDm.Alliance alliance();

    /** Which drivetrain this TeleOp uses. Called once, during init. */
    protected abstract DriveTrainDm createDrive(HardwareMap hardwareMap);

    private DriveTrainDm drive;
    private DashboardDm dashboard;
    private Gamepad pad;        // driver, gamepad 1
    private Gamepad operator;   // operator, gamepad 2

    private IntakeDm intake;
    private TransportDm transport;
    private ShooterDm shooter;
    private FlowerGateDm flowerGate;
    private HoodDm hood;
    private AimingDm aiming;
    private boolean running;
    private boolean wasAtShot;

    private MatchRecorderDm recorder;
    private GuardDm guard;
    private int lastGamepadId;
    private int lastOperatorId;
    // What updateDriving() sent to the drivetrain this loop, for the recording.
    private double cmdForward, cmdLeft, cmdTurn;
    /** Limits how fast the driver's commands change (battery sag); see DriveRampDm. */
    private final DriveRampDm ramp = new DriveRampDm();
    private boolean rampLimiting;

    /** Field heading that counts as "away from the driver". Set at start and by button A. */
    private double driverForwardHeading;
    /** This run's field-centric switch: starts as DriverSettingsDm.FIELD_CENTRIC, BACK flips it. */
    private boolean fieldCentric = DriverSettingsDm.FIELD_CENTRIC;

    // Must be ABOVE the buttons -- they register themselves while being created.
    private final ButtonDm.Group buttons = new ButtonDm.Group();

    private final ButtonDm slowMode       = buttons.add(() -> pad.left_trigger > 0.5);
    private final ButtonDm turboMode      = buttons.add(() -> pad.right_trigger > 0.5);
    private final ButtonDm resetForward   = buttons.add(() -> pad.a);
    private final ButtonDm toggleCentric  = buttons.add(() -> pad.back);
    private final ButtonDm lockPosition   = buttons.add(() -> pad.b);
    private final ButtonDm aim            = buttons.add(() -> pad.left_bumper);
    private final ButtonDm goToShot       = buttons.add(() -> pad.right_bumper);
    private final ButtonDm overrideNext   = buttons.add(() -> pad.dpad_up);
    private final ButtonDm overrideOff    = buttons.add(() -> pad.dpad_down);

    private final ButtonDm intakeOn       = buttons.toggle(() -> operator.right_bumper);
    private final ButtonDm eject          = buttons.add(() -> operator.left_bumper);
    private final ButtonDm flywheelToggle = buttons.add(() -> operator.a);            // Cross
    private final ButtonDm resetTrim      = buttons.add(() -> operator.b);            // Circle
    private final ButtonDm shoot          = buttons.add(() -> operator.x);            // Square
    private final ButtonDm flower         = buttons.add(() -> operator.y);            // Triangle
    private final ButtonDm rpmUp          = buttons.add(() -> operator.dpad_right);
    private final ButtonDm rpmDown        = buttons.add(() -> operator.dpad_left);
    private final ButtonDm hoodUp         = buttons.add(() -> operator.dpad_up);
    private final ButtonDm hoodDown       = buttons.add(() -> operator.dpad_down);

    @Override
    public void runOpMode() {
        dashboard = new DashboardDm(telemetry);
        drive = createDrive(hardwareMap);

        intake = new IntakeDm(hardwareMap);
        transport = new TransportDm(hardwareMap);
        shooter = new ShooterDm(hardwareMap);
        flowerGate = new FlowerGateDm(hardwareMap);
        hood = new HoodDm(hardwareMap);
        aiming = new AimingDm(hardwareMap);
        logHardware();

        recorder = new MatchRecorderDm("dm_teleop_" + drive.name().toLowerCase().replaceAll("[^a-z]+", "_")
                .replaceAll("_$", ""), new BatteryDm(hardwareMap));
        recorder.watchSettings(DriverSettingsDm.class, PedroDriveDm.class, IntakeDm.class,
                TransportDm.class, ShooterDm.class, FlowerGateDm.class, HoodDm.class, TagCameraDm.class,
                TargetTrackerDm.class, HiveStateDm.class, ShotWindowDm.class, ShotTableDm.class,
                IndicatorLightsDm.class, MatchRecorderDm.class);
        LogDm.info("OpMode %s INIT", getClass().getSimpleName());
        guard = new GuardDm(recorder);
        lastGamepadId = gamepad1.getGamepadId();
        lastOperatorId = gamepad2.getGamepadId();
        try {
            runRecorded();
        } catch (RuntimeException e) {
            // Get the crash into the file before the OpMode dies.
            recorder.event("CRASH " + e);
            recorder.endLoop();
            throw e;
        } finally {
            try {
                aiming.stop();
            } catch (RuntimeException ignored) {
                // the camera closes itself at STOP anyway
            }
            recorder.close();
            LogDm.info("OpMode %s ended", getClass().getSimpleName());
        }
    }

    /** Every device in the robot configuration, to the robot log: shows what this run had. */
    private void logHardware() {
        StringBuilder devices = new StringBuilder();
        for (com.qualcomm.robotcore.hardware.HardwareDevice device
                : hardwareMap.getAll(com.qualcomm.robotcore.hardware.HardwareDevice.class)) {
            devices.append(hardwareMap.getNamesOf(device)).append(' ');
        }
        LogDm.info("hardware: %s", devices.toString().trim());
    }

    private void runRecorded() {
        // INIT: sensors and camera live, nothing moves. The alliance comes from the OpMode.
        aiming.setAlliance(alliance());
        aiming.startInit(drive);
        while (opModeInInit()) {
            readGamepad();
            intakeOn.setOn(false);   // an operator tap during INIT mustn't start the intake at PLAY
            guard.run("drive", drive::update);
            updateTarget();
            dashboard.addLine(aiming.alliance() + " ALLIANCE TeleOp [" + drive.name() + "] ready. Press PLAY.");
            dashboard.addLine("Robot against the wall, centered on the up HIVE, facing it, and still.");
            guard.run("lights", () -> aiming.updateLights(drive, dashboard, shooter.isSpinning(), shooter.getAvgRPM(), hoodReady()));
            guard.run("camera", () -> aiming.report(dashboard, drive));
            guard.run("drive", () -> drive.report(dashboard));
            dashboard.update();
            recordLoop();
        }
        if (isStopRequested()) {
            return;
        }

        aiming.finishInit();
        hood.enable();
        recorder.setPhase("RUN");
        running = true;
        // "Up" = straight away from this alliance's drivers, whichever way the robot faces now.
        driverForwardHeading = DriverSettingsDm.forwardHeading(aiming.alliance() == HiveStateDm.Alliance.BLUE);
        fieldCentric = DriverSettingsDm.FIELD_CENTRIC;

        while (opModeIsActive()) {
            readGamepad();
            // Camera and tracker first, so this loop's driving uses this loop's sighting.
            updateTarget();
            updateDriving();
            guard.run("drive", drive::update);
            updateMechanisms();
            guard.run("lights", () -> aiming.updateLights(drive, dashboard, shooter.isSpinning(), shooter.getAvgRPM(), hoodReady()));
            updateDashboard();
            recordLoop();
        }

        guard.run("drive", drive::stop);
        guard.run("intake", intake::stop);
        guard.run("transport", transport::stop);
        guard.run("shooter", shooter::stop);
        guard.run("flowerGate", flowerGate::stop);
        recorder.setPhase("STOP");
        recorder.endLoop();
    }

    /** Camera, HIVE state and target, and the override buttons. */
    private void updateTarget() {
        if (overrideNext.pressed()) {
            aiming.overrideNext();
        } else if (overrideOff.pressed()) {
            aiming.overrideOff();
        }
        guard.run("camera", () -> aiming.update(drive));
    }

    /** Reads the gamepads once, so everything below sees the same thing. */
    private void readGamepad() {
        pad = DriverSettingsDm.ALLOW_BROWSER_GAMEPAD ? dashboard.mergeGamepad(gamepad1) : gamepad1;
        operator = gamepad2;
        buttons.update();
    }

    private void updateDriving() {
        // A first, before lock / drive-to-shot / aim can return: it always takes effect.
        if (resetForward.pressed()) {
            // "The robot faces straight away from us right now": fix the robot's field heading
            // (so aiming and odometry agree), rather than moving "up" to wherever it points.
            aiming.driverSetHeading(drive, driverForwardHeading);
        }
        if (toggleCentric.pressed()) {
            fieldCentric = !fieldCentric;   // this run only
        }
        if (lockPosition.down()) {
            drive.lock(lockPosition.pressed());
            ramp.reset();
            rampLimiting = false;
            cmdForward = 0;
            cmdLeft = 0;
            cmdTurn = 0;
            return;
        }

        if (goToShot.down()) {
            // Aiming drives (TargetTrackerDm.DRIVE_MAX_POWER); no target = stand still.
            double[] powers = aiming.driveToShotPowers(drive);
            ramp.reset();
            rampLimiting = false;
            cmdForward = powers[0];
            cmdLeft = powers[1];
            cmdTurn = powers[2];
            drive.drive(cmdForward, cmdLeft, cmdTurn);
            return;
        }

        // Pedro's frame: +forward, +left, +turn = counter-clockwise. The gamepad's Y axis is
        // negative when pushed forward, and its X axes are positive to the right, so all
        // three are flipped.
        double speed = DriverSettingsDm.NORMAL_SPEED;
        if (slowMode.down()) {
            speed = DriverSettingsDm.SLOW_SPEED;
        } else if (turboMode.down()) {
            speed = DriverSettingsDm.TURBO_SPEED;
        }
        double wantForward = -deadzone(pad.left_stick_y) * speed;
        double wantLeft = -deadzone(pad.left_stick_x) * speed;
        double wantTurn = -deadzone(pad.right_stick_x) * DriverSettingsDm.TURN_SCALE * speed;

        // Ramp in the driver's frame, before field-centric turns it into the robot's: the robot
        // turning underneath doesn't count as a change of command.
        double[] ramped = ramp.step(wantForward, wantLeft, wantTurn);
        rampLimiting = ramp.limiting(wantForward, wantLeft, wantTurn);
        double forward = ramped[0];
        double left = ramped[1];
        double turn = ramped[2];

        if (fieldCentric) {
            // Rotate the stick (which is in the driver's frame) into the robot's frame.
            double angle = drive.heading() - driverForwardHeading;
            double cos = Math.cos(angle);
            double sin = Math.sin(angle);
            double robotForward = forward * cos + left * sin;
            double robotLeft = -forward * sin + left * cos;
            forward = robotForward;
            left = robotLeft;
        }

        cmdForward = forward;
        cmdLeft = left;
        cmdTurn = turn;
        Double aimTurn = aim.down() ? aiming.turnPower(drive) : null;
        if (aimTurn != null) {
            cmdTurn = aimTurn;   // aiming turns; the driver still moves
        }
        drive.drive(cmdForward, cmdLeft, cmdTurn);
    }

    /** For the shot light: the hood has reached its target angle. No hood (missing) = nothing to wait for. */
    private boolean hoodReady() {
        return !hood.present() || (hood.started() && hood.settled()
                && Math.abs(hood.angleDeg() - hoodTargetDeg()) < DriverSettingsDm.HOOD_FOLLOW_DEG);
    }

    /** The hood angle to go to: table + operator correction, inside the hood's end stops. */
    private double hoodTargetDeg() {
        return Math.max(hoodMinDeg(), Math.min(hoodMaxDeg(), aiming.targetHoodDeg(drive)));
    }

    private static double hoodMinDeg() {
        return Math.min(HoodDm.angleFor(HoodDm.MIN_POS), HoodDm.angleFor(HoodDm.MAX_POS));
    }

    private static double hoodMaxDeg() {
        return Math.max(HoodDm.angleFor(HoodDm.MIN_POS), HoodDm.angleFor(HoodDm.MAX_POS));
    }

    private void updateMechanisms() {
        // Ejecting wins over the toggle and lasts only while held. The toggle is left alone,
        // so letting go puts the intake back to what it was doing.
        // Square shoots: flywheel on, and intake + transportLeft switched on if they were off (both
        // stay on afterwards). Done before the toggle is read below, so it counts this loop.
        if (shoot.down()) {
            shooter.setSpinning(true);
            intakeOn.setOn(true);
        }

        // Held Square feeds only while the flywheel is at speed (ShooterDm.feedAllowed()): after
        // each ball the feed waits for the wheel to recover, even with Square still held, at
        // most ShooterDm.FEED_WAIT_TIMEOUT_MS.
        boolean feeding = shooter.feedAllowed(shoot.down());

        if (eject.down()) {
            // Unjam wins and lasts only while held; the toggle is left alone, so letting go
            // puts things back to what they were doing.
            intake.setState(IntakeDm.State.EJECT);
            transport.setState(TransportDm.State.REVERSE);
        } else {
            intake.setState(intakeOn.isOn() ? IntakeDm.State.INTAKE : IntakeDm.State.OFF);
            // transportLeft carries balls in with the intake; transportRight only feeds the
            // flywheel, while Square is held and the flywheel is at speed.
            transport.setSides(intakeOn.isOn() ? TransportDm.State.FEED : TransportDm.State.OFF,
                    feeding ? TransportDm.State.FEED : TransportDm.State.OFF);
        }

        if (flywheelToggle.pressed()) {
            if (!shooter.isSpinning()) {
                shooter.setSpinning(true);
            } else if (!shoot.down()) {
                shooter.setSpinning(false);
            }
        }
        // Held Square opens the gate (if fitted) only while the flywheel is at speed.
        shooter.setGateTestOpen(feeding);
        flowerGate.setRotating(flower.down());

        guard.run("intake", () -> intake.update());
        guard.run("transport", () -> transport.update());
        // Operator corrections, on top of the shot table (see the class comment).
        if (resetTrim.pressed()) {
            aiming.resetTrim();
        }
        if (rpmUp.pressed()) {
            aiming.trimRpm(DriverSettingsDm.RPM_STEP, drive, DriverSettingsDm.MIN_RPM, DriverSettingsDm.MAX_RPM);
        } else if (rpmDown.pressed()) {
            aiming.trimRpm(-DriverSettingsDm.RPM_STEP, drive, DriverSettingsDm.MIN_RPM, DriverSettingsDm.MAX_RPM);
        }
        boolean hoodStepUp = hoodUp.repeated(HoodDm.HOLD_REPEAT_MS);
        boolean hoodStepDown = !hoodStepUp && hoodDown.repeated(HoodDm.HOLD_REPEAT_MS);
        if (hoodStepUp) {
            aiming.trimHood(DriverSettingsDm.HOOD_STEP_DEG, drive, hoodMinDeg(), hoodMaxDeg());
        } else if (hoodStepDown) {
            aiming.trimHood(-DriverSettingsDm.HOOD_STEP_DEG, drive, hoodMinDeg(), hoodMaxDeg());
        }

        ShooterDm.TARGET_RPM = aiming.targetRpm(drive);
        guard.run("shooter", () -> shooter.update());
        guard.run("flowerGate", () -> flowerGate.update());
        // The hood follows its target. Small changes (a real table's distance wobbling) are
        // ignored, so the hood doesn't twitch and the light doesn't flicker; operator steps are
        // bigger than that and always go through.
        double hoodTarget = hoodTargetDeg();
        if (!hood.started() || hoodStepUp || hoodStepDown || resetTrim.pressed()
                || Math.abs(hood.angleDeg() - hoodTarget) >= DriverSettingsDm.HOOD_FOLLOW_DEG) {
            hood.goToPosition(HoodDm.positionFor(hoodTarget));
        }
        guard.run("hood", () -> hood.update());
    }

    private void updateDashboard() {
        dashboard.section("DRIVE: " + drive.name());
        dashboard.addData("Mode", lockPosition.down() ? "LOCKED"
                : goToShot.down() ? (aiming.hasTarget() ? "DRIVING TO SHOT" : "DRIVE TO SHOT: no target")
                : aim.down() ? (aiming.hasTarget() ? "AIMING from " + aiming.aimSource()
                        : "AIM: no target, right stick turns")
                : fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        dashboard.addData("Speed", slowMode.down() ? "SLOW" : turboMode.down() ? "TURBO" : "NORMAL");
        if (DriverSettingsDm.ALLOW_BROWSER_GAMEPAD) {
            dashboard.addData("Browser gamepad", "ON -- turn off for matches");
        }
        guard.run("drive", () -> drive.report(dashboard));

        guard.run("intake", () -> intake.report(dashboard));
        guard.run("transport", () -> transport.report(dashboard));
        guard.run("shooter", () -> shooter.report(dashboard));
        guard.run("flowerGate", () -> flowerGate.report(dashboard));
        guard.run("hood", () -> hood.report(dashboard));
        guard.run("camera", () -> aiming.report(dashboard, drive));

        dashboard.update();
    }

    /**
     * One row of the match recording: what the driver did, what the code asked the drivetrain
     * for, and what every part of the robot was doing.
     *
     * Reading it: raw_* is the driver's gamepad straight from the Driver Station. If raw_* moves
     * but cmd_* doesn't, the problem is in the code. If raw_* freezes or gamepad_id changes, it's
     * the gamepad or the DS link. If merged_* differs from raw_*, a browser gamepad in Panels is
     * overriding the driver. operator_* is gamepad 2, which runs the mechanisms. A big loop_ms
     * means the loop stalled while the motors kept their last power.
     */
    private void recordLoop() {
        recorder.put("uptime_ms", SystemClock.uptimeMillis());
        recorder.put("gamepad_id", gamepad1.getGamepadId());
        recorder.put("gamepad_timestamp", gamepad1.timestamp);
        recordGamepad("raw", gamepad1);
        recordGamepad("merged", pad);
        recorder.put("operator_id", gamepad2.getGamepadId());
        recorder.put("operator_timestamp", gamepad2.timestamp);
        recordGamepad("operator", gamepad2);

        recorder.put("cmd_forward", running ? cmdForward : null);
        recorder.put("cmd_left", running ? cmdLeft : null);
        recorder.put("cmd_turn", running ? cmdTurn : null);
        recorder.put("drive_ramping", running ? (rampLimiting ? 1 : 0) : null);
        recorder.put("drive_mode", !running ? null : lockPosition.down() ? "LOCKED"
                : goToShot.down() ? "TO_SHOT" : aim.down() ? "AIM"
                : fieldCentric ? "FIELD" : "ROBOT");
        recorder.put("turn_rate_deg_s", drive.turnRateDegS());
        recorder.put("speed_mode", !running ? null
                : slowMode.down() ? "SLOW" : turboMode.down() ? "TURBO" : "NORMAL");
        guard.run("drive", () -> drive.record(recorder));
        guard.run("intake", () -> intake.record(recorder));
        guard.run("transport", () -> transport.record(recorder));
        guard.run("shooter", () -> shooter.record(recorder));
        guard.run("flowerGate", () -> flowerGate.record(recorder));
        guard.run("hood", () -> hood.record(recorder));
        guard.run("camera", () -> aiming.record(recorder, drive));

        int gamepadId = gamepad1.getGamepadId();
        if (gamepadId != lastGamepadId) {
            recorder.event("gamepad1 id " + lastGamepadId + " -> " + gamepadId);
            lastGamepadId = gamepadId;
        }
        int operatorId = gamepad2.getGamepadId();
        if (operatorId != lastOperatorId) {
            recorder.event("gamepad2 id " + lastOperatorId + " -> " + operatorId);
            lastOperatorId = operatorId;
        }
        if (running) {
            eventIf(intakeOn.pressed(), intakeOn.isOn() ? "intake on" : "intake off");
            eventIf(eject.pressed(), "eject start");
            eventIf(eject.released(), "eject end");
            eventIf(flywheelToggle.pressed(), shooter.isSpinning() ? "flywheel on" : "flywheel off");
            eventIf(shoot.pressed(), "shoot start");
            eventIf(shoot.released(), "shoot end");
            eventIf(lockPosition.pressed(), "lock");
            eventIf(lockPosition.released(), "unlock");
            eventIf(resetForward.pressed(), "heading reset: facing away from the drivers");
            eventIf(toggleCentric.pressed(), fieldCentric ? "field-centric" : "robot-centric");
            eventIf(aim.pressed(), "aim start");
            eventIf(aim.released(), "aim end");
            eventIf(goToShot.pressed(), "drive to shot start");
            eventIf(goToShot.released(), "drive to shot end");
            boolean atShot = goToShot.down() && aiming.atShot(drive);
            eventIf(atShot && !wasAtShot, "at shot");
            wasAtShot = atShot;
            eventIf(flower.pressed(), "flower gate down");
            eventIf(flower.released(), "flower gate up");
            eventIf(hoodUp.pressed() || hoodDown.pressed() || resetTrim.pressed(),
                    String.format("hood %.1f deg (servo %.3f)", hood.angleDeg(), hood.position()));
        }
        recorder.endLoop();
    }

    private void recordGamepad(String prefix, Gamepad g) {
        recorder.put(prefix + "_lx", g == null ? null : g.left_stick_x);
        recorder.put(prefix + "_ly", g == null ? null : g.left_stick_y);
        recorder.put(prefix + "_rx", g == null ? null : g.right_stick_x);
        recorder.put(prefix + "_lt", g == null ? null : g.left_trigger);
        recorder.put(prefix + "_rt", g == null ? null : g.right_trigger);
        recorder.put(prefix + "_buttons", g == null ? null : buttonsDown(g));
    }

    /** The buttons held right now, e.g. "A RB DU". Empty when none are. */
    private static String buttonsDown(Gamepad g) {
        StringBuilder held = new StringBuilder();
        if (g.a) held.append("A ");
        if (g.b) held.append("B ");
        if (g.x) held.append("X ");
        if (g.y) held.append("Y ");
        if (g.left_bumper) held.append("LB ");
        if (g.right_bumper) held.append("RB ");
        if (g.dpad_up) held.append("DU ");
        if (g.dpad_down) held.append("DD ");
        if (g.dpad_left) held.append("DL ");
        if (g.dpad_right) held.append("DR ");
        if (g.back) held.append("BACK ");
        if (g.start) held.append("START ");
        return held.toString().trim();
    }

    private void eventIf(boolean happened, String text) {
        if (happened) {
            recorder.event(text);
        }
    }

    private static double deadzone(double stick) {
        return Math.abs(stick) < DriverSettingsDm.STICK_DEADZONE ? 0.0 : stick;
    }
}
