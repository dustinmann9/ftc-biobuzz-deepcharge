# Shooting Test (Dustin)

**Type:** TeleOp. **Code:** `teleop/ShootingTestDm.java`.

Shoot at our hive's up cell from different spots, launch angles and flywheel speeds, and save what works at
three spots (CLOSE, MEDIUM, FAR) as **shot presets**. The presets are used by the Tour Shoot autos, and by AUTO here: AUTO picks the preset nearest the robot's distance by
itself.

**Target:** as in a match, our alliance's **up cell**. The camera decides which cell is up
whenever it sees them; between sightings the last known state holds, so tipping the hive mid-test
switches the target. Pick the alliance in INIT; before the first sighting the target is whichever
of our cells is in view, else SCORING. The screen's TARGET line shows the alliance, the cell aimed
at, which cell is up and how recently it was seen.

## Before you start

- Hood range and calibration done (see [hood-range-test.md](hood-range-test.md)).
- In INIT pick the alliance: **D-pad Left = BLUE, D-pad Right = RED**.
- Robot at that alliance's start: against the wall, centered on the hive, facing it. Keep it
  still in INIT: the camera learns where the cells are from there.
- Balls ready to load.

## Buttons (gamepad 1, everything)

| Button | What it does |
|---|---|
| Left stick | Drive (field-centric by default) |
| Right stick X | Turn |
| L1 (hold) | Lock onto the cell: camera first, odometry when it's out of view |
| Left stick click | Intake + transportLeft on / off (balls come in and wait) |
| Square [x] (hold) | Feed: transportRight carries balls into the flywheel (intake on too), only while the flywheel is within `ShooterDm.FEED_RPM_TOLERANCE` (30 RPM) of its target; it waits after each ball for the wheel to recover, at most 750 ms (`ShooterDm.FEED_WAIT_TIMEOUT_MS`) |
| Right stick click | Flywheel on / off |
| D-pad Up / Down | Hood angle up / down 1 degree (hold to repeat). The first press after PLAY moves the hood to `START_ANGLE_DEG` |
| D-pad Right / Left | Flywheel speed up / down 25 RPM. **INIT only:** alliance RED / BLUE |
| Cross [a] | Heading reset: press while the robot faces straight away from the drivers. Field-centric "up" is away from your alliance's drivers; after a reset the camera corrects only x/y, not the heading |
| Options | Which spot to save: CLOSE, MEDIUM, FAR, CLOSE ... |
| **L1 + R1 + L2 + R2 together** | **Save** the last ball's shot as that spot's preset. One rumble = saved; three buzzes = refused (the LAST line says why) |
| Triangle [y] | AUTO on / off: flywheel and hood from the preset nearest the robot's distance |
| Circle [b] (hold) | Lock in place |
| BACK | Field-centric / robot-centric |
| Touchpad (press) | Hood reset (servo to `RESET_POS`, hold) |

## Steps: saving a preset

1. INIT, pick the alliance, robot at its start, still. PLAY.
2. Drive to a spot. Press **Options** until the screen's SET SPOT line shows the spot to save.
3. Turn the flywheel on (**right stick click**) and the intake (**left stick click**) to load.
4. Hold **L1** to aim, then hold **Square** to shoot. Adjust the hood (**D-pad Up/Down**) and
   speed (**D-pad Left/Right**) until balls go in.
5. Right after a good shot, press **L1 + R1 + L2 + R2** together. It saves that ball's shot:
   the camera's distance and bearing at that moment, the flywheel speed when the ball hit the
   wheel, and the hood position.
6. Repeat for the other two spots.

**A save is refused** if no ball has gone through yet, or if the last ball "doesn't count":
camera down, cell not in view, hood not driven yet, or hood at reset. Balls are counted from the
flywheel's speed dips, not from Square presses.

## Steps: checking AUTO

1. Press **Triangle** (AUTO on).
2. Drive between the spots: the flywheel and hood change to the nearest saved preset. D-pad
   tweaks stay until the nearest spot changes.

## Files

- `/sdcard/FIRST/dustin/shot_presets.txt`: the three presets (kept across restarts and installs)
- `/sdcard/FIRST/analysis/dm_shots_*.csv`: one row per ball (SHOT), per Square press (FEED) and
  per save (SAVE_CLOSE ...), with everything the camera saw, the cell aimed at and the hive state
- `/sdcard/FIRST/analysis/dm_shooting_test_*.csv`: every loop, including the hive state and
  `shooter_windup_cut` (power the anti-windup took off after a dip)
