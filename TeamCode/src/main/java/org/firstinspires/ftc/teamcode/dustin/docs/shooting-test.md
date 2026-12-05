# Shooting Test (Dustin)

**Type:** TeleOp. **Code:** `teleop/ShootingTestDm.java`.

Shoot at a cell from different spots, launch angles and flywheel speeds, and save what works at
three spots (CLOSE, MEDIUM, FAR) as **shot presets**. The presets are used by the Hood Speed Test
and the Tour Shoot autos, and by AUTO here: AUTO picks the preset nearest the robot's distance by
itself.

> **Target is fixed to RED SCORING (tags 30-33)** in the code (`TARGET` in ShootingTestDm).
> The club field's cell nearest the work station is RED AUDIENCE (34-37): change `TARGET` before
> testing there.

## Before you start

- Hood range and calibration done (see [hood-range-test.md](hood-range-test.md)).
- Robot at the red start: against the wall, centered on the hive, facing it. Keep it still in
  INIT: the camera learns where the cell is from there.
- Balls ready to load.

## Buttons (gamepad 1, everything)

| Button | What it does |
|---|---|
| Left stick | Drive (field-centric by default) |
| Right stick X | Turn |
| L1 (hold) | Lock onto the cell: camera first, odometry when it's out of view |
| Left stick click | Intake + transportLeft on / off (balls come in and wait) |
| Square [x] (hold) | Feed: transportRight carries balls into the flywheel (intake on too) |
| Right stick click | Flywheel on / off |
| D-pad Up / Down | Hood angle up / down 1 degree (hold to repeat). The first press after PLAY moves the hood to `START_ANGLE_DEG` |
| D-pad Right / Left | Flywheel speed up / down 25 RPM |
| Cross [a] | Which spot to save: CLOSE, MEDIUM, FAR, CLOSE ... |
| **L1 + R1 + L2 + R2 together** | **Save** the last ball's shot as that spot's preset. One rumble = saved; three buzzes = refused (the LAST line says why) |
| Triangle [y] | AUTO on / off: flywheel and hood from the preset nearest the robot's distance |
| Circle [b] (hold) | Lock in place |
| BACK | Field-centric / robot-centric |
| Touchpad (press) | Hood reset (servo to `RESET_POS`, hold) |

## Steps: saving a preset

1. INIT with the robot at the red start, still. PLAY.
2. Drive to a spot. Press **Cross** until the screen's SET SPOT line shows the spot to save.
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
  per save (SAVE_CLOSE ...), with everything the camera saw
- `/sdcard/FIRST/analysis/dm_shooting_test_*.csv`: every loop
