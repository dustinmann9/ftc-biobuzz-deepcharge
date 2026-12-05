# Hood Speed Test (Dustin)

**Type:** TeleOp. **Code:** `teleop/HoodSpeedTestDm.java`.

How fast the hood and the flywheel can change from one shot to another. The robot sits still:
no driving, no camera, no balls. Two uses:

1. **Swing, for a video.** The hood goes straight from one end stop to the other, the biggest
   move it can make. Auto-swing repeats it by itself, so both hands are free for the camera.
2. **Presets, to time a change of shooting spot.** Jump between the CLOSE / MEDIUM / FAR presets
   (hood position and flywheel speed together) and see how long the flywheel takes to be ready.

## Before you start

- Robot still, wheels off the ground or on the floor; it doesn't drive.
- The presets come from the Shooting Test (`/sdcard/FIRST/dustin/shot_presets.txt`). A preset
  never saved uses the fallback numbers in Panels (`FALLBACK_CLOSE_RPM`, `..._HOOD`, and so on).
- The end stops are `HoodDm.MIN_POS` / `MAX_POS`. Set them from the Hood Range Test first.

## Buttons (gamepad 1)

| Button | What it does |
|---|---|
| Cross [a] | Hood to the other end stop. The first press goes to the top (`MAX_POS`) |
| R1 | Auto-swing on / off: end to end every `SWING_PERIOD_MS` (1.5 s) |
| Square [x] | CLOSE preset (hood and flywheel; turns the flywheel on) |
| Triangle [y] | MEDIUM preset |
| Circle [b] | FAR preset |
| L1 | Auto-cycle presets on / off: CLOSE, MEDIUM, FAR, MEDIUM ... every `PRESET_PERIOD_MS` (4 s) |
| Right stick click | Flywheel on / off |
| Touchpad (press) | Hood reset (servo to `RESET_POS`, hold); also stops both auto modes |

Turning one auto mode on turns the other off.

## Steps: the video

1. INIT, then PLAY.
2. Press **R1**. The hood swings end to end every 1.5 s. Film it from the side.
3. Press **R1** again to stop. Change `SWING_PERIOD_MS` in Panels for a faster or slower swing.

## Steps: timing preset changes

1. INIT, then PLAY. Press the **right stick** to start the flywheel, or just press a preset.
2. Press **Square**, **Triangle** and **Circle** in any order, or **L1** to cycle by itself.
3. After each change the screen shows the time until the flywheel is within `READY_RPM` (50) of
   the new speed, and until `ShooterDm.atSpeed()` (within 10 RPM, what firing waits for).

**The hood itself isn't timed:** its servo can't report where it is. The hood time shown is only
HoodDm's estimate (`SETTLE_MS + SETTLE_MS_PER_DEG` x degrees). To measure it, film the hood with
the screen's "since press" clock in view, or count video frames from the press until the hood
stops. That measured time is what `HoodDm.SETTLE_MS` should be set from.

## Files (`/sdcard/FIRST/analysis/`)

- `dm_hood_speed_*.csv`: one row per change. What moved where, flywheel times, battery voltage
- `dm_hood_speed_test_*.csv`: every loop
