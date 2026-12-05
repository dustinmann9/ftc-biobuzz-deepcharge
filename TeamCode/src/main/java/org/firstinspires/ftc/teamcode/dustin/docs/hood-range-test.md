# Hood Range Test (Dustin)

**Type:** TeleOp. **Code:** `teleop/HoodRangeTestDm.java`.

Finds the hood's real range: step the hood servo through its whole travel, with no software end
stops, and mark where the hood reaches its lowest and highest point. Mark each end several
times, going back and forth, to see whether it drifts.

> **Careful:** there are no end stops in this test. The torque servo is strong enough to force
> the hood or its gears past a hard stop. Go slowly near the ends, and stop a few steps short of
> anything that strains.

## Before you start

- Robot on the bench or the floor; it doesn't drive.
- The hood can be turned by hand until the first D-pad press. Nothing moves before that.

## Buttons (gamepad 1)

| Button | What it does |
|---|---|
| D-pad Up / Down | Servo up / down 1% (`STEP_PERCENT`); hold to repeat every 250 ms |
| D-pad Right / Left | Servo up / down 0.2% (`FINE_STEP_PERCENT`), one step per press: for the last bit to a stop |
| Square [x] | Mark this position as the hood's **bottom (MIN)**. The gamepad rumbles |
| Triangle [y] | Mark this position as the hood's **top (MAX)** |
| Circle [b] | Forget all marks |
| Touchpad (press) | Hood reset: servo to `HoodDm.RESET_POS` and hold, for re-meshing the gear |

The first D-pad press sends the servo to `START_PERCENT` (72%).

## Steps

1. INIT, then PLAY.
2. Press D-pad Up or Down once: the servo goes to the start position.
3. Step down with D-pad Down until the carrier is close to its bottom stop. Finish with D-pad
   Left until it just touches. Press **Square**.
4. Step up the same way to the top stop. Press **Triangle**.
5. Go back and forth, marking each end 3-4 times.
6. The screen shows the average of each end as a servo position. In `subsystems/HoodDm.java`, set:
   - `MIN_POS` and `MAX_POS`: a little **inside** the marked ends
   - `RESET_POS`: the marked bottom
   - `START_ANGLE_DEG` (in HoodDm and ShootingTestDm): an angle inside the new range
7. Then calibrate the angle: put the hood at two positions, measure the launch angle at each with
   a protractor, enter them as `CAL_POS_A / CAL_ANGLE_A` and `CAL_POS_B / CAL_ANGLE_B`, and set
   `CALIBRATED = true`. Until then every angle shown anywhere is a guess.

## Files (`/sdcard/FIRST/analysis/`)

- `dm_hood_range_*.csv`: one row per mark
- `dm_hood_range_test_*.csv`: every loop
