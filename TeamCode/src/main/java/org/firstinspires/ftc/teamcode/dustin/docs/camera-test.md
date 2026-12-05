# Camera Test (Dustin)

**Type:** TeleOp. **Code:** `teleop/CameraTestTeleOpDm.java`.

The match TeleOp with the AprilTag camera, run from **one** gamepad. It shows which cell of each
hive is up, aims at our up cell, can drive itself to the shooting spot, and drives the two
indicator lights.

## Before you start

- In INIT pick the alliance (**D-pad Left** = BLUE, **D-pad Right** = RED). That also sets the
  start pose: touching the wall, centered on the up hive, facing it. Put the robot there.
- Keep it still during INIT: it learns where each cell in view is, and after PLAY the camera
  uses that to correct odometry drift.
- Live camera picture: Driver Station menu > Camera Stream, during INIT.

## Buttons (gamepad 1, everything)

| Button | What it does |
|---|---|
| Left stick | Drive (field-centric by default) |
| Right stick X | Turn |
| L2 (hold) | Slow mode |
| R2 (hold) | Turbo |
| Cross [a] | Make the way the robot faces now the new "forward" |
| BACK | Field-centric / robot-centric |
| Circle [b] (hold) | Lock in place |
| L1 (hold) | Aim at the cell; the left stick still drives. Camera when the tag is in view, odometry when it isn't |
| R1 (hold) | Drive to the shooting spot and aim; sticks ignored |
| Left stick click | Intake + transportLeft on / off |
| Square [x] (hold) | Shoot: flywheel on + transportRight into it |
| Right stick click | Flywheel on / off |
| Triangle [y] (hold) | Flower gate down; let go = up |
| D-pad Left / Right | **INIT only:** alliance BLUE / RED (and its start pose) |
| D-pad Up | Target override: SCORING, press again for AUDIENCE, and so on |
| D-pad Down | Target back to automatic (our hive's up cell) |

## Lights (optional servos "hiveLight" and "shotLight")

- **Hive light:** orange = aiming at SCORING, azure = AUDIENCE. Solid = it's our up cell.
  Blinking = it isn't, or which is up isn't known yet. Off = no target.
- **Shot light:** green = good shot from here, yellow = target known but not a good shot yet,
  red = no target. Blinking = camera not working (odometry only). White = no target and no camera.

The top two lines of the Driver Station say the same thing.

## Reading the screen

- **Bearing:** + = the tag is to the left, 0 = straight ahead.
- **Range:** camera to tag, inches. "From robot center" is the floor distance from the middle of
  the robot, plus the tag's height. Ranges are only right if the printed tags are 3.25 in.
- Cell tags: RED SCORING 30-33, RED AUDIENCE 34-37, BLUE AUDIENCE 38-41, BLUE SCORING 42-45.

Settings: Panels > `TargetTrackerDm` (aiming, the shooting spot, pose correction), `HiveStateDm`
(up/down heights), `TagCameraDm` (camera position and tilt).

## Files (`/sdcard/FIRST/analysis/`)

- `dm_camera_test_*.csv`: every loop
