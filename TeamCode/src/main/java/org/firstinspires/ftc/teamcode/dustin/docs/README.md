# Test OpModes (Dustin): how to run them

Every test is on the Driver Station in the **Dustin** group. Buttons use PlayStation names, with
the SDK's letter in brackets: Cross [a], Circle [b], Square [x], Triangle [y].

| Test | Type | What it's for | Guide |
|---|---|---|---|
| Hood Range Test (Dustin) | TeleOp | Find the hood servo's real bottom and top | [hood-range-test.md](hood-range-test.md) |
| Hood Speed Test (Dustin) | TeleOp | Video of end-to-end hood swings; time preset changes | [hood-speed-test.md](hood-speed-test.md) |
| Shooting Test (Dustin) | TeleOp | Tune and save the CLOSE / MEDIUM / FAR shot presets | [shooting-test.md](shooting-test.md) |
| Camera Test (Dustin) | TeleOp | Drive with the camera: hive state, aiming, lights | [camera-test.md](camera-test.md) |
| Hive Vision Tour (Dustin) | Auto | Drive the match course; find the camera's blind spots | [tour-autos.md](tour-autos.md) |
| Tour Shoot - Camera (Dustin) | Auto | Course + shooting, distance from the camera | [tour-autos.md](tour-autos.md) |
| Tour Shoot - Odometry (Dustin) | Auto | Course + shooting, distance from odometry | [tour-autos.md](tour-autos.md) |

## Order after the hood reprint (60 degrees and up)

Each step depends on the one before it:

1. **Hood Range Test**: find the new bottom and top. Set `HoodDm.MIN_POS`, `MAX_POS` and
   `RESET_POS` from it, and `START_ANGLE_DEG` (HoodDm and ShootingTestDm, both 45 now) inside
   the new range.
2. **Calibrate the hood angle**: two servo positions, a protractor reading at each, into
   `HoodDm.CAL_POS_A / CAL_ANGLE_A / CAL_POS_B / CAL_ANGLE_B`, then `CALIBRATED = true`.
   60 degrees is the new *start* of the range.
3. **Shooting Test**: re-save CLOSE / MEDIUM / FAR. The old presets were for the old hood.
4. **Hood Speed Test**: the coaches' video, and how long preset changes take.
5. **Tour autos**: Hive Vision Tour, then Tour Shoot - Camera (it measures where the cells
   are), then Tour Shoot - Odometry.

## Things every test shares

- **Panels** (live settings and the field drawing): `http://192.168.43.1:8001` on the robot's
  Wi-Fi. Over USB: `adb forward tcp:8001 tcp:8001 && adb forward tcp:8002 tcp:8002`, then
  `http://localhost:8001`. Settings are under *Configurables*, by class name. **A change made
  in Panels is lost when the robot restarts**: put the numbers that work into the code.
- **Recordings**: every test writes `/sdcard/FIRST/analysis/dm_*.csv` (one row per loop, plus
  events). Get them with `adb pull /sdcard/FIRST/analysis/ recordings/`. Summarise with
  `python3 TeamCode/src/main/java/org/firstinspires/ftc/teamcode/dustin/tools/match_report.py recordings/`.
- **Saved data that lives on the robot** (survives restarts and installs):
  - `/sdcard/FIRST/dustin/shot_presets.txt`: CLOSE / MEDIUM / FAR, from the Shooting Test
  - `/sdcard/FIRST/dustin/tour_cell_spots.txt`: where each cell is on the field, from Tour Shoot - Camera
- **Hood reset** (any test with the hood): Touchpad sends the servo to `HoodDm.RESET_POS` and holds
  it there. Slide the hood gear out, push the carrier down onto its bottom stop, slide the gear
  back in with the marks lined up. Use it whenever the hood gear has slipped.
- **Before installing new code**, make sure no OpMode is running on the robot.
