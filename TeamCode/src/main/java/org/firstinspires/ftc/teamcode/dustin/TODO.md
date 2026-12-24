# dustin/ TODO

Work for `RED / BLUE TeleOp (Dustin)` and what comes after it. See `readme.md` for how this folder
is kept separate from the rest of the code.

## Where things stand (2026-12-02)

- Branch `mainline` (since 2026-12-24; it replaces `dustin-dev`), the default branch of the fork
  `dustinmann9/ftc-biobuzz-deepcharge`, built on Raj's master `be9fe4f`. GitHub Pages publishes
  its `docs/` folder. The robot runs `b5feaac` (adds the Hood Speed Test). OpModes, group "Dustin": BioBuzz TeleOp, Camera Test, Shooting Test, Hood Range
  Test. Robot configuration backups: `config/` (Biobuzz.xml has `hoodGears`, Expansion Hub 2
  servo port 5).
- Robot today: one bare 6000 RPM shooter motor on `shooterBottom`; flower gate servo broken and
  unplugged; transportLeft servo replaced (reversed); hood gearbox on a torque servo.
- **Hood rebuilt** (by 2026-12-01): a printed carrier whose floor interleaves with the
  transport's. Range measured and set (see "Hood"). Re-mesh the hood gear with the touchpad reset
  (carrier on its bottom stop); Dustin is marking a line across both gears. Angle calibration
  still to do. Design drawings in `drawings/` (also `~/Pictures`): `hood_lip_to_scale.png` and
  `hood_s_ramp.png` to scale (wheel 94 mm, axle 141 mm above the base plate, ball 71 mm, lip
  radius 115, carrier 117), `hood_rib_fingers.png` the strengthening plan below.
- **First shooting tests worked** (2026-12-01): three presets saved in the last run (see "Shot
  data"). Proof of concept, not comp numbers, and saved with the target RPM; save them again
  with the new code (measured RPM, eligible shots only).
- **Camera USB**: the stream failed to start in three runs (see "Shot data"). Dustin is printing
  a clip to hold the USB plug in the hub (USB has no latch, unlike the motor/servo connectors);
  strain-relieve the camera end too. If "CAMERA DOWN" shows again, pull the robot log.
- **Next:** try the new Shooting Test (BALLS line counts each ball; saves refuse a shot without
  the camera); calibrate hood angles; re-save presets, then more distances; check anti-windup on the robot.
- Gamepad buttons: Dustin uses PlayStation names (Cross [a], Circle [b], Square [x],
  Triangle [y]); on-screen hints use them.

## Shooter mechanics (decided 2026-11-27, being built)

- The carrier pivots on the flywheel axle, so the hood's gap to the wheel is the same at every
  angle. The gap it opens when it rotates is always on the same arc, so fill it with a **fixed
  curved lip** on the end of the transport (from bottom center, tangent to the flat floor, up to
  the carrier's edge at maximum angle), with the carrier riding just outside it. Nothing flexes.
  The ball must step outward (lip -> carrier), never into an edge.
- Ball: 71 mm, hard plastic (wiffle-like). The 7 mm squeeze (64 mm gap) is too much for a hard
  ball and likely loaded the hood that snapped. Target ~1-3 mm (68-70 mm gap); get grip from
  friction (rubber/soft tread on the wheel, rubber or foam on the hood) rather than squeeze.
- For a 69 mm gap: flywheel axle up 24 mm (next bearing hole), carrier and lip radius +5 mm,
  transport floor up 19 mm at the wheel (it can't go down: chassis). Check the floor's run-up
  and the hood's clearance above.
- After the rebuild: ~~Hood Range Test again -> `HoodDm.MIN_POS / MAX_POS`~~ (done 2026-12-01),
  then angle calibration, then the CLOSE / MEDIUM / FAR presets. Note the squeeze for each
  session: it isn't recorded.
- HIVE geometry for tag mounts (Total Chaos's reading of the manual, Section 9 / TU06; check
  it): pivot 43.95 in up, tips 30 deg from level; tag cluster centers about 45.6 in (up CELL)
  and 30.2 in (down CELL); four 3.25 in tags in a row at -6.5 / -2.75 / +2.75 / +6.5 in, on the
  CELL's underside, faces tilted 30 deg along the HIVE.

## First bench session

- [x] Deploy `dustin-dev` and run `BioBuzz TeleOp (Dustin)` with the robot on blocks (done
      2026-11-16, one gamepad switched between driver and operator, no flywheels). Two runs of
      about 2 minutes: 65-66 loops/s, loop time median 14 ms, p95 22 ms, worst 61 ms, no stalls,
      so recording every loop costs nothing noticeable. No gamepad dropouts or Pinpoint I2C errors
      during either run, and no heading jumps. Battery 12.7 V at the start (a used battery),
      lowest 11.97 V with the empty shooter axle spinning up (0.4 s to 2550 RPM).
- [x] **Fix the Driver Station's clock.** (2026-11-26: it was set to take the time from the
      network, which it never has on the robot's Wi-Fi; set by hand.) It set the hub to 2026-05-18 instead of 2026-11-16, so
      every log and recording timestamp is wrong by about 6 months.
- [ ] **The hub's file log stopped.** After the app was reinstalled, `/sdcard/robotControllerLog.txt`
      stopped being written a few seconds after startup, so the bench test is only in the live
      buffer, which a power cycle clears. That file is what diagnosed competition 2. Power-cycle
      the robot and check the file grows before relying on it.
- [x] Push `dustin-dev` to the fork as a backup (no PR). Done 2026-12-03 (`fork/dustin-dev`).
- [x] Camera re-mounted (temporary mount, 2026-11-16). It's the same camera the configuration
      expects (UC852), so the warning below cleared. `Camera Test (Dustin)` is deployed: test it
      with the printed tags, and check the range against a tape measure.
- [ ] **Camera warning.** The active configuration (`Biobuzz.xml`) still lists `Webcam 1`
      (serial UC852), so the SDK posts "Unable to find webcam" at every startup (59 times on
      11-14). It's a configuration issue, not code; `BioBuzz TeleOp (Dustin)` doesn't use the
      camera. Keep two configurations and switch on the Driver Station: `Biobuzz` (with camera)
      and one without it, for while the camera is off the robot. A standing warning hides new ones.
- [ ] Save copies of the robot configurations (`/sdcard/FIRST/*.xml`) in this folder, so the
      repo matches the robot and a lost or edited configuration can be restored.

## Hardware faults found in the 2026-11-14 competition logs

The Control Hub's own log (`/sdcard/robotControllerLog.txt`) showed both of these.

- [ ] **Pinpoint I2C.** About 300 error lines: `I2C_TIMEOUT_SDA_STUCK` and failed 40-byte Pinpoint
      reads (Control Hub, I2C bus 1, address 0x31), during TeleOp around 10:52-11:03, 12:21 and
      14:07. "SDA stuck" is usually electrical: a loose or damaged cable, a marginal connector, or
      noise from running next to motor wires. Field-centric driving takes its heading from the
      Pinpoint, so a bad read can make the robot drive the wrong way for the stick, which feels
      like a controller problem. Reseat or replace the cable, route it away from motor and battery
      wires, add strain relief. Test: wiggle the cable with TeleOp running while watching the log
      live over USB (`adb logcat | grep LynxI2cDeviceSynch`).
      Bench wiggle test 2026-11-16: the gamepad and Pinpoint cables felt solid and logged nothing,
      so the fault may need match vibration or impacts. Still to check: the odometry pod cables.
      A bad pod cable wouldn't cause these I2C errors. It would show up as sudden jumps in `x` /
      `y` in the recording, so add a pose-jump check to `match_report.py`.
- [ ] **Gamepad USB.** 36 "synthetic gamepad" events (`Gamepad.ID_SYNTHETIC`, the Driver Station's
      at-rest stand-in for a gamepad that dropped out), mostly during TeleOp, on both gamepads,
      often both within 1-2 s of each other. That points at something they share on the Driver
      Station side (a hub or adapter, the Driver Hub's ports, or the Driver Hub being bumped) as
      well as worn controller ports. Wiggle-test each controller and port. Pull the Driver Hub's
      own log over USB, which records USB disconnects directly.
- [ ] **Battery and connectors.** Feel for warm connectors after a hard run (warm = resistance).
      Label the batteries so a weak one can be found; a battery tester that reads internal
      resistance (e.g. a Battery Beak) makes it a number.
- [ ] **At competitions:** enter the match number on the Driver Station. Without it every log is
      `Match-0-<OpMode>` and each run overwrites the last.

## Redundancy (software)

- [ ] **Pinpoint fallback.** Detect failing Pinpoint reads and switch heading to the Control Hub
      IMU automatically, so field-centric driving survives an I2C dropout. Record which source is
      in use.
- [ ] **Camera target lock.** Copy `TagCamera` into this folder and re-mount the camera. Manual
      section 9.9: tags are on the bottom face of each CELL, four per cluster. Red CELLs are 30-33
      (far side) and 34-37 (audience side); blue are 38-41 (audience side) and 42-45 (far side).
      The HIVE tips, so which CELL is the target changes during a match.
  - Only this alliance's IDs count; the OpMode says which alliance.
  - The upward CELL is the higher cluster, with hysteresis: switch only after the other one has
    been clearly higher for several frames. That stops the bouncing Raj saw.
  - An operator override button for which CELL is up.
  - Camera health: done in `TagCameraDm` (2026-11-16), from Total Chaos's findings (their repo's
    `CAMERA-TROUBLESHOOTING.md`): processors built once per app run (SDK leak, issue #2366),
    close at STOP on a background thread and wait for it at the next INIT (camera dead after
    re-INIT), detections dropped after 500 ms without a frame, every camera call caught. Not
    yet tested on the robot. Still to do: fall back to odometry when `working()` is false.
- [ ] **Check the camera fixes on the robot.**
  - Leak: note `adb shell dumpsys meminfo com.qualcomm.ftcrobotcontroller` (Native Heap), then
    INIT/STOP "Camera Test (Dustin)" 10 times and read it again. Flat = fixed. Baseline after
    the 2026-11-16 install, no OpMode run yet: about 3.4 MB. Raj's `AprilTag Check` and
    `Shooter Tuning` still leak; each INIT of those costs about 28 MB until a power cycle.
  - Re-INIT: INIT, PLAY, STOP, INIT again: the camera should reach STREAMING and show tags.
  - Unplug the camera's USB while running: the TeleOp should keep driving and show NOT WORKING.
  - Frame rate with `TagCameraDm.TAG_THREADS = 1` (avoids a crash in the C AprilTag library that
    Total Chaos saw once) and with `SINGLE_TAGS` off. Both are read once per app run: Restart
    Robot after changing.
- [ ] **Camera hardware.** Strain relief on the camera's USB cable at both ends. Total Chaos's
      hub freezes after hits came from a half-plugged XT30 into the Control Hub, and their dead
      camera from power dips: check every XT30 and the power switch's spade connectors.
- [ ] **Aim from position, not from the tag.** Any visible tag (either alliance) corrects Pedro's
      position. Distance and bearing to the upward CELL come from that position, so aiming keeps
      working when a defender blocks the view. A held button keeps the robot turned at the goal
      while the driver still drives (Pedro's `ManualDrive.headingLock`).
- [ ] **Hub current logging.** Log each hub's total current in the recorder. Voltage drop divided
      by current gives the robot's real resistance, which shows a battery or connector going bad.

- [ ] **Smooth out the power draw (drivetrain + flywheel).** Every flywheel spin-up drops the
      battery about 1.1 V (2026-11-22 recordings: 12.0 -> 10.9 V within 1.5 s, ~9 A through
      ~0.12 ohm). Hard driving on top of that can stack into a 2+ V drop, and below ~9-10 V the
      hubs and camera can drop out. Ideas to weigh:
  - Spin the flywheel up early (it's already at speed when needed) and keep it spinning between
    shots, so the big spin-up current happens once, not every volley.
  - Ramp the flywheel up over ~0.5 s instead of asking for full power at once.
  - A shared current budget: while the flywheel spins up or recovers, cap drivetrain
    acceleration (a slew rate on wheel power; Total Chaos's drive slew rate cut their dip from
    9.5 V to ~10.5 V), and the reverse during hard drive starts.
  - A recovery boost (full power when well under target) recovers faster but makes the dips
    deeper; check it against the battery before keeping it.
  - Measure first: hub current logging (above) plus the existing battery_v column shows which
    loads stack, and per-battery spin-up drops show which batteries are worn.
## Shooter redesign (after the mechanical work)

Current state (2026-11-16): the flywheels are off the robot. The two shooter motors and gears are
still there and spin an empty axle, so no balls can be shot. The code doesn't mind: the shooter
still spins up and the recording still logs its RPM and power. But the shot dips and
flywheel-vs-feed verdicts in the report mean nothing until flywheels are back, and `KV` / `KP`
need retuning for the new flywheels anyway.

Plan: two shooters, physically separate, each with its own motors and transport/gate, and a
3D-printed chute with a servo-driven hood for a variable launch angle.

- [ ] **Two independent `ShooterDm` instances**, each with its own settings (names, directions,
      RPM, gains) and its own transport/gate, so they can fire together, alone, or one after the
      other. Check that Panels can still edit per-shooter settings live.
- [ ] **`HoodDm`.** goBILDA torque servo (holding torque matters more than speed). Angle in
      degrees, calibrated from two protractor measurements; software end stops; settle time
      estimated from the size of the move. Optional: a pot or absolute encoder on the hood axle
      into an analog port, so the code can confirm the angle.
- [ ] **Own Shooter Tuning** with a hood control, logging which shooter fired, to build a
      distance -> hood angle table per shooter at a fixed RPM. A fixed RPM means no waiting for
      the flywheel between spots, and the same recovery after every shot.
- [ ] **Fire only when ready**, per shooter: flywheel at speed and hood settled.

## Shot data (2026-12-01)

- [x] **Shots come from the flywheel's speed dip** (`ShotDetectorDm`), not Square presses: one
      held press fired up to 5 balls, and some presses fired none. Replayed on all five runs of
      2026-12-01: every dip fell while Square was held. A preset saves the last ball's shot:
      camera distance/bearing then, speed at contact (`hit_rpm`, measured), hood then.
- [x] **Only sensor-backed shots count** ("eligible"): camera sending frames, CELL in view,
      hood driven by its servo. Saves refuse otherwise. Fallbacks are for matches, not the chart.
- [x] **Camera that never streams** (20:42-21:06 runs): the USB stream failed to start
      (`setInterfaceAltSetting failed: UVC_ERROR_IO`) and the SDK still said STREAMING, with no
      warning. Now flagged after 2 s with no first frame, with up to 2 stream restarts.
      Untested on a real failure. If it keeps happening: reseat/replace the camera's USB cable,
      check the hub's USB port, and note what was done to the robot just before.
- [ ] First-night numbers (not for comp): CLOSE 34.6 in ~2100 RPM at contact, hood 0.775 (top
      stop); MEDIUM 37.6-37.9 in ~2190, hood 0.765; FAR 49.9 in ~2270 (2206-2312), hood 0.758.
- [ ] Recovery boost: shots drop the wheel 200-400 RPM and power never passes ~55% recovering.

## Hood

- [x] **Found the hood's natural range** (2026-11-27, Hood Range Test, prototype hood): servo
      0.21 (top) to 0.46 (bottom) as wired, so `HoodDm.REVERSED = true`.
- [x] **Rebuilt hood's range** (2026-12-01, Hood Range Test): bottom marked at 0.652 / 0.652 /
      0.662, top at 0.782 / 0.792 (each end within 1%). End stops 0.67-0.775, about 1% inside.
      Range is 0.105 of servo travel (the prototype had 0.22). Placeholder calibration moved onto
      the stops (0.67 = 30 deg, 0.775 = 60 deg), so 1 deg per press is a 0.0035 step and 45 deg
      starts mid-range. Earlier runs that day drove the servo down to 0.52 (below the bottom
      mark) without marking: check nothing strained there.
- [x] **Hood reset for re-meshing** (2026-12-01): touchpad in the Hood Range Test and Shooting
      Test sends the servo to `HoodDm.RESET_POS` (0.655, the bottom mark) and holds; slide the
      gear out, push the carrier onto its bottom stop, slide the gear back in. Dustin is drawing
      a line across both gears at that mesh to check alignment by eye. Not in the match TeleOp.
- [ ] **Carrier cracked** (2026-12-02, PLA) at the front: the solid rib joining the two side
      plates, which carries every finger. Likely cause: printed with the axle vertical, so the
      rib's layers run across its bending load (check the crack against the layer lines). Plan
      (`drawings/hood_rib_fingers.png`): rib deeper OUTWARD (stiffness ~ depth^3; the ball face
      stays put), a steel threaded rod (M4/M5) through the rib and both side plates, chamfers
      where fingers and arms meet the rib, fewer but deeper fingers tapered toward the tip
      (strength ~ width x depth^2; keep hood-finger gaps <= ~22 mm), 5-6 walls. Reprint in PETG
      (on order): tougher between layers but ~40% less stiff, so check finger clearance. The
      transport's fingers must change to match.
- [ ] **Club day 2026-12-03** (real field, shooting at the RED AUDIENCE CELL, tags 34-37; the Shooting
      Test only accepts RED SCORING 30-33, so 46 of 62 shots were marked "CELL not in view").
      The farthest spot needed the hood at its top stop (0.775; 60 deg by the printed parts'
      geometry, not yet measured on the robot): home testing underestimated the height. Dustin is
      redesigning the ramps so 60 deg is the START of the range, going higher. After the reprint: Hood Range Test (new MIN/MAX/RESET_POS), protractor
      calibration, then re-save presets (CLOSE was overwritten at the club: 74.9 in, 2414 RPM,
      hood 0.775). Flywheel findings from that run: battery did not cause the RPM changes (speed
      held within ~10 RPM, 12.95 -> 12.45 V); follow-up shots < 1.2 s apart hit a wheel
      50-120 RPM slow, because recovery uses at most ~0.67 power, then overshoots ~+130 RPM
      (integral wind-up). Fix: recovery boost (full power when > ~100 RPM low) + freeze the
      integral during dips. Robot data backed up to ~/Documents/DeepCharge/robot-backups/2026-12-03.
- [ ] **Shot table (vision/ShotTableDm) has 6 shots** from the 2026-12-10 Shooting Test
      (recordings/2026-12-10): 33.6-38 in at 51 deg / 2220-2250 RPM, 45 in at 52 deg / 2300,
      64.9 in at 60 deg / 2200. Interpolated by distance; in range = 30.6-67.9 in. Gaps: nothing
      under 33 in or between 45 and 65 in; all from straight on, so `offStraightDeg` is unused.
      A 22 in group (60 deg / 2245, shots 86-105) went unsaved: check the video before adding it.
- [ ] **Camera loses the cell's tags while the robot sits still** (2026-12-10 Shooting Test):
      target seen 87% of loops; 8 gaps of 4-24 s, two of them under a save (shots 36, 162).
      Streaming was fine throughout (16-23 fps, no errors). In most gaps no tag at all was found;
      at the audience cell usually only 1-2 of its 4 tags were found even when seen. Exposure is
      on auto (`TagCameraDm.MANUAL_EXPOSURE = false`). Try manual exposure, check the tags for
      glare/damage, and look for people or balls blocking the view in the video.
      Separately, the first run after the install never streamed: USB `set_interface_alt_setting`
      failed (UVC_ERROR_IO) through both restarts; INIT again fixed it.
- [ ] **Club session 2026-12-05** (Shooting Test, 233 balls, aiming at RED AUDIENCE by hand; no
      shooting gate: the transport sat higher and the gate was too shallow for a ball; hood gear
      unmeshed after raising its axle, so the angle was set by hand and the logged hood/angle
      columns mean nothing). Very consistent shooter. Flywheel: back within ~0.4 s (median),
      balls < 0.8 s apart hit ~20-70 RPM low, and the integral wound up during each dip, then
      overshot up to +200 RPM for ~2 s (balls 1.5-3 s apart hit a median 40 RPM fast). Distances
      not usable (measured to RED SCORING). Data: robot-backups/2026-12-05.
      Done after it (not yet tried on the robot): `ShooterDm.ANTI_WINDUP` (the integral still builds
      during a dip, then drops back to its pre-shot value once the wheel is back up to the
      target; recovery unchanged); Shooting Test aims at our live up cell, alliance picked in INIT.
      Next sessions: check the overshoot is gone (`shooter_windup_cut`, hit RPM vs gap), then
      save presets at real distances.
- [ ] Gear slop: mark each end approaching from both directions (all marks so far came from the
      same side), to see how much the hood lags a direction change.
- [x] ~~**Hood Speed Test**~~ removed 2026-12-05 to shorten the Driver Station list, with Camera
      Test and Hive Vision Tour (all in git history; Raj's test/example OpModes hidden too). Was
      (written 2026-12-02, never run): Cross swings the hood end stop to
      end stop (R1 = automatic, for a video for the coaches); Square / Triangle / Circle jump to
      CLOSE / MEDIUM / FAR (hood + RPM), L1 cycles them, and the flywheel's time to speed is
      logged to `dm_hood_speed_*.csv`. The hood's own travel time must come from the video
      (frame count) -> set `HoodDm.SETTLE_MS` / `SETTLE_MS_PER_DEG` from it.
- [ ] Calibrate angles: protractor at two servo positions -> `HoodDm.CAL_POS_A/B`, `CAL_ANGLE_A/B`.
- [ ] Remember the last commanded hood position between runs, so the first press doesn't jump.

## Shot table

- [ ] **Three shot presets** (CLOSE / MEDIUM / FAR) with "Shooting Test (Dustin)": at each spot,
      tune RPM and hood until shots go in, save with L1+R1+L2+R2. Then prove AUTO (Y) switches
      between them as the robot moves. Presets: `/sdcard/FIRST/dustin/shot_presets.txt`.
- [ ] Copy the proven presets into the code (so a new robot or a wiped hub has them), and put
      AUTO in the match TeleOp.
- [ ] Replace the three steps with a curve through the presets (distance -> RPM and hood), and
      `vision/ShotWindowDm` with "near a preset or on the curve".

## Found in the recordings (2026-11-22 review)

- [ ] **Panels froze the OpMode for up to 2.1 s** (club day, hub-clock 05-21 16:22-16:23: stalls
      of 1.8, 2.1, 1.2 s). Each time the hub log shows the OpMode waiting on Panels' web server
      ("Long monitor contention with owner NanoHttpd") right after a browser connection broke
      ("Broken pipe"). The motors keep their last power meanwhile: a robot that ignores the
      sticks, like competition 1's haywire match. For now: close Panels on every laptop and phone
      while driving, unless it's needed. Code: a DashboardDm switch to stop sending to Panels
      (Driver Station only), or send at a few Hz, and keep it off for matches.
- [ ] **Pinpoint glitches are still happening:** 19 I2C errors on the club day and 2026-11-22. One
      (club day, 16:16:34) came with a 97 in, 62 deg pose jump; another (16:11:36) was a 45 in
      out-and-back in one loop with no I2C error logged. Check the Pinpoint cable again (see
      "Pinpoint I2C" above), and reject single-loop pose outliers in PedroDriveDm (see "Pinpoint
      fallback").
- [ ] **Battery got down to 9.1-9.5 V** at the end of the 2026-11-22 session (robot sitting
      still at the start): swap to a charged battery sooner; BATTERY LOW events flag it.
- [x] POSE_JUMP_IN raised from 3 to 6 in: 3 in per loop is just fast driving.

## Transport servo (transportLeft) died

Found 2026-11-22: it doesn't turn on any port (cable-swap test), though the code commands it
and the hub logs no fault. The recordings show how it was used: it runs whenever the intake is
on, including while the gate (transportRight) is stopped, i.e. pushing balls that wait at the
gate. 1064 s of that across the recordings, 172 s in one club-day TeleOp run, up to 3 minutes
in a single stretch today. A servo pushing against stopped balls is stalled, and stalled servos
overheat and burn out. Likely cause, not proven.
- [ ] Replace the servo; check the transport turns freely by hand first.
- [ ] Stall protection in TransportDm: while the gate is stopped, run transportLeft only for a
      few seconds after the intake starts (or pulse it), not continuously. A ball sensor at the
      gate would make it exact.

## Hardware that may be missing

Every subsystem looks its parts up with `lib/HardwareDm` (missing or failing = null, logged) and
the match TeleOp and shooting test run each part through `lib/GuardDm` (an exception costs that
part one loop, and is recorded). The shooter is one motor, `shooterBottom` (the second motor,
`shooterTop`, was removed from the code 2026-12-09; its config entry can go once that's installed).
- [ ] Still required: the drivetrain motors and the Pinpoint (Pedro won't start without them).
      Make the drive optional too, or fall back to the IMU (see Pinpoint fallback).
- [ ] The camera test doesn't use GuardDm yet.

## Autos

- [ ] **Tour autos** (`auto/`, written 2026-12-04/05, not yet run). One course (shoot at START,
      garden, far spot B, flower 1, spot, flower 2, spot; Raj's positions and lanes, blue mirrored),
      three OpModes: **Hive Vision Tour** (drive only: hive state, tips, tags in view, % each CELL
      seen per stay/drive = blind spots), **Tour Shoot - Camera** and **Tour Shoot - Odometry**
      (really shoot: aim, distance -> CLOSE/MEDIUM/FAR preset, feed; every ball logged with BOTH
      measures in `dm_tour_*_shots_*.csv`). Odometry needs the CELLs' field spots
      (`vision/CellSpotsDm`, `/sdcard/FIRST/dustin/tour_cell_spots.txt`): run the camera one
      first, it measures and saves them. Turn the DS 30 s timer off. Presets need re-saving after
      the hood reprint. Next: compare the two; plot what was seen where; hive-aware pathing.
- [ ] Copy back the autos that are needed (Red/Blue Flower), suffixed `Dm`, with the recorder.
- [ ] Wait for flywheel speed instead of fixed spin-up timers (same idea as PR #2).
- [ ] Alternate shooting spots when the usual one is defended, once aiming from position works.

## Housekeeping

- [ ] Bring Raj's master into `mainline` whenever it moves (keep `mainline`'s FlowerGate
      and Transport values over Raj's d13234b / 910cea5).
- [ ] Refresh the driver card once the controls settle.
- [ ] Driver Y does nothing in the Pedro TeleOp (it was the backup TeleOp's velocity-mode toggle);
      free for something else.
