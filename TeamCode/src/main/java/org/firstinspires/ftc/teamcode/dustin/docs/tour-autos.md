# Tour autos (Dustin)

**Type:** Autonomous. **Code:** `auto/HiveTourBaseDm.java` (everything), plus `HiveTourDm`,
`TourShootCameraDm`, `TourShootOdometryDm` (one line each). Settings in Panels: `HiveTourBaseDm`.

Three autos drive the same match-like course:

| Driver Station name | What it does |
|---|---|
| **Hive Vision Tour (Dustin)** | Drives only, nothing else runs. Where can the camera see the cells, and where can't it? |
| **Tour Shoot - Camera (Dustin)** | Drives and really shoots. Aims and measures the distance with the **camera**. Also measures where each cell is on the field and saves it |
| **Tour Shoot - Odometry (Dustin)** | Drives and really shoots. Aims and measures the distance from **Pedro's pose** and the saved cell positions. The camera is never used for the shot |

All three track both hives the whole time and count tips.

## The course (red; blue is the same turned half a turn around the field center)

1. **Start** (9, 80), against the wall facing our up cell: shoot the preloads
2. **Garden** (11-15, 128): the balls along the start wall. Stay 1.5 s
3. **Shooting spot B** (126, 67), the far side, facing the other cell (should be SCORING once the
   preloads tip the hive): shoot
4. **Flower 1** (54, 112), pull back into it at (54, 123). Stay 1.5 s
5. **Shooting spot**: shoot
6. **Flower 2**: back into it at (134, 87). Stay 1.5 s
7. **Shooting spot**: shoot, then hold there

The positions are Raj's tested ones, and the drives use the lanes his autos use (y 106-110 above
the hive base). Coordinates are in Raj's frame: (0,0) bottom-right, red starts against the x = 0
wall. Every position can be changed in Panels.

**Which shooting spot:** spot B every time, by default. With `FOLLOW_UP_CELL` on, the robot goes
to whichever spot faces our up cell: spot A (21, 80) on the start side, or spot B. In both cases
the screen's "Spot by hive state" line says which one the hive state would pick. These autos
don't make the hive tip by themselves unless the shots score. To test `FOLLOW_UP_CELL`, tip the
hive by hand.

## Before you start

- **Turn the Driver Station's 30 s auto timer off** (tap it). The course takes over a minute.
- In INIT: **Circle [b] = RED, Cross [a] = BLUE**. Put the robot at that alliance's match start:
  the screen says where. No other buttons are used; the robot drives itself.
- Watch the first run with a hand on STOP: the routes haven't been tried on the field yet.
- **Shoot autos:**
  - Re-save the shot presets after the hood reprint (Shooting Test). Until then: the old presets,
    or 2190 RPM / hood 0.765 (`FALLBACK_RPM`, `FALLBACK_HOOD_POS`).
  - Load 3 preloads. The intake picks up at the garden and flowers.
  - **Run Tour Shoot - Camera before Tour Shoot - Odometry.** The odometry one needs the cell
    positions the camera one saves (`/sdcard/FIRST/dustin/tour_cell_spots.txt`). INIT of the
    odometry auto shows whether they're there. A cell never measured uses the same cell of the
    other alliance, mirrored.

## What happens at each shooting spot (shoot autos)

1. **Aim** at the cell the spot faces. Camera: turn by the camera's bearing until it's within
   2 degrees for 3 frames in a row; the distance is the middle of the last 5 range readings.
   Odometry: turn toward the saved cell position; the distance is from the pose. At most 2 s,
   and never more than 25 degrees from the planned heading (5 degrees at the start, against the
   wall).
2. **Set up:** the saved preset nearest that distance sets the flywheel and hood. No distance or
   no presets: the fallback numbers.
3. **Wait** for the flywheel (within 50 RPM) and the hood, at most 3 s.
4. **Feed** for 2.5 s (3 s for the preloads). Balls are counted from the flywheel's dips.

Between shots the intake and transportLeft run and transportRight waits, as in Raj's autos.

## Reading the screen

- **SHOOTING** (shoot autos): flywheel target/actual, hood, the current volley (aim, spin up,
  feed, balls), the distance used and where it came from, the preset, and the *other* measure
  right now (odometry distance in the camera auto, camera distance in the odometry auto). Earlier
  volleys are listed below it.
- **FIELD STATE:** which cell of each hive is up and how sure (in view / N s ago / inferred),
  tips counted, each cell's tag height.
- **TAGS IN VIEW:** whether the camera works; for each cell, the tag ids in view, how much of
  the cluster was found, distance, height and bearing, or `--`.
- **WHAT EACH PLACE SAW:** for each stay and drive, the percent of loops each cell was in view
  (RS/RA = red SCORING/AUDIENCE, BS/BA = blue). **A row of zeros is a blind spot.**

## Files (`/sdcard/FIRST/analysis/`)

Prefix `dm_hive_tour`, `dm_tour_camera` or `dm_tour_odometry`:

- `<prefix>_<time>.csv`: every loop. Pose, step, which cells are in view, tag ids, heights,
  hive state, and in the shoot autos the shooter, hood, intake and transport
- `<prefix>_summary_<time>.csv`: one row per stay, drive and tip, with the % each cell was seen
- `<prefix>_shots_<time>.csv` (shoot autos): one row per ball (BALL) and per volley (VOLLEY).
  Every ball has **both** measures (camera range and bearing, odometry range and bearing), so the
  two autos can be compared shot by shot, whichever one aimed

Plus `/sdcard/FIRST/dustin/tour_cell_spots.txt`, written at STOP by Tour Shoot - Camera.
