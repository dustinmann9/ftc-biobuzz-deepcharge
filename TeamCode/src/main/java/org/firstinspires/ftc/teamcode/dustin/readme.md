# dustin/

Dustin's working copy of the BioBuzz TeleOp (Pedro drive), so it can change without touching
anyone else's code. It shows on the Driver Station as "BioBuzz TeleOp (Dustin)", in the "Dustin"
group. No backup TeleOp yet.

**How to run each test (buttons, steps, files): [docs/README.md](docs/README.md).** The test
OpModes are Hood Range Test, Hood Speed Test, Shooting Test, Camera Test, and the tour autos in
`auto/` (Hive Vision Tour, Tour Shoot - Camera, Tour Shoot - Odometry).

"Camera Test (Dustin)" is a copy of it run from one gamepad, with the AprilTag camera
(`subsystems/TagCameraDm`): the D-pad picks a CELL and the dashboard shows its range, bearing
and tag ids.

Rules that keep merging conflict-free:

- Only files in this folder change on this branch. Never edit code outside `dustin/`.
- Everything this folder uses is copied in, with a `Dm` suffix (`ShooterDm`, `PedroDriveDm`...),
  so a change elsewhere can't break these OpModes. Panels lists `@Configurable` classes by name,
  so the suffix also keeps their settings apart.
- `drive/ConstantsDm` is this folder's own copy of the Pedro tuning.
- Every OpMode here records each loop to `/sdcard/FIRST/analysis/dm_*.csv` (`lib/MatchRecorderDm`).
  `python3 dustin/tools/match_report.py <folder>` summarises them.

Started from `master` at `be9fe4f`. The match recorder and the browser-gamepad setting
(`DriverSettingsDm.ALLOW_BROWSER_GAMEPAD`, off by default) are built in.

Deploying this branch installs everything on the branch: all the other OpModes plus these.
