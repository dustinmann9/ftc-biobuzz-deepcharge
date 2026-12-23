# 2026-12-17 practice

Pulled from the robot on 2026-12-19. This was the last practice with the surgical-tubing shooting gate and two flywheel motors.

- `robotControllerLog-*.txt`: the robot app logs from 12-12 17:42 through 12-17. On the second file the robot's clock read 1969.
- `analysis/dm_teleop_pedro_*.csv`: TeleOp (Dustin) recordings, logged every loop.
- Pinpoint: about 10 single failed reads in roughly 1.5 h of TeleOp. It never dropped out.
- Flywheel dips: 458 dips, average 154 RPM, std dev 41 (27%), recovery about 460 ms. Used as the "tubing" comparison on 12-22.
