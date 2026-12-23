# 2026-12-19 first transport2 motor tests

The flywheel-side transport axle now runs on a goBILDA 312 RPM motor, `transport2`, on Control Hub motor port 1, where `shooterTop` was. That left the flywheel with one motor.

- Shooting Test (Dustin), with `WAIT_FOR_FLYWHEEL = false`: holding Square feeds nonstop.
- The first runs had the motor backwards. `STAGE2_MOTOR_REVERSED = true` fixed it (deployed 14:21).
- `analysis/dm_shooting_test_*.csv`: logged every loop. `dm_shots_*.csv`: one row per detected shot. `*_settings.txt`: the Panels values used.
