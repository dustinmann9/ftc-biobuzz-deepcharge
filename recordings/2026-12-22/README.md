# 2026-12-22 back-to-back feeding and the flywheel boost

Both transport axles are now belted to the `transport2` motor. The transport servos are removed (they are still in the config, and the code handles them missing). The shooting gate is now a gecko wheel instead of surgical tubing. The transport sits 25 mm from the launch ramp because the motor pillar is in the way; a reprint is coming.

Before the boost (runs up to 17:16): each ball dropped the wheel 150-280 RPM. Recovery took 0.4-1.0 s with the motor at only 0.50-0.64 power, so the third ball of a quick volley came out weak.

`ShooterDm.BOOST_BELOW_RPM = 60` was deployed at 17:40. Once the wheel has been at speed, any dip of more than 60 RPM below target gets full power until the wheel is back. The `shooter_boost` column shows when it ran.

| Run | Shots | Wheel speed at contact, 95% of shots | Dip std dev | Recovery |
|---|---|---|---|---|
| 17:07, no boost | 26 | | 48 RPM (26%) | 0.4-1.0 s |
| 17:43, boost | 63 | -45 to +43 RPM | 31 RPM (21%) | ~317 ms |
| 18:04, boost | 61 | -41 to +38 RPM | 24 RPM (17%) | ~330 ms |

Make rate was over 90%, judged by eye. The 17:43 and 18:04 runs are the baseline for the transport reprint. When balls are lined up, the transport feeds one every ~450 ms.

The 17:43 and 18:04 runs were analysed from `dm_shots_1797990185131.csv` and `dm_shots_1797991469934.csv`.
