# 2026-12-12: Wu League Tournament (USWAWULT)

Pulled from the robot during the day. Times are robot-clock (PST).

## robotControllerLog (the full robot log, in time order)

| File | Covers |
|---|---|
| robotControllerLog-to-1143.txt | 12-11 21:24 to 12-12 11:43 (practice, morning autos) |
| robotControllerLog-1150-to-1353.txt | 11:50 to 13:53 (Q4, Q11) |
| robotControllerLog-1353-to-1510.txt | 13:53 to 15:10 (Q17, Q24) |

11:43 to 11:50 is missing (overwritten on the robot before it was pulled).
Q37 was not pulled: the robot was not with us after the event.

## matchlogs (FTC SDK per-OpMode logs; the robot keeps only the latest per OpMode)

| File | Run |
|---|---|
| 1132-practice-RED-MAIN-auto.txt | practice, red main |
| 1135-practice-BLUE-MAIN-auto.txt | practice, blue main (first run of blue) |
| Q4-RED-MAIN-auto.txt, Q4-TeleOp.txt | Q4: won, ~90 pts, 7/7 in auto, 3 tips (1 auto) |
| 1245-practice-RED-MAIN-auto-stopped.txt | practice, red main stopped at ~20 s |
| Q11-BLUE-MAIN-auto.txt | Q11: 4 tips (1 auto) |
| Q17-RED-MAIN-auto.txt, Q17-TeleOp.txt | Q17: 5 tips (2 auto) |
| Q24-TeleOp-after-restart.txt | Q24: won ~64 pts, 2 tips (1 auto), missed TeleOp park |

The Q11 TeleOp and Q24 auto match logs were overwritten on the robot; both are in the
robotControllerLog files.

## analysis

Q24 TeleOp recordings (sticks, pose, heading every loop), before and after the drivers
restarted TeleOp. The Pinpoint went dead at 41 s into TeleOp (15:09:28) and stayed dead for the
rest of the match: pose reads 0, 0, 0 in both files from then on. Field-centric heading froze,
so the controls went "haywire". The workaround is BACK (robot-centric); restarting the OpMode
did not help.
