package org.firstinspires.ftc.teamcode.dustin.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Drives the tour course with nothing else running, to find the camera's blind spots.
 * Everything else (course, settings, screen, files) is in HiveTourBaseDm.
 */
@Autonomous(name = "Hive Vision Tour (Dustin)", group = "Dustin")
public class HiveTourDm extends HiveTourBaseDm {
    public HiveTourDm() {
        super(ShotSource.NONE, "dm_hive_tour");
    }
}
