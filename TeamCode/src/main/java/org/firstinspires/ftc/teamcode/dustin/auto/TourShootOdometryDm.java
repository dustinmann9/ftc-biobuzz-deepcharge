package org.firstinspires.ftc.teamcode.dustin.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Drives the tour course and shoots, aiming and measuring the distance from Pedro's pose and the CELLs' saved field spots (from Tour Shoot - Camera), never from the camera.
 * Everything else (course, settings, screen, files) is in HiveTourBaseDm.
 */
@Autonomous(name = "Tour Shoot - Odometry (Dustin)", group = "Dustin")
public class TourShootOdometryDm extends HiveTourBaseDm {
    public TourShootOdometryDm() {
        super(ShotSource.ODOMETRY, "dm_tour_odometry");
    }
}
