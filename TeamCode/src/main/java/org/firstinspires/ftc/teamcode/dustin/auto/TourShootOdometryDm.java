package org.firstinspires.ftc.teamcode.dustin.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Drives the tour course and shoots, aiming and measuring the distance from Pedro's pose and the CELLs' saved field spots (from Tour Shoot - Camera), never from the camera.
 * Everything else (course, settings, screen, files) is in HiveTourBaseDm.
 */
// @Autonomous(name = "Tour Shoot - Odometry (Dustin)", group = "Dustin")   // hidden from the Driver Station list 2026-12-12 for competition (MAIN = Flower Shoot, SECONDARY = Park); uncomment to bring back
public class TourShootOdometryDm extends HiveTourBaseDm {
    public TourShootOdometryDm() {
        super(ShotSource.ODOMETRY, "dm_tour_odometry");
    }
}
