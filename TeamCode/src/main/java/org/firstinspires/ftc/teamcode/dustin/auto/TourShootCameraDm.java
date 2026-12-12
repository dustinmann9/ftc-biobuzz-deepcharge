package org.firstinspires.ftc.teamcode.dustin.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Drives the tour course and shoots, aiming and measuring the distance with the camera. Measures and saves the CELLs' field spots for the odometry version: run this one first.
 * Everything else (course, settings, screen, files) is in HiveTourBaseDm.
 */
// @Autonomous(name = "Tour Shoot - Camera (Dustin)", group = "Dustin")   // hidden from the Driver Station list 2026-12-12 for competition (MAIN = Flower Shoot, SECONDARY = Park); uncomment to bring back
public class TourShootCameraDm extends HiveTourBaseDm {
    public TourShootCameraDm() {
        super(ShotSource.CAMERA, "dm_tour_camera");
    }
}
