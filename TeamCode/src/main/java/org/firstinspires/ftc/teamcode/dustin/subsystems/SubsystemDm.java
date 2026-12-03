package org.firstinspires.ftc.teamcode.dustin.subsystems;

import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;

/**
 * One part of the robot (intake, transport, shooter...). Teleop and auto both talk to these,
 * so a mechanism is written once and used everywhere.
 *
 * The one rule: update() must never wait. No sleep(), no while(busy). Remember a state and
 * check it again next loop instead.
 */
public interface SubsystemDm {

    /** Called once per loop. Sends the current command to the hardware. */
    void update();

    /** Adds this subsystem's lines to the dashboard. */
    void report(DashboardDm dashboard);

    /** Adds this subsystem's columns to the match recording. Put the same columns every loop. */
    default void record(MatchRecorderDm recorder) { }

    /** Turns everything off. Safe to call any time. */
    void stop();
}
