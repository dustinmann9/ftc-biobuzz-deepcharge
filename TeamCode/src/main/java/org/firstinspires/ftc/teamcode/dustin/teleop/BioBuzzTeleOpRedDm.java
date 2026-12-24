package org.firstinspires.ftc.teamcode.dustin.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dustin.drive.DriveTrainDm;
import org.firstinspires.ftc.teamcode.dustin.drive.PedroDriveDm;
import org.firstinspires.ftc.teamcode.dustin.vision.HiveStateDm;

/**
 * The normal TeleOp for a RED match: drives through Pedro, heading from the Pinpoint. Runs on
 * its own -- no auto needed first. Its twin is BioBuzzTeleOpBlueDm; everything else is in
 * BioBuzzTeleOpBaseDm (controls listed there).
 *
 * One OpMode per alliance, like the autos, so the alliance can't be left on the wrong one
 * (2026-12-12: Q11 and Q24 were BLUE matches run as RED, aiming at the red HIVE).
 */
@TeleOp(name = "RED TeleOp (Dustin)", group = "Dustin")
public class BioBuzzTeleOpRedDm extends BioBuzzTeleOpBaseDm {

    @Override
    protected HiveStateDm.Alliance alliance() {
        return HiveStateDm.Alliance.RED;
    }

    @Override
    protected DriveTrainDm createDrive(HardwareMap hardwareMap) {
        return new PedroDriveDm(hardwareMap);
    }
}
