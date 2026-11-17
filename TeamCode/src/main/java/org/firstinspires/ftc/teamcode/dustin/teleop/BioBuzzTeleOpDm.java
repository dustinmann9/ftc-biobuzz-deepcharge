package org.firstinspires.ftc.teamcode.dustin.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.dustin.drive.DriveTrainDm;
import org.firstinspires.ftc.teamcode.dustin.drive.PedroDriveDm;

/**
 * The normal TeleOp: drives through Pedro, heading from the Pinpoint. Runs on its own --
 * no auto needed first.
 * If it won't init or drives strangely, run "BioBuzz TeleOp (Backup)" instead.
 * Controls are listed in BioBuzzTeleOpBase.
 */
@TeleOp(name = "BioBuzz TeleOp (Dustin)", group = "Dustin")
public class BioBuzzTeleOpDm extends BioBuzzTeleOpBaseDm {

    @Override
    protected DriveTrainDm createDrive(HardwareMap hardwareMap) {
        return new PedroDriveDm(hardwareMap);
    }
}
