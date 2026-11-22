package org.firstinspires.ftc.teamcode.dustin.lib;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.Consumer;

/**
 * Hardware that may or may not be there. A missing or broken part costs its own job, never the
 * OpMode: the robot runs with whatever is installed.
 *
 *   DcMotorEx intake = HardwareDm.get(hardwareMap, DcMotorEx.class, "intake",
 *           m -> m.setDirection(DcMotorSimple.Direction.REVERSE));
 *
 * returns null when the name isn't in the robot configuration, is the wrong kind of device, or
 * its setup throws; the reason goes to the robot log. Callers check for null before each use.
 *
 * Note a part that is unplugged but still in the configuration is NOT null: the hub can't tell
 * an empty motor or servo port from a working one. Encoders (e.g. ShooterDm) can.
 */
public final class HardwareDm {

    private HardwareDm() {
    }

    public static <T> T get(HardwareMap hardwareMap, Class<T> type, String name, Consumer<T> setUp) {
        T device;
        try {
            device = hardwareMap.tryGet(type, name);
        } catch (RuntimeException error) {
            LogDm.warn("hardware '%s' (%s): lookup failed: %s", name, type.getSimpleName(), error);
            return null;
        }
        if (device == null) {
            LogDm.info("hardware '%s' (%s): not in the robot configuration", name, type.getSimpleName());
            return null;
        }
        if (setUp != null) {
            try {
                setUp.accept(device);
            } catch (RuntimeException error) {
                LogDm.warn("hardware '%s' (%s): setup failed, not used: %s", name, type.getSimpleName(), error);
                return null;
            }
        }
        return device;
    }

    public static <T> T get(HardwareMap hardwareMap, Class<T> type, String name) {
        return get(hardwareMap, type, name, null);
    }
}
