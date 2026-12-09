package org.firstinspires.ftc.teamcode.dustin.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;

/**
 * goBILDA RGB Indicator Lights (3118-0808-0002) for the drivers, on servo ports, configured as
 * servos named SHOT_LIGHT (red / yellow / green: can the robot shoot now, see
 * AimingDm.updateLights) and, optionally, HIVE_LIGHT. Either, both or neither may be fitted. The color is set by the pulse width: about 1100 us red,
 * through orange, yellow, green (1500 us), azure and blue, to violet near 1900 us; above 1900 us
 * is solid white; below about 1000 us is off. Total Chaos uses red 1120, green 1500, white 2200.
 *
 * Missing lights (not in the robot config) are fine: nothing happens, the dashboard says so.
 * Colors are only sent when they change, to save hub commands.
 */
@Configurable
public class IndicatorLightsDm implements SubsystemDm {

    public static String HIVE_LIGHT = "hiveLight";
    public static String SHOT_LIGHT = "shotLight";
    /** On/off time of a blinking light, ms. */
    public static double BLINK_MS = 250;

    /** Pulse widths, microseconds. Adjust here to match colors by eye. */
    public enum Color {
        OFF(500), RED(1120), ORANGE(1170), YELLOW(1280), GREEN(1500), AZURE(1610), BLUE(1720),
        VIOLET(1900), WHITE(2200);

        public final double micros;

        Color(double micros) {
            this.micros = micros;
        }
    }

    private static final double MIN_US = 500, MAX_US = 2500;

    private final ServoImplEx hiveLight, shotLight;   // null if missing
    private Color hiveColor = Color.OFF, shotColor = Color.OFF;
    private boolean hiveBlink, shotBlink;
    private double sentHive = -1, sentShot = -1;

    public IndicatorLightsDm(HardwareMap hardwareMap) {
        hiveLight = open(hardwareMap, HIVE_LIGHT);
        shotLight = open(hardwareMap, SHOT_LIGHT);
    }

    private static ServoImplEx open(HardwareMap hardwareMap, String name) {
        try {
            ServoImplEx light = hardwareMap.tryGet(ServoImplEx.class, name);
            if (light != null) {
                light.setPwmRange(new PwmControl.PwmRange(MIN_US, MAX_US));
            }
            return light;
        } catch (RuntimeException error) {
            return null;
        }
    }

    public void setHive(Color color, boolean blink) {
        hiveColor = color;
        hiveBlink = blink;
    }

    public void setShot(Color color, boolean blink) {
        shotColor = color;
        shotBlink = blink;
    }

    @Override
    public void update() {
        boolean blinkOff = (System.nanoTime() / 1_000_000L / (long) Math.max(1, BLINK_MS)) % 2 == 1;
        sentHive = send(hiveLight, hiveBlink && blinkOff ? Color.OFF : hiveColor, sentHive);
        sentShot = send(shotLight, shotBlink && blinkOff ? Color.OFF : shotColor, sentShot);
    }

    private static double send(ServoImplEx light, Color color, double sent) {
        if (light == null || color.micros == sent) {
            return sent;
        }
        try {
            light.setPosition((color.micros - MIN_US) / (MAX_US - MIN_US));
            light.setPwmEnable();
        } catch (RuntimeException ignored) {
            // A light is never worth stopping the OpMode for.
        }
        return color.micros;
    }

    @Override
    public void report(DashboardDm dashboard) {
        dashboard.section("LIGHTS");
        dashboard.addData("HIVE light", hiveLight == null ? "MISSING '" + HIVE_LIGHT + "' in robot config"
                : hiveColor + (hiveBlink ? " blinking" : ""));
        dashboard.addData("SHOT light", shotLight == null ? "MISSING '" + SHOT_LIGHT + "' in robot config"
                : shotColor + (shotBlink ? " blinking" : ""));
    }

    @Override
    public void record(MatchRecorderDm recorder) {
        recorder.put("light_hive", hiveColor + (hiveBlink ? "_BLINK" : ""));
        recorder.put("light_shot", shotColor + (shotBlink ? "_BLINK" : ""));
    }

    @Override
    public void stop() {
        for (ServoImplEx light : new ServoImplEx[] {hiveLight, shotLight}) {
            if (light != null) {
                try {
                    light.setPwmDisable();
                } catch (RuntimeException ignored) {
                    // nothing to do
                }
            }
        }
    }
}
