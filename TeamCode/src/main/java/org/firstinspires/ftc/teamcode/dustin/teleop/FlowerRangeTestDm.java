package org.firstinspires.ftc.teamcode.dustin.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.dustin.lib.ButtonDm;
import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.LogDm;
import org.firstinspires.ftc.teamcode.dustin.subsystems.FlowerGateDm;

/**
 * Finds the flower gate servo's range: step it through its travel and note the positions for
 * up (FlowerGateDm.HOME_POSITION) and down (FlowerGateDm.ROTATED_POSITION).
 *
 * Nothing moves until the first D-pad press, which sends the servo to FlowerGateDm.HOME_POSITION.
 * Go slowly near the ends: stop a step short of anything that strains or buzzes.
 *
 * GAMEPAD 1:
 *   D-pad Up / Down     position + / - STEP; hold to repeat every REPEAT_MS
 *   D-pad Right / Left  position + / - FINE_STEP (no repeat)
 *   Square (x)          mark this position as UP (home)
 *   Triangle (y)        mark this position as DOWN (rotated)
 *   Circle (b)          go back and forth between the marked UP and DOWN, to check them
 * Marks go to the robot log ("DeepCharge: flower range"). Then set FlowerGateDm.HOME_POSITION and
 * ROTATED_POSITION to them (Panels to try, then in the code to keep).
 * Follows FlowerGateDm.REVERSED, so the numbers match FlowerGateDm's.
 */
@Configurable
@Disabled   // hidden from the Driver Station list 2026-12-12 for competition; delete this line to bring it back
@TeleOp(name = "Flower Range Test (Dustin)", group = "Dustin")
public class FlowerRangeTestDm extends LinearOpMode {

    public static double STEP = 0.01;
    public static double FINE_STEP = 0.002;
    public static double REPEAT_MS = 200;

    private final ButtonDm.Group buttons = new ButtonDm.Group();
    private final ButtonDm up       = buttons.add(() -> gamepad1.dpad_up);
    private final ButtonDm down     = buttons.add(() -> gamepad1.dpad_down);
    private final ButtonDm fineUp   = buttons.add(() -> gamepad1.dpad_right);
    private final ButtonDm fineDown = buttons.add(() -> gamepad1.dpad_left);
    private final ButtonDm markUp   = buttons.add(() -> gamepad1.x);
    private final ButtonDm markDown = buttons.add(() -> gamepad1.y);
    private final ButtonDm swap     = buttons.add(() -> gamepad1.b);

    @Override
    public void runOpMode() {
        DashboardDm dashboard = new DashboardDm(telemetry);
        Servo servo = hardwareMap.tryGet(Servo.class, FlowerGateDm.NAME);
        boolean continuous = servo == null && hardwareMap.tryGet(CRServo.class, FlowerGateDm.NAME) != null;
        if (servo != null) {
            servo.setDirection(FlowerGateDm.REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        }
        double position = FlowerGateDm.HOME_POSITION;
        double markedUp = Double.NaN, markedDown = Double.NaN;
        boolean started = false, atDown = false;

        while (opModeInInit()) {
            dashboard.addLine("Flower Range Test: press PLAY. Nothing moves until the first D-pad press.");
            dashboard.addLine(servo != null ? String.format("The first press sends the servo to %.3f (HOME_POSITION).", position)
                    : continuous ? "'" + FlowerGateDm.NAME + "' is configured as a CONTINUOUS rotation servo: it has no"
                    + " positions. Change it to Servo in the robot config."
                    : "NO SERVO: '" + FlowerGateDm.NAME + "' isn't in the robot config");
            dashboard.update();
        }

        while (opModeIsActive()) {
            buttons.update();
            double step = up.repeated(REPEAT_MS) ? STEP : down.repeated(REPEAT_MS) ? -STEP
                    : fineUp.pressed() ? FINE_STEP : fineDown.pressed() ? -FINE_STEP : 0;
            if (step != 0) {
                if (started) {
                    position = Range.clip(position + step, 0, 1);
                }
                started = true;
            }
            if (markUp.pressed()) {
                markedUp = position;
                LogDm.info("flower range: UP marked at %.3f", position);
                gamepad1.rumble(200);
            }
            if (markDown.pressed()) {
                markedDown = position;
                LogDm.info("flower range: DOWN marked at %.3f", position);
                gamepad1.rumble(200);
            }
            if (swap.pressed() && !Double.isNaN(markedUp) && !Double.isNaN(markedDown)) {
                atDown = !atDown;
                position = atDown ? markedDown : markedUp;
                started = true;
            }
            if (servo != null && started) {
                servo.setPosition(position);
            }

            dashboard.addData("Position", started ? String.format("%.3f", position) : "not moved yet (press the D-pad)");
            dashboard.addData("Marked UP (Square)", Double.isNaN(markedUp) ? "--" : String.format("%.3f", markedUp));
            dashboard.addData("Marked DOWN (Triangle)", Double.isNaN(markedDown) ? "--" : String.format("%.3f", markedDown));
            dashboard.addData("Now in FlowerGateDm", String.format("HOME %.3f, ROTATED %.3f%s", FlowerGateDm.HOME_POSITION,
                    FlowerGateDm.ROTATED_POSITION, FlowerGateDm.REVERSED ? " (REVERSED)" : ""));
            dashboard.addLine("D-pad Up/Down +/-" + STEP + " (hold), Right/Left +/-" + FINE_STEP
                    + ", Circle = back and forth between the marks");
            if (servo == null) {
                dashboard.addLine(continuous ? "CONTINUOUS rotation servo in the config: no positions to find"
                        : "NO SERVO '" + FlowerGateDm.NAME + "' in the robot config");
            }
            dashboard.update();
        }
    }
}
