package org.firstinspires.ftc.teamcode.dustin.lib;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * A gamepad button. down() asks if it is held; pressed()/released() catch the moment it changes.
 *
 * Toggle buttons are opt-in: make them with Group.toggle() and they flip themselves on every
 * press, so there is no "if (pressed()) toggle();" line to forget.
 */
public class ButtonDm {

    private final BooleanSupplier source;
    private final boolean isToggle;
    private boolean now, before;
    private boolean on;
    private long nextRepeatNanos;

    private ButtonDm(BooleanSupplier source, boolean isToggle) {
        this.source = source;
        this.isToggle = isToggle;
    }

    /** Reads the gamepad. Group.update() calls this once per loop for every button. */
    public void update() {
        before = now;
        now = source.getAsBoolean();
        if (isToggle && pressed()) {
            on = !on;
        }
    }

    /** Is the button held down right now? */
    public boolean down() {
        return now;
    }

    /** Was the button just pushed down? True for one loop per press. */
    public boolean pressed() {
        return now && !before;
    }

    /** Was the button just let go? */
    public boolean released() {
        return !now && before;
    }

    /**
     * Hold to repeat: true when the button is pushed, then again every intervalMs while it's
     * held (like a key on a keyboard). Call once per loop, and only from one place per button.
     */
    public boolean repeated(double intervalMs) {
        long now = System.nanoTime();
        if (pressed()) {
            nextRepeatNanos = now + (long) (intervalMs * 1e6);
            return true;
        }
        if (this.now && now >= nextRepeatNanos) {
            nextRepeatNanos = now + (long) (intervalMs * 1e6);
            return true;
        }
        return false;
    }

    /** Toggle buttons only: is it currently switched on? */
    public boolean isOn() {
        return on;
    }

    /** Toggle buttons only: force the state, e.g. to start with the intake running. */
    public void setOn(boolean on) {
        this.on = on;
    }

    /** A set of buttons that get read together, so none can be forgotten. */
    public static class Group {
        private final List<ButtonDm> all = new ArrayList<>();

        /** A plain button: use down(), pressed(), released(). */
        public ButtonDm add(BooleanSupplier source) {
            return register(new ButtonDm(source, false));
        }

        /** A button that flips on/off by itself on every press: use isOn(). */
        public ButtonDm toggle(BooleanSupplier source) {
            return register(new ButtonDm(source, true));
        }

        private ButtonDm register(ButtonDm button) {
            all.add(button);
            return button;
        }

        public void update() {
            for (ButtonDm button : all) {
                button.update();
            }
        }
    }
}
