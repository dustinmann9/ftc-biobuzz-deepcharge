package org.firstinspires.ftc.teamcode.dustin.lib;

import java.util.HashMap;
import java.util.Map;

/**
 * Runs each part's work for the loop so that an exception in one part (a hub hiccup, a broken
 * device, a bug) costs that part this loop, not the whole OpMode:
 *
 *   guard.run("intake", intake::update);
 *
 * The error goes into the recording as an event ("ERROR intake (1x): ...", and so to the robot
 * log): the first time, then every 100th, so a part failing every loop doesn't flood the files.
 */
public class GuardDm {

    private final MatchRecorderDm recorder;
    private final Map<String, Integer> errors = new HashMap<>();

    public GuardDm(MatchRecorderDm recorder) {
        this.recorder = recorder;
    }

    /** Runs work; false if it threw. */
    public boolean run(String part, Runnable work) {
        try {
            work.run();
            return true;
        } catch (RuntimeException error) {
            int count = errors.merge(part, 1, Integer::sum);
            if (count == 1 || count % 100 == 0) {
                recorder.event("ERROR " + part + " (" + count + "x): " + error);
            }
            return false;
        }
    }

    /** Total errors caught, all parts. */
    public int total() {
        int total = 0;
        for (int count : errors.values()) {
            total += count;
        }
        return total;
    }
}
