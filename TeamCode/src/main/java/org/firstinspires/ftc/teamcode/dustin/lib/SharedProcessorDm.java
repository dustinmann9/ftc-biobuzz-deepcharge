package org.firstinspires.ftc.teamcode.dustin.lib;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;

/**
 * Lets one VisionProcessor serve every camera session, to work around an FTC SDK 12.0 leak
 * (https://github.com/FIRST-Tech-Challenge/FtcRobotController/issues/2366, found by Total Chaos).
 *
 * VisionPortal.Builder.addProcessor() puts every processor in a static list that is never
 * cleared, so a new AprilTagProcessor per INIT (with its native detector, about 28 MB) is never
 * freed, and enough INIT/STOP cycles crash the robot. Instead, build the real processor once for
 * the life of the app and give each new portal next(): a small pass-through. Only the
 * pass-throughs pile up in the SDK's list.
 *
 * Only the newest pass-through is live: an older portal still finishing a frame gets nothing, so
 * two camera sessions never use the real processor at once.
 *
 * An exception thrown while processing a frame runs on the camera's thread, where nothing would
 * catch it. Here it costs that one frame and is counted in errors(). (A native crash, inside
 * the C AprilTag code, cannot be caught in Java.)
 *
 * Remove once the SDK fixes #2366.
 */
public final class SharedProcessorDm {

    private final VisionProcessor shared;
    private volatile PassThrough newest;
    private volatile int errors;
    private volatile String lastError = "";

    public SharedProcessorDm(VisionProcessor shared) {
        this.shared = shared;
    }

    /** A pass-through for a new portal; every earlier one stops passing frames on. */
    public VisionProcessor next() {
        PassThrough created = new PassThrough();
        newest = created;
        return created;
    }

    /** Frames lost to an exception in the processor, since the app started. */
    public int errors() {
        return errors;
    }

    /** The last such exception, or "" if none. */
    public String lastError() {
        return lastError;
    }

    private void noteError(Throwable error) {
        errors++;
        lastError = error.toString();
    }

    private final class PassThrough implements VisionProcessor {

        private boolean live() {
            return newest == this;
        }

        @Override
        public void init(int width, int height, CameraCalibration calibration) {
            if (!live()) {
                return;
            }
            try {
                shared.init(width, height, calibration);
            } catch (Throwable error) {
                noteError(error);
            }
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            if (!live()) {
                return null;
            }
            try {
                return shared.processFrame(frame, captureTimeNanos);
            } catch (Throwable error) {
                noteError(error);
                return null;
            }
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
            if (!live() || userContext == null) {
                return;
            }
            try {
                shared.onDrawFrame(canvas, onscreenWidth, onscreenHeight,
                        scaleBmpPxToCanvasPx, scaleCanvasDensity, userContext);
            } catch (Throwable error) {
                noteError(error);
            }
        }
    }
}
