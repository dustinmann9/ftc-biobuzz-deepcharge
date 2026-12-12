package org.firstinspires.ftc.teamcode.dustin.subsystems;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.dustin.lib.DashboardDm;
import org.firstinspires.ftc.teamcode.dustin.lib.MatchRecorderDm;
import org.firstinspires.ftc.teamcode.dustin.lib.SharedProcessorDm;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * AprilTag camera, copied from TagCamera, plus the four BioBuzz tag clusters (CELLs), and
 * hardened so the camera can fail without taking the OpMode down with it.
 *
 * The goBILDA global shutter USB camera (3122-0004-0001), configured on the Driver Station as a
 * webcam named "Webcam 1". 640x480 MJPEG with goBILDA's lens calibration for that size, so ranges
 * come out in real inches. Changing the resolution means changing the four LENS_ numbers too.
 *
 * Each CELL has four tags (manual 9.9). SDK 12 reads the tags of a CELL only together, as one
 * cluster (AprilTagClusterDetection): once an id belongs to a cluster in the tag library, it is
 * never reported on its own. To see the ids too, a second processor (SINGLE_TAGS) knows the same
 * tags as plain single tags (AprilTagSingleDetection). It costs camera frame rate, since every
 * frame is searched twice. This class sorts both kinds by CELL.
 *
 * What can go wrong, and what this class does about it (most found by Total Chaos, see their
 * CAMERA-TROUBLESHOOTING.md):
 *   - Memory leak on every INIT (SDK issue #2366): the AprilTag processors are built once per
 *     app run and each portal gets a pass-through (SharedProcessorDm).
 *   - Camera dead after re-INIT: at STOP the SDK closes the camera without telling the portal,
 *     which then says STREAMING forever. stop() closes the portal itself, on a background thread
 *     (close can block, and an OpMode stuck in STOP makes the SDK restart the robot). The next
 *     INIT waits up to 2 s for that close before opening the camera again.
 *   - Camera says STREAMING but sends no frames (a USB glitch, e.g. after a hit): detections
 *     older than FRAME_TIMEOUT_MS are dropped, and working() turns false.
 *   - Camera says STREAMING but never sends a frame at all (2026-12-01, three runs in a row: the
 *     USB stream failed to start, "setInterfaceAltSetting failed: UVC_ERROR_IO", and the SDK
 *     still reported STREAMING). After FIRST_FRAME_TIMEOUT_MS without a first frame, problem()
 *     says so (it's recorded as an event), and the stream is stopped and started again, on a
 *     background thread, up to MAX_RESTARTS times. STOP + INIT fixed it once that night.
 *   - Exceptions: building the portal, setting exposure, reading detections and processing
 *     a frame are all caught. The OpMode keeps driving; problem() says what happened.
 *   - Native crash in the AprilTag code (Total Chaos saw one: likely a thread race in the C
 *     library): Java cannot catch it, the app restarts. TAG_THREADS = 1 avoids that code path,
 *     at some frame rate.
 * Missing camera, or ENABLED off: everything else works and the dashboard says so.
 */
@Configurable
public class TagCameraDm implements SubsystemDm {

    public static boolean ENABLED = true;
    public static String NAME = "Webcam 1";

    // Lens calibration for 640x480, from goBILDA's user guide for 3122-0004-0001.
    // Like TAG_SIZE_IN, SINGLE_TAGS and TAG_THREADS, these are read when the processors are
    // built, once per app run: after a change, Restart Robot.
    public static double LENS_FX = 545.584, LENS_FY = 545.584;
    public static double LENS_CX = 350.588, LENS_CY = 223.150;

    // Live-editable in Panels.
    public static boolean MANUAL_EXPOSURE = false;
    public static double EXPOSURE_MS = 6;
    public static int GAIN = 150;

    /** Also read each CELL tag on its own, to get its id. Costs frame rate. */
    public static boolean SINGLE_TAGS = true;
    /** Edge of the tag's black square, inches (manual 9.9; the SDK's BioBuzz library agrees). */
    public static double TAG_SIZE_IN = 3.25;
    /** Threads per AprilTag processor. SDK default 3; 1 avoids the C library's thread race. */
    public static int TAG_THREADS = 3;
    /** No new frame for this long: the last detections are dropped as stale. */
    public static double FRAME_TIMEOUT_MS = 500;
    /** Streaming this long without a first frame means the stream never started (normal: ~0.2 s). */
    public static double FIRST_FRAME_TIMEOUT_MS = 2000;
    /** Stream restarts to try when it never sends a first frame, per INIT. */
    public static int MAX_RESTARTS = 2;

    // Where the lens is on the robot, with the shooter side as the front. Robot is 18 x 18 in.
    // Measured 2026-12-11 (camera moved in line with the shooter): 6 in back from the front
    // (shooter) edge, 7 in from the right edge, 14 in above the floor. Live-editable in Panels.
    // (Before, 2026-11-16: forward 4.5, left 4.5.)
    /** Lens ahead of the robot's center, inches (9 - 6). */
    public static double CAMERA_FORWARD_IN = 3;
    /** Lens left of the robot's center, inches; negative = right (7 in from the right edge: 7 - 9). */
    public static double CAMERA_LEFT_IN = -2;
    /** Lens above the floor, inches. */
    public static double CAMERA_HEIGHT_IN = 14;
    /**
     * How far the camera is tilted up, degrees (about 45 by eye, 2026-11-16). To fine-tune:
     * hold a tag at a known height and change this until "height" in the camera test matches.
     */
    public static double CAMERA_PITCH_UP_DEG = 45;

    /** The four CELLs, with the names the SDK's BioBuzz tag library gives their clusters. */
    public enum Cell {
        RED_SCORING("RED SCORING", 30),
        RED_AUDIENCE("RED AUDIENCE", 34),
        BLUE_AUDIENCE("BLUE AUDIENCE", 38),
        BLUE_SCORING("BLUE SCORING", 42);

        public final String sdkName;
        public final int firstId;   // the CELL's tags are firstId .. firstId + 3

        Cell(String sdkName, int firstId) {
            this.sdkName = sdkName;
            this.firstId = firstId;
        }

        public boolean contains(int id) {
            return id >= firstId && id < firstId + 4;
        }

        public String ids() {
            return firstId + "-" + (firstId + 3);
        }

        /** The CELL a tag belongs to, or null if it isn't a CELL tag. */
        public static Cell of(int id) {
            for (Cell cell : values()) {
                if (cell.contains(id)) {
                    return cell;
                }
            }
            return null;
        }
    }

    // --- Shared by every OpMode for the life of the app (see the class comment). ---

    private static final Object CAMERA_LOCK = new Object();
    /** Built once per app run, never per INIT (SDK issue #2366). */
    private static AprilTagProcessor sharedClusters, sharedSingles;
    private static SharedProcessorDm clusterPassThrough, singlePassThrough;
    /** The last camera session, so the next INIT can wait for it to close. */
    private static VisionPortal lastPortal;
    private static boolean lastPortalClosing;
    /** The SDK makes a new HardwareMap per robot start: a new one means the old camera is gone. */
    private static HardwareMap lastHardwareMap;

    // --- This OpMode's camera session. ---

    private VisionPortal portal;                    // null if missing or failed
    private AprilTagProcessor clusters, singles;    // null if missing / not used
    private String problem = "";                    // "" while all is well
    private volatile boolean closed;

    /** This loop's detections, read once in update() so everything sees the same frame. */
    private List<AprilTagDetection> detections = new ArrayList<>();
    private final List<AprilTagDetection> lastClusters = new ArrayList<>();
    private final List<AprilTagDetection> lastSingles = new ArrayList<>();
    private long lastFrameNanos;
    private volatile long streamingSinceNanos;   // 0 while not streaming
    private int restarts;
    private volatile boolean restarting;
    private int errors;
    private String recordedProblem = "";

    // What was last sent to the camera, so it's only sent again when a setting changes.
    private boolean appliedManual;
    private double appliedExposureMs = -1;
    private int appliedGain = -1;
    private boolean controlsApplied = false;
    private long nextControlsTryNanos;

    public TagCameraDm(HardwareMap hardwareMap) {
        if (!ENABLED) {
            problem = "disabled (TagCameraDm.ENABLED)";
            return;
        }
        WebcamName webcam;
        try {
            webcam = hardwareMap.tryGet(WebcamName.class, NAME);
        } catch (RuntimeException error) {
            webcam = null;
        }
        if (webcam == null) {
            problem = "MISSING '" + NAME + "' in robot config";
            return;
        }
        try {
            openOnce(hardwareMap, webcam);
        } catch (RuntimeException error) {
            portal = null;
            clusters = null;
            singles = null;
            problem = "camera didn't start: " + error;
        }
    }

    private void openOnce(HardwareMap hardwareMap, WebcamName webcam) {
        synchronized (CAMERA_LOCK) {
            if (lastHardwareMap != hardwareMap) {
                lastPortal = null;   // the robot restarted, and the old camera went with it
            }
            if (lastPortal != null && !waitForLastClose()) {
                problem = "last camera session didn't close (" + safeState(lastPortal)
                        + "). INIT again, or Restart Robot";
                return;
            }
            lastPortal = null;
            open(webcam);
            if (portal != null) {
                lastPortal = portal;
                lastPortalClosing = false;
                lastHardwareMap = hardwareMap;
            }
        }
    }

    private void open(WebcamName webcam) {
        try {
            buildSharedProcessors();
            clusters = sharedClusters;
            singles = SINGLE_TAGS ? sharedSingles : null;
            // Drop the last session's leftover result.
            clusters.getFreshDetections();
            VisionPortal.Builder builder = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(640, 480))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(clusterPassThrough.next());   // not clusters itself: see SharedProcessorDm
            if (singles != null) {
                singles.getFreshDetections();
                builder.addProcessor(singlePassThrough.next());
            }
            portal = builder.build();
        } catch (RuntimeException error) {
            // A camera that won't start must never stop the OpMode.
            portal = null;
            clusters = null;
            singles = null;
            problem = "camera didn't start: " + error;
        }
    }

    /** Call holding CAMERA_LOCK. */
    private static void buildSharedProcessors() {
        if (sharedClusters == null) {
            sharedClusters = new AprilTagProcessor.Builder()
                    .setLensIntrinsics(LENS_FX, LENS_FY, LENS_CX, LENS_CY)
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setNumThreads(TAG_THREADS)
                    .setDrawTagOutline(true)
                    .setDrawAxes(true)
                    .build();
            clusterPassThrough = new SharedProcessorDm(sharedClusters);
        }
        if (SINGLE_TAGS && sharedSingles == null) {
            AprilTagLibrary.Builder library = new AprilTagLibrary.Builder();
            for (Cell cell : Cell.values()) {
                for (int id = cell.firstId; id < cell.firstId + 4; id++) {
                    library.addTag(id, cell.sdkName + " " + id, TAG_SIZE_IN, DistanceUnit.INCH);
                }
            }
            sharedSingles = new AprilTagProcessor.Builder()
                    .setTagLibrary(library.build())
                    .setLensIntrinsics(LENS_FX, LENS_FY, LENS_CX, LENS_CY)
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setNumThreads(TAG_THREADS)
                    .setDrawTagOutline(false)
                    .setDrawAxes(false)
                    .setDrawTagID(true)
                    .build();
            singlePassThrough = new SharedProcessorDm(sharedSingles);
        }
    }

    /** Closes lastPortal if nobody has, and waits up to 2 s for it. True once it is CLOSED. */
    private static boolean waitForLastClose() {
        closeLast();
        long deadline = System.nanoTime() + 2_000_000_000L;
        while (!safeState(lastPortal).equals(VisionPortal.CameraState.CAMERA_DEVICE_CLOSED.toString())) {
            if (System.nanoTime() > deadline) {
                return false;
            }
            try {
                Thread.sleep(20);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
                return false;
            }
        }
        return true;
    }

    /** Asks lastPortal to close, once, on its own thread. Call holding CAMERA_LOCK. */
    private static void closeLast() {
        if (lastPortalClosing) {
            return;
        }
        lastPortalClosing = true;
        VisionPortal closing = lastPortal;
        Thread thread = new Thread(() -> {
            try {
                closing.close();
            } catch (Throwable ignored) {
                // Anything uncaught on a thread restarts the app. The next INIT sees it isn't
                // CLOSED and says so.
            }
        }, "camera-close");
        thread.setDaemon(true);
        thread.start();
    }

    private static String safeState(VisionPortal portal) {
        try {
            return String.valueOf(portal.getCameraState());
        } catch (RuntimeException error) {
            return "unknown";
        }
    }

    public boolean isStreaming() {
        try {
            return portal != null && !closed
                    && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
        } catch (RuntimeException error) {
            return false;
        }
    }

    /** True while the camera is streaming AND sending frames: something to aim with. */
    public boolean working() {
        return isStreaming() && lastFrameNanos != 0 && frameAgeMs() < FRAME_TIMEOUT_MS;
    }

    /** How long since the last new frame, ms. Infinite before the first one. */
    public double frameAgeMs() {
        return lastFrameNanos == 0 ? Double.POSITIVE_INFINITY : (System.nanoTime() - lastFrameNanos) / 1e6;
    }

    /** What's wrong, or "" if nothing is. */
    public String problem() {
        return problem;
    }

    /** Every detection in the latest frame. Empty (never null) if none, stale, or no camera. */
    public List<AprilTagDetection> detections() {
        return detections;
    }

    /** The SDK's whole-cluster reading of this CELL, or null if it isn't in view. */
    public AprilTagClusterDetection cluster(Cell cell) {
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (cluster.metadata != null && cell.sdkName.equals(cluster.metadata.name)) {
                    return cluster;
                }
            }
        }
        return null;
    }

    /** The single tags of this CELL in view, lowest id first. Empty if none. */
    public List<AprilTagSingleDetection> tags(Cell cell) {
        List<AprilTagSingleDetection> found = new ArrayList<>();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                if (cell.contains(tag.id)) {
                    found.add(tag);
                }
            }
        }
        found.sort((a, b) -> Integer.compare(a.id, b.id));
        return found;
    }

    /** Ids of every single tag in view, e.g. "31 32 40". Empty when none. */
    public String idsSeen() {
        StringBuilder ids = new StringBuilder();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection) {
                ids.append(((AprilTagSingleDetection) detection).id).append(' ');
            }
        }
        return ids.toString().trim();
    }

    /**
     * A detection seen from the robot's center instead of the camera, using CAMERA_*. Ground
     * distance (flat on the floor, not straight-line), bearing (+ = to the LEFT, 0 = straight
     * ahead of the shooter side) and the tag's height above the floor.
     */
    public static final class FromRobot {
        public final double forwardIn, leftIn, heightIn, rangeIn, bearingDeg;

        FromRobot(double forwardIn, double leftIn, double heightIn) {
            this.forwardIn = forwardIn;
            this.leftIn = leftIn;
            this.heightIn = heightIn;
            this.rangeIn = Math.hypot(forwardIn, leftIn);
            this.bearingDeg = Math.toDegrees(Math.atan2(leftIn, forwardIn));
        }
    }

    /** Where this detection is from the robot's center, or null if it has no pose. */
    public static FromRobot fromRobot(AprilTagDetection detection) {
        if (detection == null || detection.ftcPose == null) {
            return null;
        }
        // ftcPose is in the camera's frame: x right, y out of the lens, z up (inches). Tilt it
        // by the camera's pitch into the robot's frame, then move it to the robot's center.
        double pitch = Math.toRadians(CAMERA_PITCH_UP_DEG);
        double ahead = detection.ftcPose.y * Math.cos(pitch) - detection.ftcPose.z * Math.sin(pitch);
        double up = detection.ftcPose.y * Math.sin(pitch) + detection.ftcPose.z * Math.cos(pitch);
        return new FromRobot(CAMERA_FORWARD_IN + ahead,
                CAMERA_LEFT_IN - detection.ftcPose.x,
                CAMERA_HEIGHT_IN + up);
    }

    /** How old a detection's frame is, in ms. */
    public static double ageMs(AprilTagDetection detection) {
        return (System.nanoTime() - detection.frameAcquisitionNanoTime) / 1e6;
    }

    /**
     * Reads this loop's detections (dropping them once frames stop), and sends exposure/gain
     * once streaming or when they change. Never throws.
     */
    @Override
    public void update() {
        try {
            readDetections();
            applyControls();
        } catch (RuntimeException error) {
            errors++;
            problem = "camera error: " + error;
            detections = new ArrayList<>();
        }
    }

    private void readDetections() {
        if (!isStreaming()) {
            streamingSinceNanos = 0;
            lastFrameNanos = 0;
            lastClusters.clear();
            lastSingles.clear();
            detections = new ArrayList<>();
            return;
        }
        // getFreshDetections() is null when no new frame has been processed since last time.
        List<AprilTagDetection> freshClusters = clusters.getFreshDetections();
        if (freshClusters != null) {
            lastFrameNanos = System.nanoTime();
            lastClusters.clear();
            lastClusters.addAll(freshClusters);
        }
        if (singles != null) {
            List<AprilTagDetection> freshSingles = singles.getFreshDetections();
            if (freshSingles != null) {
                lastSingles.clear();
                lastSingles.addAll(freshSingles);
            }
        }
        if (streamingSinceNanos == 0) {
            streamingSinceNanos = System.nanoTime();
        }
        if (lastFrameNanos == 0 && !restarting
                && (System.nanoTime() - streamingSinceNanos) / 1e6 > FIRST_FRAME_TIMEOUT_MS) {
            if (restarts < MAX_RESTARTS) {
                restarts++;
                problem = "no frames since the stream started (USB): restart " + restarts + " of " + MAX_RESTARTS;
                restartStream();
            } else {
                problem = "no frames since the stream started (USB start failed). STOP, then INIT again";
            }
        }
        List<AprilTagDetection> latest = new ArrayList<>();
        if (frameAgeMs() < FRAME_TIMEOUT_MS) {
            latest.addAll(lastClusters);
            latest.addAll(lastSingles);
            if (problem.startsWith("no frames")) {
                problem = "";
            }
        } else if (lastFrameNanos != 0) {
            problem = "no frames for " + Math.round(frameAgeMs()) + " ms";
        }
        detections = latest;
    }

    /** Stops and restarts the stream on its own thread (both can block on a sick camera). */
    private void restartStream() {
        restarting = true;
        VisionPortal stream = portal;
        Thread thread = new Thread(() -> {
            try {
                stream.stopStreaming();
                long deadline = System.nanoTime() + 2_000_000_000L;
                while (stream.getCameraState() != VisionPortal.CameraState.CAMERA_DEVICE_READY
                        && System.nanoTime() < deadline && !closed) {
                    Thread.sleep(20);
                }
                if (!closed) {
                    stream.resumeStreaming();
                }
            } catch (Throwable ignored) {
                // Anything uncaught on a thread restarts the app; the next check tries again.
            } finally {
                streamingSinceNanos = 0;
                restarting = false;
            }
        }, "camera-restart");
        thread.setDaemon(true);
        thread.start();
    }

    private void applyControls() {
        if (!isStreaming() || System.nanoTime() < nextControlsTryNanos) {
            return;
        }
        if (controlsApplied && appliedManual == MANUAL_EXPOSURE
                && appliedExposureMs == EXPOSURE_MS && appliedGain == GAIN) {
            return;
        }
        try {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            GainControl gain = portal.getCameraControl(GainControl.class);
            if (exposure == null || gain == null) {
                throw new IllegalStateException("no exposure/gain control");
            }
            if (MANUAL_EXPOSURE) {
                exposure.setMode(ExposureControl.Mode.Manual);
                exposure.setExposure((long) EXPOSURE_MS, TimeUnit.MILLISECONDS);
                gain.setGain(GAIN);
            } else {
                exposure.setMode(ExposureControl.Mode.Auto);
            }
            appliedManual = MANUAL_EXPOSURE;
            appliedExposureMs = EXPOSURE_MS;
            appliedGain = GAIN;
            controlsApplied = true;
        } catch (RuntimeException error) {
            // Not worth losing the camera over; try again in a second.
            errors++;
            problem = "exposure not set: " + error;
            nextControlsTryNanos = System.nanoTime() + 1_000_000_000L;
        }
    }

    /** Frames lost to exceptions inside the processors, since the app started. */
    private static int frameErrors() {
        return (clusterPassThrough == null ? 0 : clusterPassThrough.errors())
                + (singlePassThrough == null ? 0 : singlePassThrough.errors());
    }

    @Override
    public void report(DashboardDm dashboard) {
        dashboard.section("CAMERA");
        if (portal == null) {
            dashboard.addData("Camera", problem);
            return;
        }
        String state = safeState(portal);
        dashboard.addData("Camera", working() ? state + ", working"
                : state + ", NOT WORKING" + (problem.isEmpty() ? "" : ": " + problem));
        try {
            dashboard.addData("Camera FPS", Math.round(portal.getFps()));
        } catch (RuntimeException error) {
            dashboard.addData("Camera FPS", "--");
        }
        dashboard.addData("Exposure", MANUAL_EXPOSURE ? EXPOSURE_MS + " ms, gain " + GAIN : "auto");
        String ids = idsSeen();
        dashboard.addData("Tags in view", ids.isEmpty() ? "none" : ids);
        int lost = frameErrors();
        if (errors > 0 || lost > 0) {
            dashboard.addData("Camera errors", errors + " here, " + lost + " frames lost"
                    + (lost > 0 ? " (" + clusterOrSingleError() + ")" : ""));
        }
    }

    private static String clusterOrSingleError() {
        String error = clusterPassThrough == null ? "" : clusterPassThrough.lastError();
        if (error.isEmpty() && singlePassThrough != null) {
            error = singlePassThrough.lastError();
        }
        return error;
    }

    @Override
    public void record(MatchRecorderDm recorder) {
        recorder.put("camera_state", portal == null ? "NONE" : safeState(portal));
        double fps = Double.NaN;
        try {
            fps = portal == null ? Double.NaN : portal.getFps();
        } catch (RuntimeException ignored) {
            // leave NaN
        }
        recorder.put("camera_fps", fps);
        recorder.put("camera_working", working());
        recorder.put("camera_frame_age_ms", lastFrameNanos == 0 ? null : frameAgeMs());
        recorder.put("camera_errors", errors);
        recorder.put("camera_restarts", restarts);
        recorder.put("camera_frame_errors", frameErrors());
        recorder.put("tags_seen", idsSeen());
        if (!problem.equals(recordedProblem)) {
            recorder.event(problem.isEmpty() ? "camera ok" : "camera: " + problem);
            recordedProblem = problem;
        }
    }

    /** Stops using the camera and closes it without blocking. Call once, at the end of the OpMode. */
    @Override
    public void stop() {
        closed = true;
        detections = new ArrayList<>();
        synchronized (CAMERA_LOCK) {
            if (portal != null && portal == lastPortal) {
                closeLast();
            }
        }
    }
}
