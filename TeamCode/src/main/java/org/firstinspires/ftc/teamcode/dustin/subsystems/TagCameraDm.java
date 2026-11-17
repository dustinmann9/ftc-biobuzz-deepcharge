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
 * AprilTag camera, copied from TagCamera, plus the four BioBuzz tag clusters (CELLs).
 *
 * The goBILDA global shutter USB camera (3122-0004-0001), configured on the Driver Station as a
 * webcam named "Webcam 1". 640x480 MJPEG with goBILDA's lens calibration for that size, so ranges
 * come out in real inches. Changing the resolution means changing the four LENS_ numbers too.
 *
 * Each CELL has four tags (manual 9.9). SDK 12 reads the tags of a CELL only together, as one
 * cluster (AprilTagClusterDetection): once an id belongs to a cluster in the tag library, it is
 * never reported on its own. To see the ids too, a second processor (SINGLE_TAGS) knows the same
 * tags as plain single tags (AprilTagSingleDetection). It costs camera frame rate, since every
 * frame is searched twice. This class sorts both kinds by CELL. A missing camera, or one that stops streaming, shows on the dashboard and in
 * the recording, never as a crash.
 */
@Configurable
public class TagCameraDm implements SubsystemDm {

    public static boolean ENABLED = true;
    public static String NAME = "Webcam 1";

    // Lens calibration for 640x480, from goBILDA's user guide for 3122-0004-0001.
    public static double LENS_FX = 545.584, LENS_FY = 545.584;
    public static double LENS_CX = 350.588, LENS_CY = 223.150;

    // Live-editable in Panels.
    public static boolean MANUAL_EXPOSURE = false;
    public static double EXPOSURE_MS = 6;
    public static int GAIN = 150;

    /** Also read each CELL tag on its own, to get its id. Set before INIT; costs frame rate. */
    public static boolean SINGLE_TAGS = true;
    /** Edge of the tag's black square, inches (manual 9.9; the SDK's BioBuzz library agrees). */
    public static double TAG_SIZE_IN = 3.25;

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

    private final VisionPortal portal;          // null if missing
    private final AprilTagProcessor aprilTag;   // null if missing
    private final AprilTagProcessor singleTags; // null if missing or SINGLE_TAGS is off
    private final String status;

    /** This loop's detections, read once in update() so everything sees the same frame. */
    private List<AprilTagDetection> detections = new ArrayList<>();

    // What was last sent to the camera, so it's only sent again when a setting changes.
    private boolean appliedManual;
    private double appliedExposureMs = -1;
    private int appliedGain = -1;
    private boolean controlsApplied = false;

    public TagCameraDm(HardwareMap hardwareMap) {
        WebcamName webcam = ENABLED ? hardwareMap.tryGet(WebcamName.class, NAME) : null;
        if (webcam == null) {
            portal = null;
            aprilTag = null;
            singleTags = null;
            status = ENABLED ? "MISSING '" + NAME + "' in robot config" : "disabled";
            return;
        }

        aprilTag = new AprilTagProcessor.Builder()
                .setLensIntrinsics(LENS_FX, LENS_FY, LENS_CX, LENS_CY)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .build();
        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(640, 480))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTag);
        if (SINGLE_TAGS) {
            AprilTagLibrary.Builder library = new AprilTagLibrary.Builder();
            for (Cell cell : Cell.values()) {
                for (int id = cell.firstId; id < cell.firstId + 4; id++) {
                    library.addTag(id, cell.sdkName + " " + id, TAG_SIZE_IN, DistanceUnit.INCH);
                }
            }
            singleTags = new AprilTagProcessor.Builder()
                    .setTagLibrary(library.build())
                    .setLensIntrinsics(LENS_FX, LENS_FY, LENS_CX, LENS_CY)
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setDrawTagOutline(false)
                    .setDrawAxes(false)
                    .setDrawTagID(true)
                    .build();
            builder.addProcessor(singleTags);
        } else {
            singleTags = null;
        }
        portal = builder.build();
        status = SINGLE_TAGS ? "active, clusters + single tags" : "active, clusters only";
    }

    public boolean isStreaming() {
        return portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    /** Every detection in the latest frame. Empty (never null) if none, or no camera. */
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

    /** How old a detection's frame is, in ms. */
    public static double ageMs(AprilTagDetection detection) {
        return (System.nanoTime() - detection.frameAcquisitionNanoTime) / 1e6;
    }

    /** Reads this loop's detections, and sends exposure/gain once streaming or when they change. */
    @Override
    public void update() {
        List<AprilTagDetection> latest = new ArrayList<>();
        addAll(latest, aprilTag);
        addAll(latest, singleTags);
        detections = latest;
        if (!isStreaming()) {
            return;
        }
        if (controlsApplied && appliedManual == MANUAL_EXPOSURE
                && appliedExposureMs == EXPOSURE_MS && appliedGain == GAIN) {
            return;
        }
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        GainControl gain = portal.getCameraControl(GainControl.class);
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
    }

    private static void addAll(List<AprilTagDetection> into, AprilTagProcessor processor) {
        if (processor != null) {
            List<AprilTagDetection> found = processor.getDetections();
            if (found != null) {
                into.addAll(found);
            }
        }
    }

    @Override
    public void report(DashboardDm dashboard) {
        dashboard.section("CAMERA");
        if (portal == null) {
            dashboard.addData("Camera", status);
            return;
        }
        dashboard.addData("Camera", portal.getCameraState() + "  [" + status + "]");
        dashboard.addData("Camera FPS", Math.round(portal.getFps()));
        dashboard.addData("Exposure", MANUAL_EXPOSURE ? EXPOSURE_MS + " ms, gain " + GAIN : "auto");
        String ids = idsSeen();
        dashboard.addData("Tags in view", ids.isEmpty() ? "none" : ids);
    }

    @Override
    public void record(MatchRecorderDm recorder) {
        recorder.put("camera_state", portal == null ? status : portal.getCameraState().toString());
        recorder.put("camera_fps", portal == null ? null : portal.getFps());
        recorder.put("tags_seen", idsSeen());
    }

    /** Turns the camera off. Call once, at the end of the OpMode. */
    @Override
    public void stop() {
        if (portal != null) {
            portal.close();
        }
    }
}
