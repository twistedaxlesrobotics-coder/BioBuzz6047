package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.opencv.core.Point;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * BiobuzzVision
 * The AprilTag webcam. Builds the camera and tag processor, and turns each tag the camera sees into
 * its position relative to the ROBOT CENTER, using where the camera is mounted (BiobuzzConstants).
 *
 * The camera points straight back and is tilted up, so the numbers the SDK reports (relative to the
 * camera) are turned into the robot's frame: X to the right, Y forward, in inches, in observe().
 * Creating this throws if the camera is not in the robot configuration, so create it inside a
 * try/catch.
 */
public class BiobuzzVision {

    /** One tag, or one cluster of tags, the camera can see right now, relative to the robot center. */
    public static class Observation {
        /** The tag number for a single tag, or -1 for a cluster. */
        public int id;
        /** The name used to look it up in BiobuzzTagMap: the tag number for a tag, the cluster name for a cluster. */
        public String key;
        /** True for a cluster (a whole hive that the SDK reports as one object). */
        public boolean cluster;
        /** For a cluster: the percent of its tags the camera found. */
        public int percentFound;
        /** Monotonic timestamp at which the camera captured the frame. */
        public long frameAcquisitionNs;
        /** Horizontal image coordinate of the detected tag or hive cluster center. */
        public double centerXpx;
        /** Distance from the camera to the tag, and the bearing to it from the camera's centerline. */
        public double range;
        public double bearing;
        /** Tag position relative to the camera as the SDK reports it: right, forward, up (inches). */
        public double camX, camY, camZ;
        /** Tag position relative to the robot center in the robot's frame: right +, forward + (inches). */
        public double tagRobotX, tagRobotY;
    }

    private final AprilTagProcessor aprilTag;
    private final AprilTagProcessor pixelAprilTag;
    private final VisionPortal portal;
    private boolean cameraSettingsApplied = false;

    public BiobuzzVision(HardwareMap map) {
        this(map, false);
    }

    BiobuzzVision(HardwareMap map, boolean individualTagsOnly) {
        this(map, individualTagsOnly, false);
    }

    static BiobuzzVision forArcadeDrive(HardwareMap map, boolean usePoseTracking) {
        return new BiobuzzVision(map, !usePoseTracking, usePoseTracking);
    }

    private BiobuzzVision(HardwareMap map, boolean individualTagsOnly, boolean addPixelProcessor) {
        aprilTag = makeProcessor(individualTagsOnly, true);
        pixelAprilTag = individualTagsOnly ? aprilTag
                : addPixelProcessor ? makeProcessor(true, false) : null;

        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(map.get(WebcamName.class, BiobuzzConstants.CAM_NAME))
                .setCameraResolution(new Size(BiobuzzConstants.CAM_WIDTH, BiobuzzConstants.CAM_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTag);
        if (addPixelProcessor) {
            builder.addProcessor(pixelAprilTag);
        }
        portal = builder.build();
        if (addPixelProcessor) {
            portal.setProcessorEnabled(pixelAprilTag, false);
        }
    }

    private static AprilTagProcessor makeProcessor(boolean individualTagsOnly, boolean showOverlay) {
        AprilTagProcessor.Builder processor = new AprilTagProcessor.Builder()
                .setLensIntrinsics(
                        BiobuzzConstants.CAM_FX,
                        BiobuzzConstants.CAM_FY,
                        BiobuzzConstants.CAM_CX,
                        BiobuzzConstants.CAM_CY);
        if (!showOverlay) {
            processor.setDrawTagOutline(false).setDrawTagID(false);
        }
        if (individualTagsOnly) {
            // With no cluster metadata the SDK returns the individual tags' pixel coordinates.
            processor.setTagLibrary(new AprilTagLibrary.Builder().build());
        }
        return processor.build();
    }

    void setArcadePixelTracking(boolean enabled) {
        if (pixelAprilTag != null && pixelAprilTag != aprilTag) {
            portal.setProcessorEnabled(pixelAprilTag, enabled);
        }
    }

    List<AprilTagSingleDetection> pixelTags() {
        applyCameraSettings();
        List<AprilTagSingleDetection> tags = new ArrayList<>();
        if (pixelAprilTag == null) return tags;
        List<AprilTagDetection> detections = pixelAprilTag.getDetections();
        if (detections == null) return tags;
        long oldestFrame = System.nanoTime() - TimeUnit.MILLISECONDS.toNanos(500);
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection
                    && detection.frameAcquisitionNanoTime >= oldestFrame) {
                tags.add((AprilTagSingleDetection) detection);
            }
        }
        return tags;
    }

    /** Square root of the image quadrilateral's area, expressed as a length in pixels. */
    static double tagSizePx(AprilTagSingleDetection tag) {
        double twiceArea = 0;
        for (int i = 0; i < tag.corners.length; i++) {
            Point first = tag.corners[i];
            Point next = tag.corners[(i + 1) % tag.corners.length];
            twiceArea += first.x * next.y - next.x * first.y;
        }
        return Math.sqrt(Math.abs(twiceArea) / 2);
    }

    /**
     * Sets manual exposure and gain once the camera is streaming. Call it every loop so the settings
     * go in as soon as the camera starts; it does nothing after that. observe() also calls it.
     */
    public void applyCameraSettings() {
        if (cameraSettingsApplied) return;
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;

        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (exposure != null) {
            exposure.setMode(ExposureControl.Mode.Manual);
            exposure.setExposure((long) BiobuzzConstants.CAM_EXPOSURE_MS, TimeUnit.MILLISECONDS);
        }
        if (gain != null) {
            gain.setGain(BiobuzzConstants.CAM_GAIN);
        }
        cameraSettingsApplied = true;
    }

    /** Every tag the camera currently sees that the SDK can measure, as positions relative to the robot. */
    public List<Observation> observe() {
        applyCameraSettings();

        List<Observation> result = new ArrayList<>();
        List<AprilTagDetection> detections = aprilTag.getDetections();
        if (detections == null) return result;

        double tilt = Math.toRadians(BiobuzzConstants.CAM_TILT_UP_DEG);
        double cosTilt = Math.cos(tilt);
        double sinTilt = Math.sin(tilt);

        for (AprilTagDetection detection : detections) {
            Observation o = new Observation();
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                if (single.metadata == null || single.ftcPose == null) continue;
                o.id = single.id;
                o.key = String.valueOf(single.id);
                o.cluster = false;
            } else if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (cluster.metadata == null || cluster.ftcPose == null) continue;
                o.id = -1;
                o.key = String.valueOf(cluster.metadata.name);
                o.cluster = true;
                o.percentFound = (int) cluster.percentClusterFound;
            } else {
                continue;
            }

            o.frameAcquisitionNs = detection.frameAcquisitionNanoTime;
            o.range = detection.ftcPose.range;
            o.bearing = detection.ftcPose.bearing;
            o.camX = detection.ftcPose.x;
            o.camY = detection.ftcPose.y;
            o.camZ = detection.ftcPose.z;
            // Cluster detections do not expose a pixel center. Project their SDK x/y pose
            // through the calibrated intrinsics to estimate the cluster center in the image.
            o.centerXpx = Double.isFinite(o.camY) && Math.abs(o.camY) > 1e-6
                    ? BiobuzzConstants.CAM_CX + BiobuzzConstants.CAM_FX * o.camX / o.camY
                    : Double.NaN;

            // The SDK gives the tag relative to the camera: x right, y straight out of the lens, z up.
            // Tilting the camera up by the tilt angle, the distance along the floor away from the
            // camera is y*cos(tilt) - z*sin(tilt).
            double groundAway = o.camY * cosTilt - o.camZ * sinTilt;

            // The camera faces BACKWARD, so away from the camera is toward the robot's back, and the
            // camera's right is the robot's left.
            o.tagRobotX = BiobuzzConstants.CAM_MOUNT_X_IN - o.camX;
            o.tagRobotY = BiobuzzConstants.CAM_MOUNT_Y_IN - groundAway;
            result.add(o);
        }
        return result;
    }

    /** The IDs of every tag the camera sees, even ones the SDK cannot measure, for telemetry. */
    public String seenIds() {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        if (detections == null || detections.isEmpty()) return "none";
        StringBuilder sb = new StringBuilder();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection) {
                if (sb.length() > 0) sb.append(", ");
                sb.append(((AprilTagSingleDetection) detection).id);
            } else if (detection instanceof AprilTagClusterDetection) {
                // A group of tags the SDK reports as one object (not used for the correction)
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (sb.length() > 0) sb.append(", ");
                sb.append("cluster");
                if (cluster.metadata != null) sb.append(' ').append(cluster.metadata.name);
            }
        }
        return sb.length() == 0 ? "none" : sb.toString();
    }

    public String cameraState() {
        return String.valueOf(portal.getCameraState());
    }

    /**
     * Adds two telemetry lines: CAMERA says whether the camera is working (even with no tag in
     * view), and APRILTAGS says which tags it sees. Pass vision = null if the camera never started,
     * with the reason in startError if one is known.
     */
    public static void addStatusTelemetry(Telemetry telemetry, BiobuzzVision vision, String startError) {
        String camera;
        String tags = "(camera not working)";

        if (vision == null) {
            camera = "NOT WORKING - did not start"
                    + (startError == null ? "" : ": " + startError);
        } else {
            VisionPortal.CameraState state = vision.portal.getCameraState();
            String stateName = String.valueOf(state);
            float picturesPerSecond = vision.portal.getFps();

            if (state == VisionPortal.CameraState.STREAMING && picturesPerSecond > 0) {
                camera = String.format("WORKING (%.0f pictures per second)", picturesPerSecond);
                String ids = vision.seenIds();
                tags = "none".equals(ids) ? "NONE in view" : "SEES " + ids;
            } else if (state == VisionPortal.CameraState.STREAMING) {
                camera = "NOT WORKING - on, but no pictures arriving";
            } else if (stateName.startsWith("OPENING") || stateName.startsWith("STARTING")
                    || stateName.endsWith("READY")) {
                camera = "STARTING (" + stateName + ")";
            } else {
                camera = "NOT WORKING (" + stateName + ")";
            }
        }

        telemetry.addData("CAMERA", camera);
        telemetry.addData("APRILTAGS", tags);
    }

    public void close() {
        portal.close();
    }
}
