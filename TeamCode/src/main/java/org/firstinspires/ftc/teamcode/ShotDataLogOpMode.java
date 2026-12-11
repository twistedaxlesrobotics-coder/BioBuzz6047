package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.opencv.core.Point;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/** Park at a measured spot, tune the shot by hand, then save the successful setting with A. */
@TeleOp(name = "Shot Data Log", group = "Tuning")
public class ShotDataLogOpMode extends LinearOpMode {
    private static final int START_RPM = 2350;
    private static final int RPM_STEP = 25;
    private static final int MIN_RPM = 500;
    private static final int MAX_RPM = 5500;
    private static final double P_STEP = 25.0;
    private static final double MAX_P = 1000.0;
    private static final long MAX_FRAME_AGE_NS = TimeUnit.MILLISECONDS.toNanos(500);
    private static final File LOG_DIR = new File("/sdcard/FIRST/ShooterLogs");

    private final BiobuzzHardware robot = new BiobuzzHardware();
    private File logFile;
    private int samplesSaved;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(
                GoBildaPinpointDriver.class, BiobuzzAutoDrive.PINPOINT_NAME);
        BiobuzzVision vision = null;
        String cameraError = null;
        try {
            vision = new BiobuzzVision(hardwareMap, true);
        } catch (RuntimeException e) {
            cameraError = e.getMessage();
        }

        try {
            telemetry.addData("Starting RPM", START_RPM);
            telemetry.addLine("Park and line up by hand. Press START to tune.");
            telemetry.update();
            waitForStart();

            int targetRpm = START_RPM;
            int distanceIn = 0;
            int commandedRpm = 0;
            double pGain = BiobuzzHardware.SHOOTER_KP;
            boolean shooterOn = false;
            boolean gateOpen = false;
            boolean prevLeft = false, prevRight = false;
            boolean prevUp = false, prevDown = false, prevSave = false;
            boolean prevPUp = false, prevPDown = false;
            String result = "Enter the measured distance and press A when lined up and at speed.";

            while (opModeIsActive()) {
                if (gamepad1.dpad_right && !prevRight) targetRpm = Math.min(MAX_RPM, targetRpm + RPM_STEP);
                if (gamepad1.dpad_left && !prevLeft) targetRpm = Math.max(MIN_RPM, targetRpm - RPM_STEP);
                int distanceStep = gamepad1.left_bumper ? 12 : 1;
                if (gamepad1.dpad_up && !prevUp) distanceIn += distanceStep;
                if (gamepad1.dpad_down && !prevDown) distanceIn = Math.max(0, distanceIn - distanceStep);
                prevRight = gamepad1.dpad_right;
                prevLeft = gamepad1.dpad_left;
                prevUp = gamepad1.dpad_up;
                prevDown = gamepad1.dpad_down;

                boolean pUp = gamepad2.right_bumper;
                boolean pDown = gamepad2.left_bumper;
                double previousP = pGain;
                if (pUp && !prevPUp) pGain = Math.min(MAX_P, pGain + P_STEP);
                if (pDown && !prevPDown) pGain = Math.max(0.0, pGain - P_STEP);
                prevPUp = pUp;
                prevPDown = pDown;

                if (gamepad1.x) shooterOn = true;
                if (gamepad1.b) shooterOn = false;
                int requestedRpm = shooterOn ? targetRpm : 0;
                if (shooterOn && (requestedRpm != commandedRpm || pGain != previousP)) {
                    robot.applyShooterPIDFWithVoltageComp(pGain);
                }
                if (requestedRpm != commandedRpm) {
                    robot.setShooterWheelRpm(requestedRpm);
                    commandedRpm = requestedRpm;
                }
                boolean open = shooterOn && gamepad1.right_trigger > BiobuzzConstants.GATE_TRIGGER_THRESHOLD;
                if (open != gateOpen) {
                    robot.setGate(open);
                    gateOpen = open;
                }

                double actualRpm = robot.getShooterWheelRpm();
                boolean ready = shooterOn
                        && Math.abs(actualRpm - targetRpm) <= BiobuzzConstants.SHOOTER_RPM_TOLERANCE;
                double heading = readHeading(pinpoint);
                List<AprilTagSingleDetection> tags = visibleTags(vision);

                if (gamepad1.a && !prevSave) {
                    if (distanceIn == 0 || !ready || gateOpen) {
                        result = "Set distance, let the shooter reach speed, and release the trigger before saving.";
                    } else {
                        result = saveSample(distanceIn, targetRpm, actualRpm, heading, tags, pGain);
                    }
                }
                prevSave = gamepad1.a;

                telemetry.addData("Measured distance", distanceIn == 0 ? "Not entered" : distanceIn + " in");
                telemetry.addData("Target / actual RPM", "%d / %.0f (%s)", targetRpm, actualRpm,
                        ready ? "ready" : shooterOn ? "waiting" : "off");
                telemetry.addData("Shooter P (gamepad 2 bumpers)", "%.0f", pGain);
                telemetry.addData("Pinpoint heading", Double.isFinite(heading)
                        ? String.format(Locale.US, "%.1f deg", heading) : "Unavailable");
                telemetry.addData("Camera", vision == null ? "Unavailable: " + cameraError : vision.cameraState());
                if (tags.isEmpty()) telemetry.addLine("No fresh individual tags");
                for (AprilTagSingleDetection tag : tags) {
                    telemetry.addData("Tag " + tag.id, "%.1f px size | x %.1f | y %.1f",
                            apparentSize(tag), tag.center.x, tag.center.y);
                }
                telemetry.addLine(result);
                telemetry.addLine("X on | B off | Right trigger gate | A save");
                telemetry.addLine("D-pad left/right RPM | up/down inches | hold LB for 12-inch steps");
                telemetry.update();
                idle();
            }
        } finally {
            try {
                robot.setShooterWheelRpm(0);
                robot.setGate(false);
            } finally {
                if (vision != null) vision.close();
            }
        }
    }

    private static double readHeading(GoBildaPinpointDriver pinpoint) {
        if (pinpoint == null) return Double.NaN;
        pinpoint.update();
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                ? pinpoint.getHeading(AngleUnit.DEGREES) : Double.NaN;
    }

    private static List<AprilTagSingleDetection> visibleTags(BiobuzzVision vision) {
        List<AprilTagSingleDetection> tags = new ArrayList<>();
        if (vision == null) return tags;
        List<AprilTagDetection> detections = vision.pixelDetections();
        long now = System.nanoTime();
        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection
                    && now - detection.frameAcquisitionNanoTime <= MAX_FRAME_AGE_NS) {
                tags.add((AprilTagSingleDetection) detection);
            }
        }
        return tags;
    }

    /** Square root of the image quadrilateral's area, expressed as a length in pixels. */
    private static double apparentSize(AprilTagSingleDetection tag) {
        double twiceArea = 0;
        for (int i = 0; i < tag.corners.length; i++) {
            Point first = tag.corners[i];
            Point next = tag.corners[(i + 1) % tag.corners.length];
            twiceArea += first.x * next.y - next.x * first.y;
        }
        return Math.sqrt(Math.abs(twiceArea) / 2);
    }

    private String saveSample(int distanceIn, int targetRpm, double actualRpm,
                              double heading, List<AprilTagSingleDetection> tags, double pGain) {
        try {
            if (logFile == null) {
                if (!LOG_DIR.isDirectory() && !LOG_DIR.mkdirs()) {
                    return "Could not create " + LOG_DIR;
                }
                File file = File.createTempFile("shot-tuning-", ".csv", LOG_DIR);
                try (FileWriter writer = new FileWriter(file)) {
                    writer.write("sample,distance_in,target_rpm,actual_rpm,pinpoint_heading_deg,"
                            + "tag_id,tag_size_px,center_x_px,center_y_px,shooter_p\n");
                }
                logFile = file;
            }
            String headingCell = Double.isFinite(heading) ? String.format(Locale.US, "%.2f", heading) : "";
            String prefix = String.format(Locale.US, "%d,%d,%d,%.1f,%s,",
                    samplesSaved + 1, distanceIn, targetRpm, actualRpm, headingCell);
            try (FileWriter writer = new FileWriter(logFile, true)) {
                if (tags.isEmpty()) writer.write(prefix + String.format(Locale.US, ",,,,%.0f%n", pGain));
                for (AprilTagSingleDetection tag : tags) {
                    writer.write(prefix + String.format(Locale.US, "%d,%.2f,%.2f,%.2f,%.0f%n",
                            tag.id, apparentSize(tag), tag.center.x, tag.center.y, pGain));
                }
            }
            samplesSaved++;
            return "Saved sample " + samplesSaved + " (" + tags.size() + " tags) to " + logFile.getName();
        } catch (IOException | SecurityException e) {
            return "CSV save failed: " + e.getMessage();
        }
    }
}
