package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

/**
 * Guided forward-distance comparison between drive motor encoders and Pinpoint.
 * Place the robot on a clear, straight 24-inch path before pressing A.
 */
@TeleOp(name = "Drive Encoder 24in Calibration", group = "Test")
public class DriveEncoder24InCalibrationOpMode extends LinearOpMode {
    private static final double TEST_DISTANCE_IN = 24.0;
    private static final double MAX_POWER = 0.30;
    private static final double MIN_POWER = 0.12;
    private static final double TIMEOUT_SEC = 5.0;
    private static final long TAG_HOLD_MS = 2000;
    private static final double TAG_SMOOTH_ALPHA = 0.30;

    private BiobuzzVision vision;
    private String tagName;
    private double tagRangeIn;
    private double tagBearingDeg;
    private int tagPercentFound;
    private long tagLastSeenNs;
    private boolean haveTagReading;

    private static class TagSnapshot {
        String name = "none";
        double rangeIn = Double.NaN;
        double bearingDeg = Double.NaN;
        int percentFound;
        long ageMs = -1;
    }

    @Override
    public void runOpMode() {
        BiobuzzHardware robot = new BiobuzzHardware();
        robot.init(hardwareMap);

        BiobuzzAutoDrive pose = new BiobuzzAutoDrive(this, robot);
        try {
            pose.init();
            pose.setStartPose(0, 0, 0);
        } catch (RuntimeException e) {
            telemetry.addData("Pinpoint init failed", e.getMessage());
            telemetry.update();
            return;
        }

        String cameraError = null;
        try {
            vision = BiobuzzVision.forArcadeDrive(hardwareMap, true);
        } catch (RuntimeException e) {
            cameraError = e.getMessage();
        }

        telemetry.addLine("Put the robot at a start mark with 24 in of clear floor ahead.");
        telemetry.addLine("Press A to drive 24 in by motor encoders.");
        telemetry.addLine("After it stops, press D-pad UP to show the comparison ratio.");
        telemetry.addLine("Keep the robot still while Pinpoint initializes.");
        if (cameraError != null) telemetry.addData("Camera unavailable", cameraError);
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            if (vision != null) vision.close();
            return;
        }

        while (opModeIsActive() && !gamepad1.a) {
            pose.update();
            sampleTag();
            telemetry.addData("Status", "Ready; press A to start");
            pose.addPoseTelemetry();
            addTagTelemetry("Current tag", latestTagSnapshot());
            telemetry.update();
            idle();
        }
        if (!opModeIsActive()) {
            if (vision != null) vision.close();
            return;
        }

        sampleTag();
        TagSnapshot preMoveTag = latestTagSnapshot();

        int startLf = robot.tankLeftFront.getCurrentPosition();
        int startLb = robot.tankLeftBack.getCurrentPosition();
        int startRf = robot.tankRightFront.getCurrentPosition();
        int startRb = robot.tankRightBack.getCurrentPosition();
        double inchesPerCount = Math.PI * (DriveEncoderFusion.WHEEL_DIAMETER_MM / 25.4)
                / DriveEncoderFusion.COUNTS_PER_WHEEL_REV;
        double targetCounts = TEST_DISTANCE_IN / inchesPerCount;
        long startNs = System.nanoTime();
        double encoderDistanceIn = 0;

        while (opModeIsActive()
                && encoderDistanceIn < TEST_DISTANCE_IN
                && (System.nanoTime() - startNs) / 1e9 < TIMEOUT_SEC) {
            double lf = robot.tankLeftFront.getCurrentPosition() - startLf;
            double lb = robot.tankLeftBack.getCurrentPosition() - startLb;
            double rf = robot.tankRightFront.getCurrentPosition() - startRf;
            double rb = robot.tankRightBack.getCurrentPosition() - startRb;
            double meanCounts = (lf + lb + rf + rb) / 4.0;
            encoderDistanceIn = meanCounts * inchesPerCount;
            double remainingFraction = Math.max(0, (TEST_DISTANCE_IN - encoderDistanceIn)
                    / TEST_DISTANCE_IN);
            double power = Math.max(MIN_POWER, Math.min(MAX_POWER, MAX_POWER * remainingFraction));
            robot.setDrivePower(power, power, power, power);
            pose.update();
            sampleTag();

            telemetry.addData("Status", "Driving forward; keep path clear");
            telemetry.addData("Motor encoder travel (in)", "%.2f / %.2f",
                    encoderDistanceIn, TEST_DISTANCE_IN);
            addTagTelemetry("Pre-move tag", preMoveTag);
            addTagTelemetry("Current / held tag", latestTagSnapshot());
            telemetry.update();
            idle();
        }
        robot.setDrivePower(0, 0, 0, 0);
        if (!opModeIsActive()) {
            if (vision != null) vision.close();
            return;
        }

        double finalMeanCounts = (
                (robot.tankLeftFront.getCurrentPosition() - startLf)
                        + (robot.tankLeftBack.getCurrentPosition() - startLb)
                        + (robot.tankRightFront.getCurrentPosition() - startRf)
                        + (robot.tankRightBack.getCurrentPosition() - startRb)) / 4.0;
        encoderDistanceIn = finalMeanCounts * inchesPerCount;
        pose.update();
        double pinpointForwardIn = pose.pinpoint.getPosition().getX(DistanceUnit.INCH);
        boolean reached = encoderDistanceIn >= TEST_DISTANCE_IN;
        double ratio = Double.NaN;
        boolean ratioShown = false;
        boolean previousDpadUp = false;

        while (opModeIsActive()) {
            boolean dpadUp = gamepad1.dpad_up;
            if (dpadUp && !previousDpadUp) {
                ratioShown = true;
                ratio = Math.abs(pinpointForwardIn) > 0.001
                        ? encoderDistanceIn / pinpointForwardIn : Double.NaN;
            }
            previousDpadUp = dpadUp;

            telemetry.addData("Status", reached ? "24 in encoder target reached" : "Timed out before target");
            telemetry.addData("Motor encoder travel (in)", "%.2f", encoderDistanceIn);
            telemetry.addData("Pinpoint forward travel (in)", "%.2f", pinpointForwardIn);
            telemetry.addData("Forward difference (in)", "%.2f",
                    encoderDistanceIn - pinpointForwardIn);
            if (ratioShown && Double.isFinite(ratio)) {
                telemetry.addData("Diagnostic ratio (motor / Pinpoint)", "%.5f", ratio);
                telemetry.addLine("Comparison only; motor-led pose does not apply this ratio.");
            } else if (ratioShown) {
                telemetry.addLine("Ratio unavailable: Pinpoint forward travel was near zero.");
            } else {
                telemetry.addLine("Press D-pad UP to calculate/show the ratio.");
            }
            addTagTelemetry("Pre-move tag", preMoveTag);
            addTagTelemetry("Last tag reading", latestTagSnapshot());
            telemetry.update();
            idle();
        }
        robot.setDrivePower(0, 0, 0, 0);
        if (vision != null) vision.close();
    }

    private void sampleTag() {
        if (vision == null) return;
        List<BiobuzzVision.Observation> observations = vision.observe();
        BiobuzzVision.Observation best = null;
        for (BiobuzzVision.Observation observation : observations) {
            if (best == null || observation.percentFound > best.percentFound
                    || (observation.percentFound == best.percentFound
                    && observation.range < best.range)) {
                best = observation;
            }
        }
        if (best == null || !Double.isFinite(best.range) || !Double.isFinite(best.bearing)) return;

        if (!haveTagReading || !best.key.equals(tagName)) {
            tagName = best.key;
            tagRangeIn = best.range;
            tagBearingDeg = best.bearing;
        } else {
            tagRangeIn = TAG_SMOOTH_ALPHA * best.range
                    + (1.0 - TAG_SMOOTH_ALPHA) * tagRangeIn;
            double bearingError = normalizeDegrees(best.bearing - tagBearingDeg);
            tagBearingDeg = normalizeDegrees(tagBearingDeg + TAG_SMOOTH_ALPHA * bearingError);
        }
        tagPercentFound = best.percentFound;
        tagLastSeenNs = best.frameAcquisitionNs;
        haveTagReading = true;
    }

    private TagSnapshot latestTagSnapshot() {
        TagSnapshot snapshot = new TagSnapshot();
        if (!haveTagReading) return snapshot;
        snapshot.name = tagName;
        snapshot.rangeIn = tagRangeIn;
        snapshot.bearingDeg = tagBearingDeg;
        snapshot.percentFound = tagPercentFound;
        snapshot.ageMs = Math.max(0, (System.nanoTime() - tagLastSeenNs) / 1000000L);
        return snapshot;
    }

    private void addTagTelemetry(String label, TagSnapshot snapshot) {
        if (snapshot.ageMs < 0) {
            telemetry.addData(label, vision == null ? "camera unavailable" : "no tag seen yet");
            return;
        }
        String state = snapshot.ageMs < 300 ? "LIVE"
                : snapshot.ageMs <= TAG_HOLD_MS ? "HELD" : "STALE, last sample";
        telemetry.addData(label, "%s %s | range %.1f in | bearing %.1f deg | %d%% | %d ms old",
                state, snapshot.name, snapshot.rangeIn, snapshot.bearingDeg,
                snapshot.percentFound, snapshot.ageMs);
    }

    private static double normalizeDegrees(double angle) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(angle)),
                Math.cos(Math.toRadians(angle))));
    }
}
