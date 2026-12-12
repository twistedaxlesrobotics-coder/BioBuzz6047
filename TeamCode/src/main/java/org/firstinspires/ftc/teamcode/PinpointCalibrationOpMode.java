package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** Measures the Pinpoint while the team moves the robot by hand. */
@TeleOp(name = "Pinpoint Calibration", group = "Testing")
public class PinpointCalibrationOpMode extends LinearOpMode {
    private static final double OFFSET_STEP_MM = 5.0;
    private static final double STILL_SPEED_IN_S = 0.5;
    private static final double STILL_TURN_DEG_S = 5.0;

    private enum Test {
        PARKED("Parked drift", "Leave the robot still for about 10 seconds.", 0, 0, 0,
                "If heading drifted, press X while parked and repeat."),
        FORWARD("Forward 24 in", "Push straight forward 24 inches.", 24, 0, 0,
                "X should increase. Check the X pod direction or resolution if it is off."),
        LEFT("Left 24 in", "Push straight left 24 inches.", 0, 24, 0,
                "Y should increase. Check the Y pod direction or resolution if it is off."),
        TURN("360 deg left turn", "Turn once counterclockwise around the same point.", 0, 0, 360,
                "If XY moves during the turn, compare pod offsets and signs.");

        final String name, directions, check;
        final double forwardIn, leftIn, headingDeg;

        Test(String name, String directions, double forwardIn, double leftIn,
             double headingDeg, String check) {
            this.name = name;
            this.directions = directions;
            this.forwardIn = forwardIn;
            this.leftIn = leftIn;
            this.headingDeg = headingDeg;
            this.check = check;
        }
    }

    private GoBildaPinpointDriver pinpoint;
    private int selectedTest;
    private double xOffsetMm = BiobuzzAutoDrive.PINPOINT_X_POD_OFFSET_MM;
    private double yOffsetMm = BiobuzzAutoDrive.PINPOINT_Y_POD_OFFSET_MM;
    private Trial trial;
    private boolean measuring;
    private String message = "Set up the selected test, then press A.";

    @Override
    public void runOpMode() {
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, BiobuzzAutoDrive.PINPOINT_NAME);
        if (pinpoint == null) {
            telemetry.addData("Pinpoint", "Missing from configuration. Expected '%s'.",
                    BiobuzzAutoDrive.PINPOINT_NAME);
            telemetry.update();
            waitForStart();
            return;
        }

        BiobuzzAutoDrive.configurePinpoint(pinpoint);
        telemetry.addLine("Press START to run the Pinpoint tests.");
        telemetry.update();
        try {
            waitForStart();
            Test[] tests = Test.values();
            while (opModeIsActive()) {
                pinpoint.update();
                long nowNs = System.nanoTime();
                GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
                boolean ready = status == GoBildaPinpointDriver.DeviceStatus.READY;
                boolean changeLeft = gamepad1.dpadLeftWasPressed();
                boolean changeRight = gamepad1.dpadRightWasPressed();
                boolean calibrate = gamepad1.xWasPressed();
                boolean sample = gamepad1.aWasPressed();
                int xSteps = (gamepad2.dpadRightWasPressed() ? 1 : 0)
                        - (gamepad2.dpadLeftWasPressed() ? 1 : 0);
                int ySteps = (gamepad2.dpadUpWasPressed() ? 1 : 0)
                        - (gamepad2.dpadDownWasPressed() ? 1 : 0);
                boolean restoreOffsets = gamepad2.bWasPressed();

                if (gamepad1.bWasPressed() || (measuring && !ready)) {
                    trial = null;
                    measuring = false;
                    message = ready ? "Test cleared." : "Test interrupted. Check the Pinpoint status.";
                } else if (measuring) {
                    trial.update(pinpoint, nowNs);
                    if (sample) {
                        measuring = false;
                        message = "Result held. Press A for another run.";
                    }
                } else {
                    if (changeLeft != changeRight) {
                        selectedTest = (selectedTest + tests.length + (changeRight ? 1 : -1)) % tests.length;
                        trial = null;
                        message = "Set up the selected test, then press A.";
                    }
                    if (ready && (restoreOffsets || xSteps != 0 || ySteps != 0)) {
                        applyTrialOffsets(restoreOffsets, xSteps, ySteps);
                    }
                    if (calibrate) {
                        recalibrate(ready);
                    } else if (sample) {
                        if (ready) {
                            trial = new Trial(pinpoint, nowNs);
                            measuring = true;
                            message = "Measuring. Press A to finish.";
                        } else {
                            message = "Wait for the Pinpoint to report READY.";
                        }
                    }
                }

                Test test = tests[selectedTest];
                telemetry.addData("Pinpoint", status);
                telemetry.addData("Test", test.name);
                telemetry.addLine(test.directions);
                telemetry.addData("Pod offsets", "X %.1f | Y %.1f mm", xOffsetMm, yOffsetMm);
                if (trial != null) {
                    telemetry.addData("Measured", "forward %+.2f in | left %+.2f in | turn %+.1f deg",
                            trial.forwardIn, trial.leftIn, trial.headingDeg);
                    telemetry.addData("Error", "forward %+.2f in | left %+.2f in | turn %+.1f deg",
                            trial.forwardIn - test.forwardIn, trial.leftIn - test.leftIn,
                            trial.headingDeg - test.headingDeg);
                    telemetry.addData("Elapsed", "%.1f s", trial.seconds);
                    if (test == Test.PARKED || test == Test.TURN) {
                        telemetry.addData("Peak position shift", "%.2f in", trial.peakShiftIn);
                    }
                    if (!measuring) telemetry.addLine(test.check);
                }
                telemetry.addLine(message);
                telemetry.addLine("GP1 D-pad L/R test | A start/finish | B clear | X recalibrate while parked");
                telemetry.addLine("GP2 D-pad L/R adjust X | U/D adjust Y | B restore match offsets");
                telemetry.update();
                sleep(25);
            }
        } finally {
            if (xOffsetMm != BiobuzzAutoDrive.PINPOINT_X_POD_OFFSET_MM
                    || yOffsetMm != BiobuzzAutoDrive.PINPOINT_Y_POD_OFFSET_MM) {
                pinpoint.setOffsets(BiobuzzAutoDrive.PINPOINT_X_POD_OFFSET_MM,
                        BiobuzzAutoDrive.PINPOINT_Y_POD_OFFSET_MM, DistanceUnit.MM);
            }
        }
    }

    private void applyTrialOffsets(boolean restore, int xSteps, int ySteps) {
        xOffsetMm = restore ? BiobuzzAutoDrive.PINPOINT_X_POD_OFFSET_MM : xOffsetMm + xSteps * OFFSET_STEP_MM;
        yOffsetMm = restore ? BiobuzzAutoDrive.PINPOINT_Y_POD_OFFSET_MM : yOffsetMm + ySteps * OFFSET_STEP_MM;
        pinpoint.setOffsets(xOffsetMm, yOffsetMm, DistanceUnit.MM);
        trial = null;
        message = restore ? "Match offsets restored." : "Trial offsets set. Press A to compare.";
    }

    private void recalibrate(boolean ready) {
        if (!ready) {
            message = "Wait for the Pinpoint to report READY.";
            return;
        }
        double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH),
                pinpoint.getVelY(DistanceUnit.INCH));
        double turnRate = Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
        if (speed <= STILL_SPEED_IN_S && turnRate <= STILL_TURN_DEG_S) {
            pinpoint.recalibrateIMU();
            trial = null;
            message = "IMU calibration requested. Keep the robot still until READY.";
        } else {
            message = "Park the robot before recalibrating.";
        }
    }

    private static final class Trial {
        final double startX, startY, startHeading, cosHeading, sinHeading;
        final long startNs;
        double forwardIn, leftIn, headingDeg, peakShiftIn, seconds;

        Trial(GoBildaPinpointDriver pinpoint, long startNs) {
            startX = pinpoint.getPosX(DistanceUnit.INCH);
            startY = pinpoint.getPosY(DistanceUnit.INCH);
            startHeading = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
            cosHeading = Math.cos(Math.toRadians(startHeading));
            sinHeading = Math.sin(Math.toRadians(startHeading));
            this.startNs = startNs;
        }

        void update(GoBildaPinpointDriver pinpoint, long nowNs) {
            double dx = pinpoint.getPosX(DistanceUnit.INCH) - startX;
            double dy = pinpoint.getPosY(DistanceUnit.INCH) - startY;
            forwardIn = cosHeading * dx + sinHeading * dy;
            leftIn = -sinHeading * dx + cosHeading * dy;
            headingDeg = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES) - startHeading;
            peakShiftIn = Math.max(peakShiftIn, Math.hypot(dx, dy));
            seconds = (nowNs - startNs) / 1e9;
        }
    }
}
