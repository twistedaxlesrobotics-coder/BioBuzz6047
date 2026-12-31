package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Motor-led pose estimate for a tank drive, using Pinpoint heading and keeping
 * Pinpoint odometry as a comparison. Call update() after Pinpoint.update().
 * Drive encoders measure traction wheel motion, so this is not an absolute
 * position reference.
 */
public final class DriveEncoderFusion {
    // From the robot details supplied: 96 mm Rhino wheels and 384.5 encoder
    // counts per motor gearbox output revolution. The 24T pinion drives a 36T
    // wheel gear, so the wheel turns 24/36 rev per motor output revolution.
    public static final double WHEEL_DIAMETER_MM = 96.0;
    public static final double MOTOR_COUNTS_PER_GEARBOX_OUTPUT_REV = 384.5;
    public static final double MOTOR_PINION_TEETH = 24.0;
    public static final double WHEEL_GEAR_TEETH = 36.0;
    public static final double COUNTS_PER_WHEEL_REV =
            MOTOR_COUNTS_PER_GEARBOX_OUTPUT_REV * WHEEL_GEAR_TEETH / MOTOR_PINION_TEETH;
    private static final long CHECK_WINDOW_NS = 250_000_000L;
    private static final double CORRECTION_ENTER_IN = 0.35;
    private static final double CORRECTION_EXIT_IN = 0.15;
    private static final double COMMAND_POWER_THRESHOLD = 0.20;
    private static final double MOTION_THRESHOLD_IN = 0.08;
    private static final double ROTATION_MOTION_THRESHOLD_DEG = 3.0;

    private final BiobuzzHardware robot;
    private boolean initialized;
    private int prevLeftFront, prevLeftBack, prevRightFront, prevRightBack;
    private double prevPinpointForward, prevPinpointLeft;
    private double prevHeadingDegrees;
    private double fusedX, fusedY;
    private double lastMotorForward, lastPinpointForward, lastPinpointLeft;
    private double lastForwardDifference;
    private long checkWindowStartNs;
    private double windowMotorX, windowMotorY, windowPinpointX, windowPinpointY;
    private double windowMotorWheelTravel, windowPinpointTravel, windowHeadingChange;
    private double windowCommandPower, windowSamples;
    private double lastDisagreementIn;
    private int agreeingWindows;
    private boolean usingPinpointCorrection;
    private String motionStatus = "Waiting for movement";

    public DriveEncoderFusion(BiobuzzHardware robot) {
        this.robot = robot;
    }

    /** Reset the comparison origin to the robot's current encoder and Pinpoint readings. */
    public void reset(Pose2D pinpointPosition, double headingDegrees, double fieldX, double fieldY) {
        prevLeftFront = robot.tankLeftFront.getCurrentPosition();
        prevLeftBack = robot.tankLeftBack.getCurrentPosition();
        prevRightFront = robot.tankRightFront.getCurrentPosition();
        prevRightBack = robot.tankRightBack.getCurrentPosition();
        prevPinpointForward = pinpointPosition.getX(DistanceUnit.INCH);
        prevPinpointLeft = pinpointPosition.getY(DistanceUnit.INCH);
        prevHeadingDegrees = headingDegrees;
        fusedX = fieldX;
        fusedY = fieldY;
        lastMotorForward = 0;
        lastPinpointForward = 0;
        lastPinpointLeft = 0;
        lastForwardDifference = 0;
        checkWindowStartNs = System.nanoTime();
        clearWindow();
        lastDisagreementIn = 0;
        agreeingWindows = 0;
        usingPinpointCorrection = false;
        motionStatus = "Motor encoders (normal)";
        initialized = true;
    }

    /** Update from one same-loop set of Pinpoint and motor encoder readings. */
    public void update(Pose2D pinpointPosition, double headingDegrees) {
        if (!initialized) {
            reset(pinpointPosition, headingDegrees, 0, 0);
            return;
        }

        int lf = robot.tankLeftFront.getCurrentPosition();
        int lb = robot.tankLeftBack.getCurrentPosition();
        int rf = robot.tankRightFront.getCurrentPosition();
        int rb = robot.tankRightBack.getCurrentPosition();

        double leftCounts = ((lf - prevLeftFront) + (lb - prevLeftBack)) / 2.0;
        double rightCounts = ((rf - prevRightFront) + (rb - prevRightBack)) / 2.0;
        double meanCounts = (leftCounts + rightCounts) / 2.0;
        double inchesPerCount = (Math.PI * (WHEEL_DIAMETER_MM / 25.4))
                / COUNTS_PER_WHEEL_REV;
        double motorForward = meanCounts * inchesPerCount;
        double motorWheelTravel = (Math.abs(leftCounts) + Math.abs(rightCounts))
                * 0.5 * inchesPerCount;

        double pinForward = pinpointPosition.getX(DistanceUnit.INCH) - prevPinpointForward;
        double pinLeft = pinpointPosition.getY(DistanceUnit.INCH) - prevPinpointLeft;
        // This is a tank drive: use driven-wheel travel as the translation
        // source and do not integrate a lateral motion component.
        double fusedForward = motorForward;
        double headingDelta = normalizeDegrees(headingDegrees - prevHeadingDegrees);
        double middleHeading = Math.toRadians(prevHeadingDegrees + headingDelta * 0.5);

        // Field heading is clockwise from +Y. Midpoint heading projects this
        // loop's forward travel along the robot's short turn arc.
        double motorX = fusedForward * Math.sin(middleHeading);
        double motorY = fusedForward * Math.cos(middleHeading);
        double pinX = pinForward * Math.sin(middleHeading) + pinLeft * Math.cos(middleHeading);
        double pinY = pinForward * Math.cos(middleHeading) - pinLeft * Math.sin(middleHeading);
        if (usingPinpointCorrection) {
            fusedX += pinX;
            fusedY += pinY;
        } else {
            fusedX += motorX;
            fusedY += motorY;
        }

        windowMotorX += motorX;
        windowMotorY += motorY;
        windowPinpointX += pinX;
        windowPinpointY += pinY;
        windowMotorWheelTravel += motorWheelTravel;
        windowPinpointTravel += Math.hypot(pinForward, pinLeft);
        windowHeadingChange += Math.abs(headingDelta);
        windowCommandPower += (Math.abs(robot.tankLeftFront.getPower())
                + Math.abs(robot.tankLeftBack.getPower())
                + Math.abs(robot.tankRightFront.getPower())
                + Math.abs(robot.tankRightBack.getPower())) / 4.0;
        windowSamples += 1.0;

        lastMotorForward = motorForward;
        lastPinpointForward = pinForward;
        lastPinpointLeft = pinLeft;
        lastForwardDifference = motorForward - pinForward;
        prevLeftFront = lf;
        prevLeftBack = lb;
        prevRightFront = rf;
        prevRightBack = rb;
        prevPinpointForward = pinpointPosition.getX(DistanceUnit.INCH);
        prevPinpointLeft = pinpointPosition.getY(DistanceUnit.INCH);
        prevHeadingDegrees = headingDegrees;

        evaluateWindow(System.nanoTime());
    }

    private void evaluateWindow(long nowNs) {
        if (nowNs - checkWindowStartNs < CHECK_WINDOW_NS) return;

        double dx = windowPinpointX - windowMotorX;
        double dy = windowPinpointY - windowMotorY;
        lastDisagreementIn = Math.hypot(dx, dy);
        double meanPower = windowSamples > 0 ? windowCommandPower / windowSamples : 0;
        boolean pinpointMoved = windowPinpointTravel >= MOTION_THRESHOLD_IN
                || windowHeadingChange >= ROTATION_MOTION_THRESHOLD_DEG;
        boolean motorWheelsMoved = windowMotorWheelTravel >= MOTION_THRESHOLD_IN;

        if (meanPower >= COMMAND_POWER_THRESHOLD && !pinpointMoved && !motorWheelsMoved) {
            motionStatus = "Powered, no movement: possible obstruction or stall";
            agreeingWindows = 0;
        } else if (!usingPinpointCorrection && lastDisagreementIn >= CORRECTION_ENTER_IN) {
            // Motor movement already entered the candidate. Replace that whole
            // window with Pinpoint-observed chassis movement to account for a bump,
            // wheel slip, or another transient mismatch.
            fusedX += dx;
            fusedY += dy;
            usingPinpointCorrection = true;
            agreeingWindows = 0;
            motionStatus = "Pinpoint correction: motion mismatch";
        } else if (usingPinpointCorrection) {
            if (lastDisagreementIn <= CORRECTION_EXIT_IN) {
                agreeingWindows++;
                if (agreeingWindows >= 2) {
                    usingPinpointCorrection = false;
                    agreeingWindows = 0;
                    motionStatus = "Motor encoders: agreement restored";
                } else {
                    motionStatus = "Pinpoint correction: checking agreement";
                }
            } else {
                agreeingWindows = 0;
                motionStatus = "Pinpoint correction: motion mismatch";
            }
        } else {
            motionStatus = motorWheelsMoved || pinpointMoved
                    ? "Motor encoders: sources agree" : "Stopped";
        }

        checkWindowStartNs = nowNs;
        clearWindow();
    }

    private void clearWindow() {
        windowMotorX = 0;
        windowMotorY = 0;
        windowPinpointX = 0;
        windowPinpointY = 0;
        windowMotorWheelTravel = 0;
        windowPinpointTravel = 0;
        windowHeadingChange = 0;
        windowCommandPower = 0;
        windowSamples = 0;
    }

    private static double normalizeDegrees(double angle) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(angle)),
                Math.cos(Math.toRadians(angle))));
    }

    public double getX() { return fusedX; }
    public double getY() { return fusedY; }
    public double getMotorForwardDelta() { return lastMotorForward; }
    public double getPinpointForwardDelta() { return lastPinpointForward; }
    public double getPinpointLeftDelta() { return lastPinpointLeft; }
    public double getForwardDifference() { return lastForwardDifference; }
    public double getDisagreementIn() { return lastDisagreementIn; }
    public String getMotionStatus() { return motionStatus; }
}
