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

    private final BiobuzzHardware robot;
    private boolean initialized;
    private int prevLeftFront, prevLeftBack, prevRightFront, prevRightBack;
    private double prevPinpointForward, prevPinpointLeft;
    private double prevHeadingDegrees;
    private double fusedX, fusedY;
    private double lastMotorForward, lastPinpointForward, lastPinpointLeft;
    private double lastForwardDifference;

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
        lastForwardDifference = 0;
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

        double pinForward = pinpointPosition.getX(DistanceUnit.INCH) - prevPinpointForward;
        double pinLeft = pinpointPosition.getY(DistanceUnit.INCH) - prevPinpointLeft;
        // This is a tank drive: use driven-wheel travel as the translation
        // source and do not integrate a lateral motion component.
        double fusedForward = motorForward;
        double headingDelta = normalizeDegrees(headingDegrees - prevHeadingDegrees);
        double middleHeading = Math.toRadians(prevHeadingDegrees + headingDelta * 0.5);

        // Field heading is clockwise from +Y. Midpoint heading projects this
        // loop's forward travel along the robot's short turn arc.
        fusedX += fusedForward * Math.sin(middleHeading);
        fusedY += fusedForward * Math.cos(middleHeading);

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
}
