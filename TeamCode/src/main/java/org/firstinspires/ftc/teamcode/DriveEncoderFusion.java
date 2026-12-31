package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Telemetry-only comparison and blend of Pinpoint odometry and the four drive
 * motor encoders. Call update() immediately after Pinpoint.update().
 *
 * The drive encoders measure traction wheel motion, so this is a diagnostic
 * estimate rather than an independent absolute position sensor.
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

    // Equal blend is a starting point for comparison. Tune only after checking
    // logged runs against measured distances on the field.
    public static final double PINPOINT_WEIGHT = 0.5;

    private final BiobuzzHardware robot;
    private boolean initialized;
    private int prevLeftFront, prevLeftBack, prevRightFront, prevRightBack;
    private double prevPinpointForward, prevPinpointLeft;
    private double fusedX, fusedY;
    private double lastMotorForward, lastPinpointForward, lastForwardDifference;

    public DriveEncoderFusion(BiobuzzHardware robot) {
        this.robot = robot;
    }

    /** Reset the comparison origin to the robot's current encoder and Pinpoint readings. */
    public void reset(Pose2D pinpointPosition, double fieldX, double fieldY) {
        prevLeftFront = robot.tankLeftFront.getCurrentPosition();
        prevLeftBack = robot.tankLeftBack.getCurrentPosition();
        prevRightFront = robot.tankRightFront.getCurrentPosition();
        prevRightBack = robot.tankRightBack.getCurrentPosition();
        prevPinpointForward = pinpointPosition.getX(DistanceUnit.INCH);
        prevPinpointLeft = pinpointPosition.getY(DistanceUnit.INCH);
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
            reset(pinpointPosition, 0, 0);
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
        double fusedForward = PINPOINT_WEIGHT * pinForward
                + (1.0 - PINPOINT_WEIGHT) * motorForward;
        double fusedLeft = pinLeft;

        // Match BiobuzzAutoDrive's field convention: heading is clockwise from
        // field +Y; local forward and left are rotated into field coordinates.
        double h = Math.toRadians(headingDegrees);
        fusedX += fusedForward * Math.sin(h) + fusedLeft * Math.cos(h);
        fusedY += fusedForward * Math.cos(h) - fusedLeft * Math.sin(h);

        lastMotorForward = motorForward;
        lastPinpointForward = pinForward;
        lastForwardDifference = motorForward - pinForward;
        prevLeftFront = lf;
        prevLeftBack = lb;
        prevRightFront = rf;
        prevRightBack = rb;
        prevPinpointForward = pinpointPosition.getX(DistanceUnit.INCH);
        prevPinpointLeft = pinpointPosition.getY(DistanceUnit.INCH);
    }

    public double getX() { return fusedX; }
    public double getY() { return fusedY; }
    public double getMotorForwardDelta() { return lastMotorForward; }
    public double getPinpointForwardDelta() { return lastPinpointForward; }
    public double getForwardDifference() { return lastForwardDifference; }
}
