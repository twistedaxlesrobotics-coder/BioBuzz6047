package org.firstinspires.ftc.teamcode;

/**
 * BiobuzzShooterRpm
 * The shooter speed for the distance to the target, using the odometry position.
 *
 * The target is the goal point on the half of the field the robot is on (X of 0 or more is the right
 * half). At SHOOT_NEAR_DIST_IN or closer the speed is SHOOT_NEAR_RPM, at SHOOT_FAR_DIST_IN or
 * farther it is SHOOT_FAR_RPM, and in between it changes linearly. If the odometry has failed, the
 * speed is SHOOT_FALLBACK_RPM.
 */
public class BiobuzzShooterRpm {

    // POLLEN shots measured on BioBuzz at 28 in and about 40 in from the HIVE.
    private static final double NEAR_TAG_SIZE_PX = 38.7;
    private static final double FAR_TAG_SIZE_PX = 29.5;
    private static final double FAR_TAG_RPM = 2450.0;
    private static final double CAMERA_RPM_SCALE = 1.0;

    private String note = "";

    static double rpmForTagSize(double tagSizePx) {
        double fraction = (NEAR_TAG_SIZE_PX - tagSizePx) / (NEAR_TAG_SIZE_PX - FAR_TAG_SIZE_PX);
        double clamped = Math.max(0.0, Math.min(1.0, fraction));
        return (BiobuzzConstants.RPM_CLOSE
                + clamped * (FAR_TAG_RPM - BiobuzzConstants.RPM_CLOSE)) * CAMERA_RPM_SCALE;
    }

    /** The speed for a distance in inches. */
    public static double rpmForDistance(double distanceIn) {
        if (distanceIn <= BiobuzzConstants.SHOOT_NEAR_DIST_IN) {
            return BiobuzzConstants.SHOOT_NEAR_RPM;
        }
        if (distanceIn >= BiobuzzConstants.SHOOT_FAR_DIST_IN) {
            return BiobuzzConstants.SHOOT_FAR_RPM;
        }
        double fraction = (distanceIn - BiobuzzConstants.SHOOT_NEAR_DIST_IN)
                / (BiobuzzConstants.SHOOT_FAR_DIST_IN - BiobuzzConstants.SHOOT_NEAR_DIST_IN);
        return BiobuzzConstants.SHOOT_NEAR_RPM
                + fraction * (BiobuzzConstants.SHOOT_FAR_RPM - BiobuzzConstants.SHOOT_NEAR_RPM);
    }

    /**
     * The speed the shooter should run at when it is on. Call every loop after the pose has been
     * updated. Pass null if there is no odometry.
     */
    public double update(BiobuzzAutoDrive pose) {
        if (pose == null) {
            note = String.format("ODOMETRY FAILED (no Pinpoint) - fixed %.0f rpm",
                    BiobuzzConstants.SHOOT_FALLBACK_RPM);
            return BiobuzzConstants.SHOOT_FALLBACK_RPM;
        }
        if (!pose.isHealthy()) {
            note = String.format("ODOMETRY FAILED (position %.0f, %.0f is off the field) - fixed %.0f rpm",
                    pose.getX(), pose.getY(), BiobuzzConstants.SHOOT_FALLBACK_RPM);
            return BiobuzzConstants.SHOOT_FALLBACK_RPM;
        }

        boolean right = pose.getX() >= 0;
        double targetX = right ? BiobuzzConstants.GOAL_RIGHT_X : BiobuzzConstants.GOAL_LEFT_X;
        double targetY = right ? BiobuzzConstants.GOAL_RIGHT_Y : BiobuzzConstants.GOAL_LEFT_Y;
        double distance = Math.hypot(targetX - pose.getX(), targetY - pose.getY());
        double rpm = rpmForDistance(distance);

        note = String.format("%.1f in to the %s target = %.0f rpm",
                distance, right ? "RIGHT" : "LEFT", rpm);
        return rpm;
    }

    /** What the last update() worked out, for telemetry. */
    public String getNote() {
        return note;
    }
}
