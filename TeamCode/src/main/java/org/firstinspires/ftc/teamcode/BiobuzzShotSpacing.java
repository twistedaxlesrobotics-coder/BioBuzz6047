package org.firstinspires.ftc.teamcode;

import java.util.concurrent.TimeUnit;

/** Keeps the rear-mounted shooter far enough from the selected HIVE during bumper aim. */
final class BiobuzzShotSpacing {
    private static final double MOVE_AWAY_POWER = 0.20;
    // Give the 28-inch calibration a little clearance before stopping the correction.
    private static final double EXIT_MARGIN_PX = 0.6;
    private static final long MAX_FRAME_AGE_NS = TimeUnit.MILLISECONDS.toNanos(200);
    private static final long MOVE_TIMEOUT_NS = TimeUnit.SECONDS.toNanos(2);
    private static final long SETTLE_NS = TimeUnit.MILLISECONDS.toNanos(BiobuzzConstants.AIM_SETTLE_MS);
    private static final long NO_TIME = Long.MIN_VALUE;

    private boolean tooClose;
    private boolean moving;
    private boolean readyToFire;
    private long moveStartNs = NO_TIME;
    private long stoppedAtNs = NO_TIME;
    private String status = "Waiting for camera aim";

    void reset() {
        tooClose = false;
        moving = false;
        readyToFire = false;
        moveStartNs = NO_TIME;
        stoppedAtNs = NO_TIME;
        status = "Waiting for camera aim";
    }

    /** Returns positive chassis-forward power when the robot should move away from the HIVE. */
    double update(boolean cameraAimed, boolean gateOpen, double tagSizePx,
                  long frameNs, long nowNs) {
        readyToFire = false;
        if (gateOpen) return stop(nowNs, "Gate open");
        if (!cameraAimed) return stop(nowNs, "Waiting for camera aim");

        long ageNs = nowNs - frameNs;
        if (!Double.isFinite(tagSizePx) || tagSizePx <= 0 || ageNs < 0 || ageNs > MAX_FRAME_AGE_NS) {
            return stop(nowNs, "Waiting for a fresh HIVE tag");
        }

        double limitPx = BiobuzzShooterRpm.NEAR_TAG_SIZE_PX - (tooClose ? EXIT_MARGIN_PX : 0);
        tooClose = tagSizePx > limitPx;
        if (tooClose) {
            if (moveStartNs == NO_TIME) moveStartNs = nowNs;
            if (nowNs - moveStartNs >= MOVE_TIMEOUT_NS) {
                return stop(nowNs, "Still close. Release the bumper and reposition.");
            }
            moving = true;
            status = "Moving away from HIVE";
            return MOVE_AWAY_POWER;
        }

        if (moving || (stoppedAtNs != NO_TIME
                && (nowNs - stoppedAtNs < SETTLE_NS || frameNs <= stoppedAtNs))) {
            return stop(nowNs, "Settling and checking distance");
        }
        readyToFire = true;
        status = "At shooting distance";
        return 0;
    }

    private double stop(long nowNs, String reason) {
        if (moving) {
            moving = false;
            stoppedAtNs = nowNs;
        }
        status = reason;
        return 0;
    }

    boolean isReadyToFire() {
        return readyToFire;
    }

    String getStatus() {
        return status;
    }
}
