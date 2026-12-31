package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

/**
 * BiobuzzSpotAim
 * Non-blocking "aim at a field point" controller for teleop. It can go to a spot first and then
 * aim (start), or only aim from where the robot is (startAimOnly). Call one of them when a button
 * goes down, update() every loop while it is held (after the pose has been updated), and stop()
 * when it is released. Send leftPower and rightPower to the drivetrain.
 *
 * Phases:
 * - APPROACH: drive to the spot, forward or in reverse, whichever needs less turning. Turns in
 *   place first if pointed far off, and recovers if knocked. Gives up if the robot is blocked.
 * - AIM: pivot until the back of the robot (the shooter) faces the goal, then hold that aim. The
 *   aim is recomputed from the live pose, so if the robot is pushed it keeps facing the goal from
 *   wherever it is. It never drives back to the spot.
 * - BLOCKED: the robot could not move toward the spot. Power is zero (brakes) until stop()/start().
 *
 * CAMERA STAGE: if a camera is given with setCamera(), the AIM phase starts
 * with a faster odometry turn. It switches to camera steering near alignment when it sees the hive
 * on that side (right or left, from the goal's X; the hive is picked by name). The camera gives the
 * heading that puts the hive behind the robot's centerline (the shooter), allowing for its mount; the
 * Pinpoint heading then drives the turn. Each picture is matched with the heading the robot had when
 * it was taken, so it works while turning. If the camera does not see the hive, the odometry aim is
 * used and getStatus() says why. Call track() every loop so the recent headings are known.
 *
 * Field coordinates and heading convention are described in BiobuzzAutoDrive.
 */
public class BiobuzzSpotAim {

    private enum Phase { APPROACH, AIM, BLOCKED }

    private final BiobuzzAutoDrive pose;

    private boolean active = false;
    private Phase phase = Phase.APPROACH;

    private double spotX, spotY, goalX, goalY;

    // Approach state
    private boolean backward = false;
    private boolean pivoting = false;
    private double frozenDesired = 0;
    private double minDistance = Double.MAX_VALUE;
    private long rampStartNs = 0;
    private double progressX = 0, progressY = 0;
    private long progressMs = 0;

    // Aim state
    private boolean relocking = true;
    private boolean aimed = false;
    private long settleStartMs = -1;
    private double startHeadingDeg;
    private double startErrorDeg;
    private double aimErrorDeg;
    // Keep the chosen turn direction through small heading fluctuations near exactly 180 degrees.
    private static final double HALF_TURN_THRESHOLD_DEG = 177.0;

    // Camera stage (null = odometry only)
    private BiobuzzVision vision = null;
    private boolean haveCameraTarget = false;
    private boolean cameraTargetVisible = false;
    private double cameraTarget = 0;          // field heading the camera asks for
    private double cameraFromOdometry = 0;    // camera heading minus odometry heading, for telemetry
    private double seenFromX = 0, seenFromY = 0;
    private long aimStartMs = 0;
    private String cameraNote = "looking";    // what the camera is doing, for telemetry
    private long lastCameraFrameNs = 0; // acquisition time of the most recent accepted frame

    // Recent headings, to find what the heading was when a picture was taken
    private static final int HISTORY = 128;
    private final long[] historyNs = new long[HISTORY];
    private final double[] historyHeading = new double[HISTORY];
    private int historyNext = 0;
    private int historyCount = 0;

    /** Power to send to the left and right sides of the drivetrain. */
    public double leftPower = 0;
    public double rightPower = 0;

    public BiobuzzSpotAim(BiobuzzAutoDrive pose) {
        this.pose = pose;
    }

    /** Gives the aim a camera for its final stage. Null means odometry only. */
    public void setCamera(BiobuzzVision vision) {
        this.vision = vision;
    }

    /** Call every loop, after the pose has been updated, whether or not the aim is active. */
    public void track() {
        if (vision != null) {
            vision.applyCameraSettings();
        }
        historyNs[historyNext] = System.nanoTime();
        historyHeading[historyNext] = pose.getHeading();
        historyNext = (historyNext + 1) % HISTORY;
        if (historyCount < HISTORY) historyCount++;
    }

    public void start(double spotX, double spotY, double goalX, double goalY) {
        this.spotX = spotX;
        this.spotY = spotY;
        this.goalX = goalX;
        this.goalY = goalY;

        double x = pose.getX();
        double y = pose.getY();
        double h = pose.getHeading();
        long nowMs = System.nanoTime() / 1000000L;

        active = true;
        phase = Phase.APPROACH;
        aimed = false;
        relocking = true;
        settleStartMs = -1;
        pivoting = false;
        minDistance = Double.MAX_VALUE;
        rampStartNs = System.nanoTime();
        progressX = x;
        progressY = y;
        progressMs = nowMs;

        // Pick forward or reverse, whichever needs the smaller turn to face the spot
        double bearing = bearingTo(spotX, spotY);
        double forwardError = Math.abs(BiobuzzAutoDrive.normalizeDegrees(bearing - h));
        double reverseError = Math.abs(BiobuzzAutoDrive.normalizeDegrees(bearing + 180.0 - h));
        backward = reverseError < forwardError;
        frozenDesired = BiobuzzAutoDrive.normalizeDegrees(backward ? bearing + 180.0 : bearing);

        leftPower = 0;
        rightPower = 0;
    }

    /**
     * Aim only: pivot in place until the back of the robot faces the goal, from wherever the robot
     * is, and hold that aim from the live pose. It never drives to a spot.
     */
    public void startAimOnly(double goalX, double goalY) {
        this.goalX = goalX;
        this.goalY = goalY;

        active = true;
        beginAim(System.nanoTime() / 1000000L);

        leftPower = 0;
        rightPower = 0;
    }

    private void beginAim(long nowMs) {
        phase = Phase.AIM;
        aimed = false;
        relocking = true;
        settleStartMs = -1;
        pivoting = false;
        startHeadingDeg = pose.getHeading();
        startErrorDeg = BiobuzzAutoDrive.normalizeDegrees(pinpointAimHeading() - startHeadingDeg);
        aimErrorDeg = startErrorDeg;

        haveCameraTarget = false;
        cameraTargetVisible = false;
        lastCameraFrameNs = 0;
        aimStartMs = nowMs;
        cameraNote = "looking";
    }

    public void stop() {
        active = false;
        leftPower = 0;
        rightPower = 0;
    }

    public boolean isActive() { return active; }

    /** True once the robot is aimed at the goal and has settled. */
    public boolean isLocked() { return active && phase == Phase.AIM && aimed; }

    /** True once locked on a heading that the camera set. */
    public boolean isCameraLocked() { return isLocked() && haveCameraTarget; }

    /**
     * True only when locked on the camera's heading AND the camera saw the hive within the last
     * CAM_FIRE_FRESH_MS (not just a remembered heading). Used to allow an automatic shot.
     */
    public boolean isCameraAimed() {
        return isCameraLocked() && cameraTargetVisible
                && System.nanoTime() - lastCameraFrameNs <= BiobuzzConstants.CAM_FIRE_FRESH_MS * 1000000L;
    }

    public String getStatus() {
        if (!active) return "OFF";
        switch (phase) {
            case APPROACH: return pivoting ? "TURNING TO SPOT" : "DRIVING TO SPOT";
            case AIM:
                if (haveCameraTarget) {
                    String lockState = !aimed ? "AIMING" : isCameraAimed() ? "LOCKED" : "HOLDING";
                    return String.format("%s on CAMERA (%.1f deg error, %.1f deg from odometry) - %s",
                            lockState, aimErrorDeg, cameraFromOdometry, cameraNote);
                }
                return String.format("%s on PINPOINT (%.1f deg error) - camera: %s",
                        aimed ? "LOCKED" : "AIMING", aimErrorDeg, cameraNote);
            default: return "BLOCKED (release to reset)";
        }
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Aim", getStatus());
        if (active && phase == Phase.AIM) {
            telemetry.addData("Aim start", "heading %.1f deg | error %+.1f deg",
                    startHeadingDeg, startErrorDeg);
        }
    }

    public void update() {
        if (!active) return;
        long nowMs = System.nanoTime() / 1000000L;
        switch (phase) {
            case APPROACH: approach(nowMs); break;
            case AIM: aim(nowMs); break;
            default: leftPower = 0; rightPower = 0; break;
        }
    }

    private void approach(long nowMs) {
        double x = pose.getX();
        double y = pose.getY();
        double h = pose.getHeading();
        double distance = Math.hypot(spotX - x, spotY - y);

        minDistance = Math.min(minDistance, distance);
        boolean arrived = distance <= BiobuzzConstants.SPOT_ARRIVE_TOL_IN;
        // Closest approach: past the spot and moving away from it, close enough to call it
        boolean passed = minDistance < 3.0 && distance > minDistance + 0.5;
        if (arrived || passed) {
            beginAim(nowMs);
            aim(nowMs);
            return;
        }

        // Re-aim from the live pose, except very near the spot where the bearing is unstable
        double bearing = bearingTo(spotX, spotY);
        if (distance > BiobuzzAutoDrive.AIM_FREEZE_IN) {
            frozenDesired = BiobuzzAutoDrive.normalizeDegrees(backward ? bearing + 180.0 : bearing);
        }
        double error = BiobuzzAutoDrive.normalizeDegrees(frozenDesired - h);

        // Pointed far off: stop and turn in place first, then drive
        if (distance > BiobuzzAutoDrive.AIM_FREEZE_IN) {
            if (!pivoting && Math.abs(error) > BiobuzzAutoDrive.REAIM_TURN_DEG) {
                pivoting = true;
            } else if (pivoting && Math.abs(error) <= BiobuzzAutoDrive.TURN_TOLERANCE_DEG) {
                pivoting = false;
                rampStartNs = System.nanoTime();
            }
        }
        if (pivoting) {
            progressX = x;
            progressY = y;
            progressMs = nowMs;
            pivot(error);
            return;
        }

        // Blocked: barely moved for a while although power is being sent
        if (distance > BiobuzzAutoDrive.STALL_IGNORE_IN) {
            if (Math.hypot(x - progressX, y - progressY) >= BiobuzzAutoDrive.STALL_MIN_MOVE_IN) {
                progressX = x;
                progressY = y;
                progressMs = nowMs;
            } else if (nowMs - progressMs >= BiobuzzAutoDrive.STALL_TIME_MS) {
                phase = Phase.BLOCKED;
                leftPower = 0;
                rightPower = 0;
                return;
            }
        }

        // Slow down near the spot, and ramp up gently at the start
        double maxPower = Math.max(BiobuzzAutoDrive.DRIVE_MIN_POWER,
                Math.min(BiobuzzConstants.SPOT_APPROACH_MAX_POWER, BiobuzzAutoDrive.DRIVE_MAX_POWER));
        double rampElapsed = (System.nanoTime() - rampStartNs) / 1e9;
        double power = Math.max(BiobuzzAutoDrive.DRIVE_MIN_POWER,
                Math.min(maxPower, BiobuzzAutoDrive.DRIVE_KP * distance));
        double ramp = BiobuzzAutoDrive.DRIVE_MIN_POWER
                + (maxPower - BiobuzzAutoDrive.DRIVE_MIN_POWER)
                * (rampElapsed / Math.max(0.01, BiobuzzAutoDrive.DRIVE_RAMP_SEC));
        power = Math.min(power, ramp);

        // A positive error means the robot must turn right
        double correction = Math.max(-BiobuzzAutoDrive.HOLD_MAX_CORR,
                Math.min(BiobuzzAutoDrive.HOLD_MAX_CORR, BiobuzzAutoDrive.HOLD_KP * error));
        double base = backward ? -power : power;
        setSides(base + correction, base - correction);
    }

    private void aim(long nowMs) {
        double h = pose.getHeading();
        double odometryTarget = pinpointAimHeading();

        // A camera heading is only good from about where it was measured
        if (haveCameraTarget && Math.hypot(pose.getUncorrectedX() - seenFromX,
                pose.getUncorrectedY() - seenFromY) > BiobuzzConstants.CAM_AIM_FORGET_MOVE_IN) {
            discardCameraTarget();
        }
        updateCameraTarget(odometryTarget, h);

        double target = haveCameraTarget ? cameraTarget : odometryTarget;
        double error = BiobuzzAutoDrive.normalizeDegrees(target - h);
        if (!haveCameraTarget && Math.abs(error) >= HALF_TURN_THRESHOLD_DEG
                && Math.abs(aimErrorDeg) >= HALF_TURN_THRESHOLD_DEG) {
            error = Math.copySign(Math.abs(error), aimErrorDeg);
        }
        aimErrorDeg = error;
        double turnRate = pose.getTurnRateDegPerSec();
        boolean waitingForCamera = vision != null && BiobuzzConstants.CAM_AIM_ENABLED
                && !haveCameraTarget && nowMs - aimStartMs < BiobuzzConstants.CAM_AIM_FALLBACK_MS;
        double tolerance = haveCameraTarget
                ? BiobuzzConstants.CAM_AIM_TOLERANCE_DEG : BiobuzzConstants.AIM_TOLERANCE_DEG;
        double relockTolerance = haveCameraTarget
                ? BiobuzzConstants.CAM_AIM_RELOCK_DEG : BiobuzzConstants.AIM_RELOCK_DEG;

        // Stop as soon as the error enters the window. Use a wider window after stopping so
        // small changes in the camera's estimate don't send the drivetrain back and forth.
        double threshold = relocking ? tolerance : relockTolerance;
        boolean validError = Double.isFinite(aimErrorDeg);
        if (!validError || Math.abs(aimErrorDeg) > threshold) {
            relocking = true;
            aimed = false;
            settleStartMs = -1;
            double power = validError ? aimTurnPower(aimErrorDeg, turnRate) : 0;
            setSides(power, -power);
            return;
        }

        relocking = false;
        setSides(0, 0);
        if (haveCameraTarget && (!Double.isFinite(turnRate)
                || Math.abs(turnRate) > BiobuzzConstants.CAM_AIM_SETTLE_MAX_DPS)) {
            settleStartMs = -1;
            aimed = false;
            return;
        }
        if (settleStartMs < 0) settleStartMs = nowMs;
        aimed = !waitingForCamera && nowMs - settleStartMs >= BiobuzzConstants.AIM_SETTLE_MS;
    }

    private double pinpointAimHeading() {
        // The shooter is on the back of the robot.
        return BiobuzzAutoDrive.normalizeDegrees(bearingTo(goalX, goalY) + 180.0);
    }

    private double aimTurnPower(double headingError, double turnRate) {
        if (!Double.isFinite(turnRate)) return 0;

        double kp = haveCameraTarget ? BiobuzzConstants.CAM_AIM_TURN_KP : BiobuzzConstants.AIM_TURN_KP;
        double minPower = haveCameraTarget
                ? BiobuzzConstants.CAM_AIM_TURN_MIN_POWER : BiobuzzConstants.AIM_TURN_MIN_POWER;
        double maxPower = haveCameraTarget
                ? BiobuzzConstants.CAM_AIM_TURN_MAX_POWER : BiobuzzConstants.AIM_TURN_MAX_POWER;
        double direction = Math.signum(headingError);
        // Use the measured turn rate so a change in camera target cannot spike the derivative.
        double power = kp * Math.abs(headingError) - BiobuzzConstants.AIM_TURN_KD * direction * turnRate;
        if (power <= 0) return 0; // Let motor BRAKE slow the turn before commanding more power.
        return direction * Math.max(minPower, Math.min(maxPower, power));
    }

    /**
     * Reads the camera and, if it sees the hive on this side, sets cameraTarget: the heading that
     * puts the hive straight behind the robot's centerline.
     */
    private void updateCameraTarget(double odometryTarget, double heading) {
        cameraTargetVisible = false;
        if (vision == null) {
            cameraNote = "camera not started";
            return;
        }
        if (!BiobuzzConstants.CAM_AIM_ENABLED) {
            cameraNote = "camera aim switched off";
            return;
        }

        int side = goalX < 0 ? BiobuzzRelocalizer.SIDE_LEFT : BiobuzzRelocalizer.SIDE_RIGHT;
        double trim = goalX < 0
                ? BiobuzzConstants.CAM_AIM_TRIM_LEFT_DEG : BiobuzzConstants.CAM_AIM_TRIM_RIGHT_DEG;
        // Find this alliance's hive on the selected side using its cluster name.
        boolean right = side == BiobuzzRelocalizer.SIDE_RIGHT;
        List<BiobuzzVision.Observation> seen = vision.observe();
        BiobuzzVision.Observation best = null;
        for (BiobuzzVision.Observation o : seen) {
            if (!o.cluster || !isSideHive(o.key, right)
                    || !Double.isFinite(o.tagRobotX) || !Double.isFinite(o.tagRobotY)) continue;
            if (best == null || o.percentFound > best.percentFound) {
                best = o;
            }
        }
        if (best == null) {
            cameraNote = whyNotSeen(right);
            return;
        }

        long frameAgeNs = System.nanoTime() - best.frameAcquisitionNs;
        if (frameAgeNs < 0 || frameAgeNs > BiobuzzConstants.CAM_FIRE_FRESH_MS * 1000000L) {
            cameraNote = "waiting for a fresh frame";
            return;
        }
        if (best.frameAcquisitionNs < lastCameraFrameNs) return;
        boolean sameFrame = best.frameAcquisitionNs == lastCameraFrameNs;
        if (sameFrame && !haveCameraTarget) return;
        double wanted = sameFrame ? cameraTarget
                : headingToFace(best.tagRobotX, best.tagRobotY, headingAt(best.frameAcquisitionNs), trim);
        double cameraError = Math.abs(BiobuzzAutoDrive.normalizeDegrees(wanted - heading));
        double difference = BiobuzzAutoDrive.normalizeDegrees(wanted - odometryTarget);
        double odometryError = Math.abs(BiobuzzAutoDrive.normalizeDegrees(odometryTarget - heading));
        // Follow Pinpoint through the big turn. Once it reaches its target, allow a little extra
        // camera correction if the estimated field position was off. Retain that limit after handoff.
        double limit = haveCameraTarget || odometryError <= BiobuzzConstants.AIM_TOLERANCE_DEG
                ? BiobuzzConstants.CAM_AIM_MAX_CORRECTION_DEG : BiobuzzConstants.CAM_AIM_HANDOFF_DEG;
        if (!Double.isFinite(cameraError) || cameraError > limit) {
            cameraNote = String.format("%s visible, %.1f deg off", best.key, cameraError);
            discardCameraTarget();
            return;
        }
        cameraTargetVisible = true;
        cameraNote = "sees " + best.key;
        if (sameFrame) return;
        lastCameraFrameNs = best.frameAcquisitionNs;

        // Settle again when switching to a heading from the camera.
        if (!haveCameraTarget) {
            relocking = true;
            aimed = false;
            settleStartMs = -1;
        }
        haveCameraTarget = true;
        cameraTarget = wanted;
        cameraFromOdometry = difference;
        seenFromX = pose.getUncorrectedX();
        seenFromY = pose.getUncorrectedY();
    }

    private void discardCameraTarget() {
        if (!haveCameraTarget) return;
        haveCameraTarget = false;
        cameraTargetVisible = false;
        relocking = true;
        aimed = false;
        settleStartMs = -1;
    }

    /** The name the SDK gives the current alliance's hive on the asked side. */
    private static String expectedHiveName(boolean right) {
        if (BiobuzzAlliance.isRed()) {
            return right ? BiobuzzConstants.CAM_RED_RIGHT_HIVE_NAME : BiobuzzConstants.CAM_RED_LEFT_HIVE_NAME;
        }
        return right ? BiobuzzConstants.CAM_BLUE_RIGHT_HIVE_NAME : BiobuzzConstants.CAM_BLUE_LEFT_HIVE_NAME;
    }

    /**
     * True only if a cluster is exactly this alliance's hive on the asked side. Any other cluster,
     * including the other alliance's, is never used.
     */
    private static boolean isSideHive(String clusterName, boolean right) {
        String wanted = lettersOnly(expectedHiveName(right));
        return !wanted.isEmpty() && lettersOnly(clusterName).contains(wanted);
    }

    private static String lettersOnly(String text) {
        return text == null ? "" : text.toLowerCase().replaceAll("[^a-z]", "");
    }

    /** Why the camera is not steering, in words, for telemetry. */
    private String whyNotSeen(boolean right) {
        String state = vision.cameraState();
        if (!"STREAMING".equals(state)) return "camera " + state;
        String ids = vision.seenIds();
        if ("none".equals(ids)) return "no tags in view";
        return "sees " + ids + ", not " + expectedHiveName(right);
    }

    /**
     * The field heading that puts a point straight behind the robot's centerline. The point is given
     * relative to the robot center (right +, forward +), as seen when the robot had the given heading.
     */
    public static double headingToFace(double rightIn, double forwardIn, double heading, double trim) {
        double angle = Math.toDegrees(Math.atan2(rightIn, forwardIn));   // 0 ahead, + to the right
        return BiobuzzAutoDrive.normalizeDegrees(
                heading + BiobuzzAutoDrive.normalizeDegrees(angle - 180.0) + trim);
    }

    /** The heading the robot had at a time in the recent past, from the headings track() recorded. */
    private double headingAt(long timeNs) {
        if (historyCount == 0) return pose.getHeading();
        int newer = -1;
        for (int i = 1; i <= historyCount; i++) {
            int index = (historyNext - i + HISTORY) % HISTORY;
            if (historyNs[index] <= timeNs) {
                if (newer < 0) return historyHeading[index];
                double span = Math.max(1, historyNs[newer] - historyNs[index]);
                double fraction = (timeNs - historyNs[index]) / span;
                double change = BiobuzzAutoDrive.normalizeDegrees(
                        historyHeading[newer] - historyHeading[index]);
                return BiobuzzAutoDrive.normalizeDegrees(historyHeading[index] + fraction * change);
            }
            newer = index;
        }
        return historyHeading[newer];   // older than anything kept: use the oldest
    }

    /** Turns in place toward zero error. A positive error means turn right: left forward, right back. */
    private void pivot(double error) {
        double power = Math.max(BiobuzzAutoDrive.TURN_MIN_POWER,
                Math.min(BiobuzzAutoDrive.TURN_MAX_POWER, BiobuzzAutoDrive.TURN_KP * Math.abs(error)));
        if (error < 0) power = -power;
        setSides(power, -power);
    }

    /** Heading 0 faces +Y and 90 faces +X, so the bearing to a point is atan2(dx, dy). */
    private double bearingTo(double targetX, double targetY) {
        return Math.toDegrees(Math.atan2(
                targetX - pose.getFusedX(), targetY - pose.getFusedY()));
    }

    private void setSides(double left, double right) {
        double max = Math.max(Math.abs(left), Math.abs(right));
        if (max > 1.0) {
            left /= max;
            right /= max;
        }
        leftPower = left;
        rightPower = right;
    }
}
