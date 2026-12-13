package org.firstinspires.ftc.teamcode;

/**
 * BiobuzzAutoFire
 * Shoots by itself once the CAMERA has aimed the robot. While a bumper is held, as soon as the aim
 * is locked on the camera and the shooter is at speed, it asks for the gate to be open for
 * AUTO_FIRE_MS. A fresh camera lock is required to start auto-fire.
 *
 * It fires once for each press of a bumper: release and press again to shoot again. Releasing the
 * bumper closes the gate at once. The driver's gate trigger works as always.
 */
public class BiobuzzAutoFire {

    private int heldBumper = 0;
    private boolean firing = false;
    private boolean done = false;
    private long startMs = 0;
    private String status = "ready (hold a bumper)";

    /**
     * Call every loop. Returns true while the gate should be held open.
     *
     * @param bumper       the bumper being held: 0 = none, 1 = left, 2 = right
     * @param cameraAimed  true only when the aim is locked on what the camera sees right now
     * @param shooterReady true when the shooter wheel is at its target speed
     */
    public boolean update(int bumper, boolean cameraAimed, boolean shooterReady) {
        return update(bumper, cameraAimed, true, shooterReady);
    }

    /** Some drive modes also verify the distance before starting a shot. */
    boolean update(int bumper, boolean cameraAimed, boolean spacingReady, boolean shooterReady) {
        long nowMs = System.nanoTime() / 1000000L;

        // A new press (or a release) starts over
        if (bumper != heldBumper) {
            heldBumper = bumper;
            firing = false;
            done = false;
        }

        if (!BiobuzzConstants.AUTO_FIRE_ENABLED) {
            status = "OFF";
            return false;
        }
        if (bumper == 0) {
            status = "ready (hold a bumper)";
            return false;
        }

        if (firing) {
            // Once started, the shot runs its full time even if the camera loses sight
            if (nowMs - startMs >= BiobuzzConstants.AUTO_FIRE_MS) {
                firing = false;
                done = true;
            }
        } else if (!done) {
            if (!cameraAimed) {
                status = "waiting for camera aim";
            } else if (!spacingReady) {
                status = "waiting for shot distance";
            } else if (!shooterReady) {
                status = "waiting for shooter speed";
            } else {
                firing = true;
                startMs = nowMs;
            }
        }

        if (firing) {
            status = "SHOOTING";
        } else if (done) {
            status = "done (release the bumper to shoot again)";
        }
        return firing;
    }

    public String getStatus() {
        return status;
    }
}
