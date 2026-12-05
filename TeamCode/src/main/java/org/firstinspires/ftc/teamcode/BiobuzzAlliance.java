package org.firstinspires.ftc.teamcode;

/**
 * BiobuzzAlliance
 * Which alliance we are, red or blue. It starts as BiobuzzConstants.ALLIANCE_IS_RED when the app
 * starts, and the driver switches it with Gamepad 2 A, during INIT or while running. It is shared by
 * every OpMode and stays as it was until the Robot Controller app is restarted.
 *
 * The camera aim uses it to pick which hive clusters count, so the robot never aims at the other
 * alliance's hives.
 */
public class BiobuzzAlliance {

    private static boolean red = BiobuzzConstants.ALLIANCE_IS_RED;

    private BiobuzzAlliance() {}

    public static synchronized boolean isRed() {
        return red;
    }

    public static synchronized void toggle() {
        red = !red;
    }

    /** "RED" or "BLUE", for telemetry. */
    public static synchronized String name() {
        return red ? "RED" : "BLUE";
    }
}
