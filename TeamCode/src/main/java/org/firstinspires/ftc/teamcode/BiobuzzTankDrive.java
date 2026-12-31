
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

@TeleOp(name = "Biobuzz Arcade Drive", group = "Linear Opmode")
public class BiobuzzTankDrive extends LinearOpMode {

    // Declare robot hardware
    BiobuzzHardware robot = new BiobuzzHardware();

    // Shooter state
    BiobuzzConstants.ShooterPreset targetPreset =
            BiobuzzConstants.ShooterPreset.STOP;

    // Drive state
    boolean isReversed = false;

    // Button state for detecting D-pad presses
    boolean prevDpadRight = false;

    // Drive ramp state (limits how fast drive/turn power can change)
    double rampedDrive = 0.0;
    double rampedTurn = 0.0;
    ElapsedTime rampTimer = new ElapsedTime();

    // Field position from the Pinpoint (null if the sensor is not available)
    BiobuzzAutoDrive pose = null;
    boolean prevPoseReset = false;

    // Bumper aim (Gamepad 1): 0 = off, 1 = left hive, 2 = right hive
    int assistSelection = 0;
    boolean prevAimLocked = false;
    boolean prevCameraLocked = false;

    // Aiming at a hive uses the Pinpoint pose.
    BiobuzzSpotAim spotAim = null;

    // AprilTag camera: each time the gate opens it looks for a goal tag and corrects the position
    // (null if the camera is turned off or not found)
    BiobuzzVision vision = null;
    BiobuzzRelocalizer relocalizer = null;
    boolean prevGateOpen = false;
    boolean prevForceButton = false;

    // Shoots by itself once the camera has aimed
    BiobuzzAutoFire autoFire = new BiobuzzAutoFire();

    // Shooter speed currently asked for and the tag used to choose it
    double shooterTargetRpm = 0.0;
    private int shooterTagId = -1;
    private double shooterTagSizePx;

    // Why the camera did not start, if it did not
    String cameraError = null;

    // Gamepad 2 A switches the alliance
    boolean prevAllianceButton = false;

    // Straight-drive assist uses the hub IMU: heading = -yaw + offset (null if no IMU)
    IMU imu = null;
    double imuHeadingOffset = 0.0;

    // Straight-drive gyro assist: the heading being held while driving straight
    boolean straightHolding = false;
    double straightHeading = 0.0;

    @Override
    public void runOpMode() {

        // Initialize robot hardware
        robot.init(hardwareMap);

        // Pick up the pose the auto ended at, or the reset pose if there isn't one
        try {
            pose = new BiobuzzAutoDrive(this, robot);
            pose.initWithoutCalibration();
            pose.setStartPose(
                    PoseStore.getX(),
                    PoseStore.getY(),
                    PoseStore.getHeading()
            );
            spotAim = new BiobuzzSpotAim(pose);
        } catch (Exception e) {
            pose = null;
            spotAim = null;
        }

        // Pixel-based shooter speed can run with or without the Pinpoint.
        boolean usePoseTracking = pose != null
                && (BiobuzzConstants.CAM_ENABLED_TELEOP || BiobuzzConstants.CAM_AIM_ENABLED);
        try {
            vision = BiobuzzVision.forArcadeDrive(hardwareMap, usePoseTracking);
            if (usePoseTracking && BiobuzzConstants.CAM_ENABLED_TELEOP) {
                relocalizer = new BiobuzzRelocalizer(vision, pose);
            }
        } catch (RuntimeException e) {
            if (vision != null) vision.close();
            vision = null;
            relocalizer = null;
            cameraError = e.getMessage();
        }
        if (spotAim != null) {
            spotAim.setCamera(usePoseTracking ? vision : null);
        }

        // Start the hub IMU at the heading the auto ended with (or the reset heading)
        try {
            imu = hardwareMap.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    BiobuzzConstants.HUB_LOGO_DIRECTION,
                    BiobuzzConstants.HUB_USB_DIRECTION)));
            imu.resetYaw();
            imuHeadingOffset = PoseStore.getHeading();
        } catch (Exception e) {
            imu = null;
        }

        // While waiting for START, keep showing whether the camera is working
        while (opModeInInit()) {
            // Gamepad 2 A switches the alliance (Start + A assigns a gamepad, so it does not count)
            if (gamepad2.a && !prevAllianceButton && !gamepad2.start) {
                BiobuzzAlliance.toggle();
            }
            prevAllianceButton = gamepad2.a;

            if (vision != null) {
                vision.applyCameraSettings();
            }
            telemetry.addData("ALLIANCE", "%s  (Gamepad 2 A switches)", BiobuzzAlliance.name());
            BiobuzzVision.addStatusTelemetry(telemetry, vision, cameraError);
            telemetry.addData("Status", "Initialized");
            telemetry.addData("Drive Mode", "Arcade");
            telemetry.update();
            sleep(50);
        }

        // Wait for the driver to press PLAY
        waitForStart();
        rampTimer.reset();
        boolean shooterGateOpen = false;
        boolean shooterWasOn = false;

        // Main robot control loop
        while (opModeIsActive()) {

            // --- Alliance (Gamepad 2 A switches red / blue) ---
            // The camera aim only uses this alliance's hives. Drop any aim in progress on a switch.
            if (gamepad2.a && !prevAllianceButton && !gamepad2.start) {
                BiobuzzAlliance.toggle();
                if (spotAim != null) {
                    spotAim.stop();
                }
                assistSelection = 0;
                gamepad2.rumble(0.3, 0.3, 150);
            }
            prevAllianceButton = gamepad2.a;


            // --- Toggle Front/Back Orientation (D-pad Right) ---

            if (gamepad1.dpad_right && !prevDpadRight) {
                isReversed = !isReversed;
            }

            prevDpadRight = gamepad1.dpad_right;


            // --- Field Pose (Pinpoint) ---

            // Failsafe: Gamepad 2 D-pad up resets the pose and heading to the known reset position
            boolean poseReset = gamepad2.dpad_up && !prevPoseReset;
            prevPoseReset = gamepad2.dpad_up;

            if (poseReset && imu != null) {
                imuHeadingOffset = PoseStore.RESET_HEADING + getImuYaw();
            }

            if (pose != null) {
                if (poseReset) {
                    pose.setStartPose(
                            PoseStore.RESET_X,
                            PoseStore.RESET_Y,
                            PoseStore.RESET_HEADING
                    );
                }

                pose.update();
                PoseStore.save(pose.getX(), pose.getY(), pose.getHeading());

                // Camera: each time the gate opens, look for a goal tag and correct the position.
                // Only X and Y change, so the IMU heading hold is not disturbed.
                boolean gateOpen = gamepad1.right_trigger > BiobuzzConstants.GATE_TRIGGER_THRESHOLD;
                if (relocalizer != null) {
                    if (gateOpen && !prevGateOpen) {
                        // The bumper being held says which hive we are shooting at
                        relocalizer.request(BiobuzzConstants.CAM_WINDOW_S,
                                BiobuzzRelocalizer.sideFromBumper(assistSelection));
                    }
                    // Keep correcting while the driver aims, so the position is right before the shot
                    if (BiobuzzConstants.CAM_RELOCALIZE_WHILE_AIMING && assistSelection != 0) {
                        relocalizer.keepCorrecting(BiobuzzRelocalizer.sideFromBumper(assistSelection));
                    }
                    // Gamepad 1 A: force a correction from the hive (Start+A, which assigns the
                    // gamepad, does not count)
                    if (gamepad1.a && !prevForceButton && !gamepad1.start) {
                        relocalizer.requestForced(BiobuzzRelocalizer.sideFromBumper(assistSelection));
                    }
                    relocalizer.update();
                    if (relocalizer.consumeForcedSuccess()) {
                        gamepad1.rumbleBlips(3);
                    }
                }
                prevGateOpen = gateOpen;
                prevForceButton = gamepad1.a;

                // The camera aim needs the recent headings
                if (spotAim != null) {
                    spotAim.track();
                }
            }


            // Hold one bumper to aim at its hive. Release it to return to the sticks.
            if (spotAim != null) {
                boolean wantLeft = gamepad1.left_bumper && !gamepad1.right_bumper;
                boolean wantRight = gamepad1.right_bumper && !gamepad1.left_bumper;
                int wanted = wantLeft ? 1 : (wantRight ? 2 : 0);

                if (wanted != assistSelection) {
                    assistSelection = wanted;
                    if (wanted == 1) {
                        spotAim.startAimOnly(BiobuzzConstants.GOAL_LEFT_X, BiobuzzConstants.GOAL_LEFT_Y);
                    } else if (wanted == 2) {
                        spotAim.startAimOnly(BiobuzzConstants.GOAL_RIGHT_X, BiobuzzConstants.GOAL_RIGHT_Y);
                    } else {
                        spotAim.stop();
                    }
                }
                if (wanted != 0) {
                    spotAim.update();
                }

                // Two short blips confirm camera lock. One longer buzz confirms odometry aim.
                boolean locked = spotAim.isLocked();
                boolean cameraLocked = spotAim.isCameraLocked();
                if (cameraLocked && !prevCameraLocked) {
                    gamepad1.rumbleBlips(2);
                } else if (locked && !prevAimLocked && !cameraLocked) {
                    gamepad1.rumble(0.6, 0.6, 300);
                }
                prevAimLocked = locked;
                prevCameraLocked = cameraLocked;
            }

            // --- Arcade Drive Power Calculation ---

            // Full power mode: hold Gamepad 1 left trigger. Full forward stick becomes 100% power
            // on all drive motors; turning stays at its normal 40%.
            boolean fullPower = gamepad1.left_trigger > 0.1;

            if (assistSelection != 0) {
                // The bumper assist drives; the sticks are ignored. Restart the stick ramp
                // from zero so control returns smoothly when the bumper is released.
                robot.setDrivePower(
                        spotAim.leftPower,
                        spotAim.leftPower,
                        spotAim.rightPower,
                        spotAim.rightPower
                );
                rampedDrive = 0.0;
                rampedTurn = 0.0;
                rampTimer.reset();
                straightHolding = false;
            } else {
                // Left stick Y controls forward/backward
                double drive = -gamepad1.left_stick_y;

                // Right stick X controls turning
                double turn = gamepad1.right_stick_x;

                // Reverse driving direction if enabled
                if (isReversed) {
                    drive *= -1;
                }

                boolean turning = Math.abs(turn) >= BiobuzzConstants.STRAIGHT_ASSIST_DEADBAND;
                boolean wantStraight = !turning && Math.abs(drive) > 0.1;

                // Lower the top speed, and the top turn rate even more
                // Full power mode lifts drive to 100%; turning stays at its normal 40% either way
                if (!fullPower) {
                    drive *= BiobuzzConstants.TELEOP_DRIVE_SCALE;
                }
                turn *= BiobuzzConstants.TELEOP_TURN_SCALE;

                // Keep the drive ramp and smooth applied turns. Cut steering power when the
                // stick centers so a stationary pivot goes straight to motor BRAKE.
                double dt = rampTimer.seconds();
                rampTimer.reset();
                double maxDriveStep = dt / BiobuzzConstants.DRIVE_RAMP_TIME_SEC;
                double maxTurnStep = dt / BiobuzzConstants.TURN_RAMP_TIME_SEC;

                rampedDrive = BiobuzzConstants.slew(rampedDrive, drive, maxDriveStep);
                rampedTurn = turning ? BiobuzzConstants.slew(rampedTurn, turn, maxTurnStep) : 0.0;
                drive = rampedDrive;
                turn = rampedTurn;

                // Pinpoint assist: damp the released turn, then hold the heading reached.
                // Positive turn rate is clockwise, so braking applies a negative turn.
                if (pose != null && wantStraight) {
                    double heading = pose.getHeading();
                    if (!straightHolding) {
                        double turnRate = pose.getTurnRateDegPerSec();
                        if (Math.abs(turnRate) < BiobuzzConstants.STRAIGHT_ASSIST_SETTLE_DPS) {
                            straightHeading = heading;
                            straightHolding = true;
                        } else {
                            double brakeTurn = -BiobuzzConstants.STRAIGHT_ASSIST_BRAKE_KD * turnRate;
                            turn += Math.max(-BiobuzzConstants.STRAIGHT_ASSIST_MAX,
                                    Math.min(BiobuzzConstants.STRAIGHT_ASSIST_MAX, brakeTurn));
                        }
                    }
                    if (straightHolding) {
                        double error = BiobuzzAutoDrive.normalizeDegrees(straightHeading - heading);
                        turn += Math.max(-BiobuzzConstants.STRAIGHT_ASSIST_MAX,
                                Math.min(BiobuzzConstants.STRAIGHT_ASSIST_MAX,
                                        BiobuzzConstants.STRAIGHT_ASSIST_KP * error));
                    }
                } else {
                    straightHolding = false;
                }

                // Combine forward movement and turning
                double leftPower = (drive + turn);
                double rightPower = (drive - turn);

                // Normalize powers if either side exceeds 1.0
                double max = Math.max(
                        Math.abs(leftPower),
                        Math.abs(rightPower)
                );

                if (max > 1.0) {
                    leftPower /= max;
                    rightPower /= max;
                }

                // Send power to the drivetrain motors
                robot.setDrivePower(
                        leftPower,
                        leftPower,
                        rightPower,
                        rightPower
                );
            }


            // --- Intake Control (Gamepad 2) ---

            if (gamepad2.left_bumper) {
                robot.intakeMotor.setPower(1.0);
            } else if (gamepad2.right_bumper) {
                robot.intakeMotor.setPower(-1.0);
            } else {
                robot.intakeMotor.setPower(0.0);
            }


            // --- Shooter Control ---

            if (gamepad1.dpad_up) {
                targetPreset = BiobuzzConstants.ShooterPreset.CLOSE;
            } else if (gamepad1.dpad_down) {
                targetPreset = BiobuzzConstants.ShooterPreset.STOP;
            }

            double presetRpm = BiobuzzConstants.getTargetRpm(targetPreset);
            boolean shooterOn = presetRpm > 0;
            if (vision != null && shooterOn != shooterWasOn) {
                vision.setArcadePixelTracking(shooterOn);
            }
            shooterWasOn = shooterOn;
            boolean holdingVolleyRpm = shooterOn && shooterGateOpen && shooterTargetRpm > 0;
            if (!holdingVolleyRpm) {
                shooterTargetRpm = shooterOn ? cameraShooterRpm(presetRpm) : 0;
            }

            // --- Gate Servo Control (Gamepad 1 Right Trigger) ---

            // Auto fire: while a bumper is held, shoot by itself once the camera has aimed and the
            // shooter is at speed
            boolean autoFiring = autoFire.update(
                    assistSelection,
                    spotAim != null && spotAim.isCameraAimed(),
                    robot.isShooterAtSpeed(shooterTargetRpm,
                            BiobuzzConstants.SHOOTER_RPM_TOLERANCE));

            // Open the gate while the trigger exceeds the threshold, or while auto fire is shooting
            boolean gateOpenNow = autoFiring
                    || gamepad1.right_trigger > BiobuzzConstants.GATE_TRIGGER_THRESHOLD;
            robot.setGate(gateOpenNow);
            shooterGateOpen = gateOpenNow;
            robot.setShooterWheelRpm(shooterTargetRpm);

            // Apply voltage compensation to shooter PIDF
            robot.applyShooterPIDFWithVoltageComp();


            // --- Telemetry ---

            // First lines: the alliance, whether the camera is working, and which tags it sees
            telemetry.addData("ALLIANCE", "%s  (Gamepad 2 A switches)", BiobuzzAlliance.name());
            BiobuzzVision.addStatusTelemetry(telemetry, vision, cameraError);

            telemetry.addData("Drive Mode", "Arcade");
            telemetry.addData(
                    "Orientation",
                    isReversed ? "REVERSED" : "NORMAL"
            );
            telemetry.addData(
                    "Full Power",
                    fullPower ? "ON" : "OFF"
            );

            telemetry.addData(
                    "Intake Status",
                    robot.intakeMotor.getPower() != 0
                            ? (robot.intakeMotor.getPower() > 0
                            ? "FORWARD" : "REVERSE")
                            : "STOPPED"
            );

            telemetry.addData("Gate", gateOpenNow ? "OPEN" : "CLOSED");
            telemetry.addData("Auto Fire", autoFire.getStatus());

            if (pose != null) {
                pose.addPoseTelemetry();
                if (relocalizer != null) {
                    relocalizer.addTelemetry(telemetry);
                }
                spotAim.addTelemetry(telemetry);
            } else {
                telemetry.addData("Pose", "Pinpoint not available");
            }

            if (imu != null) {
                telemetry.addData("IMU Heading (deg)", "%.1f", getImuHeading());
                telemetry.addData("Straight Assist", straightHolding ? "HOLDING" : "off");
            } else {
                telemetry.addData("Straight Assist", "IMU not available");
            }

            telemetry.addData("Shooter Preset", targetPreset);
            if (shooterOn) {
                String rpmSource = shooterTagId < 0 ? "Preset (no usable tag)"
                        : String.format(java.util.Locale.US, "Tag %d at %.1f px", shooterTagId, shooterTagSizePx);
                telemetry.addData("Shooter RPM source", "%s%s", rpmSource, gateOpenNow ? " | held for volley" : "");
            }

            telemetry.addData(
                    "Shooter RPM",
                    "Target: %.0f, Actual: %.0f",
                    shooterTargetRpm,
                    robot.getShooterWheelRpm()
            );

            telemetry.addData(
                    "Shooter Ready",
                    robot.isShooterAtSpeed(
                            shooterTargetRpm,
                            BiobuzzConstants.SHOOTER_RPM_TOLERANCE
                    ) ? "READY" : "WAITING"
            );

            telemetry.update();
        }

        if (vision != null) {
            vision.close();
        }
    }

    private double cameraShooterRpm(double presetRpm) {
        shooterTagId = -1;
        shooterTagSizePx = 0;
        if (vision == null) return presetRpm;

        // BIOBUZZ HIVE IDs are 30–37 for red and 38–45 for blue.
        int firstTagId = BiobuzzAlliance.isRed() ? 30 : 38;
        for (AprilTagSingleDetection tag : vision.pixelTags()) {
            if (tag.id < firstTagId || tag.id >= firstTagId + 8) continue;
            double sizePx = BiobuzzVision.tagSizePx(tag);
            if (Double.isFinite(sizePx) && sizePx > shooterTagSizePx) {
                shooterTagId = tag.id;
                shooterTagSizePx = sizePx;
            }
        }
        if (shooterTagId < 0) return presetRpm;
        // Round to 5 RPM so small changes in the measured corners do not change every command.
        return 5.0 * Math.round(BiobuzzShooterRpm.rpmForTagSize(shooterTagSizePx) / 5.0);
    }

    /** IMU yaw in degrees, counterclockwise positive (0 right after the IMU was reset). */
    private double getImuYaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** Field heading from the IMU: 0 faces +Y and it increases turning right, so 90 faces +X. */
    private double getImuHeading() {
        return BiobuzzAutoDrive.normalizeDegrees(-getImuYaw() + imuHeadingOffset);
    }
}
