package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Calibrate the swerve pods with the Axons in POSITION (servo) mode
 * (Constants.USE_POSITION_SERVOS = true, steering ports set to "Servo" in the config).
 * Put the robot on a stand so the wheels are off the ground.
 *
 * Moving one servo by hand:
 *   x               select the next pod (marked with *)
 *   dpad up/down    move it 0.01
 *   dpad right/left move it 0.001
 *   back            save the current spot as the reference for measuring the servo range
 *   y               send every pod back to its FORWARD_POSITION from Constants
 *
 * Driving tests (hold):
 *   a              forward. All wheels straight and spinning forward
 *   b              strafe left. All wheels sideways
 *   right bumper   turn left. Wheels should make a circle (if they make an X, flip SERVO_POSITION_SIGN)
 *   left bumper    X-lock
 *
 * Angles on screen are degrees from straight forward, counterclockwise positive.
 * "cmd" is where the servo was told to point, "enc" is what the encoder reads. Once
 * everything is calibrated they should match within a few degrees.
 */
@TeleOp(name="PositionSwerveCalibration", group="Debug")
public class PositionSwerveCalibration extends LinearOpMode {

    private static final double TEST_POWER = 0.25;
    private static final String[] NAMES = {"FL", "FR", "BL", "BR"};

    @Override
    public void runOpMode() {
        if (!Constants.USE_POSITION_SERVOS) {
            telemetry.addLine("This is for position mode Axons.");
            telemetry.addLine("Constants.USE_POSITION_SERVOS is false, so use SwerveCalibration.");
            telemetry.update();
            waitForStart();
            return;
        }

        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        PositionServoPod[] pods = Constants.positionPods(hardwareMap);
        TeamSwerve swerve = Constants.swerve(hardwareMap, pods);

        double[] forwardPositions = {
                Constants.FL_FORWARD_POSITION, Constants.FR_FORWARD_POSITION,
                Constants.BL_FORWARD_POSITION, Constants.BR_FORWARD_POSITION};
        double[] manualPositions = forwardPositions.clone();

        int selected = 0;
        double referencePosition = Double.NaN;
        double referenceRaw = 0;
        boolean lastX = false, lastUp = false, lastDown = false, lastRight = false, lastLeft = false;
        boolean lastY = false, lastBack = false;

        telemetry.addLine("Robot on a stand, wheels off the ground!");
        telemetry.addLine("Wheels move to the FORWARD_POSITIONs from Constants when you press start.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            // Button presses (only on the press, not while held)
            if (gamepad1.x && !lastX) {
                selected = (selected + 1) % pods.length;
                referencePosition = Double.NaN;
            }
            if (gamepad1.dpad_up && !lastUp) manualPositions[selected] += 0.01;
            if (gamepad1.dpad_down && !lastDown) manualPositions[selected] -= 0.01;
            if (gamepad1.dpad_right && !lastRight) manualPositions[selected] += 0.001;
            if (gamepad1.dpad_left && !lastLeft) manualPositions[selected] -= 0.001;
            manualPositions[selected] = Math.max(0, Math.min(1, manualPositions[selected]));
            if (gamepad1.y && !lastY) {
                manualPositions = forwardPositions.clone();
            }
            if (gamepad1.back && !lastBack) {
                referencePosition = manualPositions[selected];
                referenceRaw = pods[selected].getRawEncoderAngleRad();
            }
            lastX = gamepad1.x;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastRight = gamepad1.dpad_right;
            lastLeft = gamepad1.dpad_left;
            lastY = gamepad1.y;
            lastBack = gamepad1.back;

            swerve.setXLock(gamepad1.left_bumper);

            String mode;
            if (gamepad1.left_bumper) {
                mode = "X-lock";
                swerve.drive(DrivePowers.zero(), true);
            } else if (gamepad1.a) {
                mode = "forward";
                swerve.drive(new DrivePowers(TEST_POWER, 0, 0), true);
            } else if (gamepad1.b) {
                mode = "strafe left";
                swerve.drive(new DrivePowers(0, TEST_POWER, 0), true);
            } else if (gamepad1.right_bumper) {
                mode = "turn left";
                swerve.drive(new DrivePowers(0, 0, TEST_POWER), true);
            } else {
                mode = "manual";
                swerve.stop(false);
                for (int i = 0; i < pods.length; i++) {
                    pods[i].setServoPosition(manualPositions[i]);
                }
            }

            telemetry.addData("Mode", mode);
            for (int i = 0; i < pods.length; i++) {
                PositionServoPod pod = pods[i];
                double raw = pod.getRawEncoderAngleRad();
                // Same formula as SwerveCalibration, so the offsets carry over to continuous rotation
                double suggestedOffset = Constants.ENCODER_REVERSED ? Angle.normalize(raw - Math.PI) : raw;

                telemetry.addLine(String.format("%s%s pos %.3f   cmd %6.1f   enc %6.1f   raw %6.1f",
                        i == selected ? "*" : " ", NAMES[i], pod.getCommandedPosition(),
                        fromForwardDeg(pod.getCommandedWheelAngleRad()),
                        fromForwardDeg(pod.getEncoderWheelAngleRad()),
                        Math.toDegrees(raw)));
                telemetry.addLine(String.format("      encoder offset if pointing forward now: %.4f", suggestedOffset));
            }

            if (!Double.isNaN(referencePosition)) {
                double positionChange = manualPositions[selected] - referencePosition;
                if (Math.abs(positionChange) >= 0.1) {
                    double angleChange = Math.toDegrees(Angle.normalizeSigned(
                            pods[selected].getRawEncoderAngleRad() - referenceRaw));
                    telemetry.addData("Servo range estimate", "%.0f deg (SERVO_RANGE_DEG)",
                            Math.abs(angleChange / positionChange));
                } else {
                    telemetry.addData("Servo range estimate", "move at least 0.1 from the reference");
                }
            }
            telemetry.update();
        }
    }

    /** Pedro's wheel frame (forward = 90) to degrees from forward, counterclockwise positive. */
    private static double fromForwardDeg(double wheelAngleRad) {
        return Math.toDegrees(Angle.normalizeSigned(wheelAngleRad - Math.PI / 2));
    }
}
