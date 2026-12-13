package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.CoaxialPod;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Calibrate the swerve pods with the Axons in CONTINUOUS ROTATION mode
 * (Constants.USE_POSITION_SERVOS = false). For position mode use PositionSwerveCalibration.
 * Put the robot on a stand so the wheels are off the ground.
 *
 * Nothing pressed: steering is off, turn wheels by hand
 *   - turn one clockwise (from above). If its raw angle goes up, ENCODER_REVERSED = false
 *   - point every wheel straight forward (bevel gears all on the same side) and copy each
 *     "offset" value into Constants
 * A (hold):     spin all steering servos slowly. Read min/max volts after a few turns.
 *               The raw angle should go UP. If it goes down, flip STEER_DIRECTION
 * B (hold):     steer all wheels to forward. Checks the offsets
 * dpad up:      drive forward slowly. All wheels straight and spinning forward
 * dpad left:    strafe left slowly. All wheels sideways
 * dpad right:   turn left slowly. Wheels should make a circle (if they make an X, flip POD_Y_SIGN)
 * dpad down:    X-lock
 */
@TeleOp(name="SwerveCalibration", group="Debug")
public class SwerveCalibration extends LinearOpMode {

    private static final double TEST_POWER = 0.25;
    private static final double SPIN_POWER = 0.15;
    private static final String[] NAMES = {"FL", "FR", "BL", "BR"};

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        if (Constants.USE_POSITION_SERVOS) {
            telemetry.addLine("This is for continuous rotation Axons.");
            telemetry.addLine("Constants.USE_POSITION_SERVOS is true, so use PositionSwerveCalibration.");
            telemetry.update();
            waitForStart();
            return;
        }

        CoaxialPod[] pods = Constants.coaxialPods(hardwareMap);
        TeamSwerve swerve = Constants.swerve(hardwareMap, pods);

        AnalogInput[] encoders = {
                hardwareMap.get(AnalogInput.class, Constants.FL_ENCODER),
                hardwareMap.get(AnalogInput.class, Constants.FR_ENCODER),
                hardwareMap.get(AnalogInput.class, Constants.BL_ENCODER),
                hardwareMap.get(AnalogInput.class, Constants.BR_ENCODER),
        };
        double[] minVolts = {99, 99, 99, 99};
        double[] maxVolts = {0, 0, 0, 0};

        telemetry.addLine("Robot on a stand, wheels off the ground!");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            swerve.setXLock(gamepad1.dpad_down);

            String mode;
            if (gamepad1.dpad_down) {
                mode = "X-lock";
                swerve.drive(DrivePowers.zero(), true);
            } else if (gamepad1.dpad_up) {
                mode = "forward";
                swerve.drive(new DrivePowers(TEST_POWER, 0, 0), true);
            } else if (gamepad1.dpad_left) {
                mode = "strafe left";
                swerve.drive(new DrivePowers(0, TEST_POWER, 0), true);
            } else if (gamepad1.dpad_right) {
                mode = "turn left";
                swerve.drive(new DrivePowers(0, 0, TEST_POWER), true);
            } else if (gamepad1.b) {
                mode = "steer to forward";
                // Forward is PI/2 in Pedro's wheel frame (x = right, y = forward)
                for (CoaxialPod pod : pods) pod.move(Math.PI / 2, 0, false);
            } else if (gamepad1.a) {
                mode = "spin steering";
                for (CoaxialPod pod : pods) pod.setServoPower(SPIN_POWER);
            } else {
                mode = "steering off";
                swerve.stop(false);
            }

            telemetry.addData("Mode", mode);
            for (int i = 0; i < pods.length; i++) {
                double volts = encoders[i].getVoltage();
                minVolts[i] = Math.min(minVolts[i], volts);
                maxVolts[i] = Math.max(maxVolts[i], volts);

                double raw = pods[i].getRawAngleRad();
                // With ENCODER_REVERSED, Pedro's zero is the backwards direction, so forward = raw - PI
                double suggestedOffset = Constants.ENCODER_REVERSED ? Angle.normalize(raw - Math.PI) : raw;

                telemetry.addLine(String.format("%s  %.3fV (min %.3f max %.3f)", NAMES[i], volts, minVolts[i], maxVolts[i]));
                telemetry.addLine(String.format("    raw %6.1f deg   after offset %6.1f deg   offset if forward now: %.4f",
                        Math.toDegrees(raw), Math.toDegrees(Angle.normalize(pods[i].getAngleAfterOffsetRad())), suggestedOffset));
            }
            telemetry.update();
        }
    }
}
