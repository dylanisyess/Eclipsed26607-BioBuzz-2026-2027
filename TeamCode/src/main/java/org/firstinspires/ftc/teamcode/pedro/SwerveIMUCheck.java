package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * Checks that Constants.HUB_LOGO and HUB_USB match how the Control Hub is mounted.
 * Nothing moves, so it's safe to run on the floor or the bench. With the right settings:
 *   - Robot sitting flat: pitch and roll both near 0
 *   - Turn the robot 90 degrees counterclockwise (looking down): yaw goes UP by about 90
 *   - Lift the front: pitch goes up. Lift the left side: roll goes up
 * If yaw barely changes when you turn it, or goes down, the settings are wrong.
 */
@TeleOp(name = "Swerve IMU Check", group = "Pedro")
public class SwerveIMUCheck extends LinearOpMode {

    @Override
    public void runOpMode() {
        IMU imu = hardwareMap.get(IMU.class, Constants.IMU_NAME);
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(Constants.HUB_LOGO, Constants.HUB_USB)));
        imu.resetYaw();

        while (opModeInInit() || opModeIsActive()) {
            if (gamepad1.y) {
                imu.resetYaw();
            }

            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            telemetry.addData("Settings", "logo %s, USB %s", Constants.HUB_LOGO, Constants.HUB_USB);
            telemetry.addData("Yaw", "%.1f deg", angles.getYaw(AngleUnit.DEGREES));
            telemetry.addData("Pitch", "%.1f deg", angles.getPitch(AngleUnit.DEGREES));
            telemetry.addData("Roll", "%.1f deg", angles.getRoll(AngleUnit.DEGREES));
            telemetry.addLine();
            telemetry.addLine("Flat on the floor: pitch and roll near 0");
            telemetry.addLine("Turn 90 deg counterclockwise: yaw +90");
            telemetry.addLine("Y resets yaw");
            telemetry.update();
        }
    }
}
