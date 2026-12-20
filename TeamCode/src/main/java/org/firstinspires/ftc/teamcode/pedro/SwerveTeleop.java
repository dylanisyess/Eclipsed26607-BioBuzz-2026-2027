package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name="Swerve Teleop", group="Pedro")
public class SwerveTeleop extends LinearOpMode {

    private final SwerveRobot Robot = new SwerveRobot();
    private final ElapsedTime loopTimer = new ElapsedTime();

    enum driveState {
        driving,
        xLock
    }

    driveState driverState = driveState.driving;
    double intakePower = 0;

    public void runOpMode() {
        Robot.init(hardwareMap);

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Heading from", Constants.HAS_ODOMETRY ? "Odometry pods + IMU" : "IMU");
        if (Constants.MAX_DRIVE_POWER < 1) {
            telemetry.addData("WARNING", "drive power limited to %.0f%% (Constants.MAX_DRIVE_POWER)", Constants.MAX_DRIVE_POWER * 100);
        }
        telemetry.update();
        waitForStart();

        loopTimer.reset();

        while (opModeIsActive()) {
            Robot.update();

            // back: reset field-centric heading (point the robot away from you first)
            if (gamepad1.back) {
                Robot.resetHeading();
            }

            // hold left trigger: X-lock for defense / shooting
            driverState = gamepad1.left_trigger > 0.5 ? driveState.xLock : driveState.driving;

            // hold right bumper: slow mode
            double speed = gamepad1.right_bumper ? 0.4 : 1.0;

            switch (driverState) {
                case driving:
                    Robot.setXLock(false);
                    break;
                case xLock:
                    Robot.setXLock(true);
                    break;
            }

            // Pedro: +forward, +left, +counterclockwise. Sticks read +x to the right and +y down, so all three flip
            Robot.drive(
                    -gamepad1.left_stick_y * speed,
                    -gamepad1.left_stick_x * speed,
                    -gamepad1.right_stick_x * speed);

            // dpad up: shoot (back off, spin up, feed). dpad down: cancel
            if (gamepad1.dpad_up) {
                Robot.startShot();
            }
            if (gamepad1.dpad_down) {
                Robot.cancelShot();
            }

            // y: intake on, a: intake off
            if (gamepad1.y) {
                intakePower = Intake.INTAKE_POWER;
            }
            if (gamepad1.a) {
                intakePower = 0;
            }
            Robot.setIntakePower(intakePower);

            Robot.updateShooter();

            telemetry.addData("Drive", driverState);
            if (Constants.MAX_DRIVE_POWER < 1) {
                telemetry.addData("Drive power limit", "%.0f%%", Constants.MAX_DRIVE_POWER * 100);
            }
            telemetry.addData("Shot", Robot.getShotState());
            telemetry.addData("Shooter velocity", "%.0f / %.0f ticks/s", Robot.shooter.getVelocity(), Shooter.TARGET_VELOCITY);
            telemetry.addData("Heading", "%.1f deg", Math.toDegrees(Robot.getHeading()));
            telemetry.addData("Loop", "%.1f ms", loopTimer.milliseconds());
            loopTimer.reset();
            telemetry.update();
        }
    }
}
