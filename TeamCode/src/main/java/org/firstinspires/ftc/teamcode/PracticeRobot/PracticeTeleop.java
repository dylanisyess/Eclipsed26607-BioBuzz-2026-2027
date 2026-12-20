package org.firstinspires.ftc.teamcode.PracticeRobot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.C270;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

@TeleOp(name="Practiceteleop", group="Linear OpMode")

public class PracticeTeleop extends LinearOpMode {
    private static final String ALLIANCE = "RED"; // "RED" or "BLUE"

    private final PracticeRobot Robot = new PracticeRobot();
    private final C270 C270 = new C270();

    // Spin in place speed for the right stick
    private static final double TURN_SPEED = 1;

    double x, y, omega, intakePower;


    enum shooterState {
        idle,
        pre,
        shooter,
        intake
    }

    ElapsedTime time = new ElapsedTime();
    shooterState currentState = shooterState.idle;

    public void runOpMode() {
        Robot.init(hardwareMap);
        C270.init(hardwareMap, telemetry);
        telemetry.update();

        Robot.intaking = false;

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();

        // Picks up the heading from auto if one just ran. Otherwise start with the robot's front facing away from the driver
        Robot.startTeleop();
        Robot.runtime.reset();

        while (opModeIsActive()) {
            // Sticks read negative when pushed up
            x = gamepad1.left_stick_x;
            y = -gamepad1.left_stick_y;
            omega = -gamepad1.right_stick_x * TURN_SPEED;

            if (gamepad1.x) {
                Robot.intakeServo.setPower(1);
            }

            if (gamepad1.b) {
                Robot.intakeServo.setPower(0);
            }

            // Point the robot's front away from the driver and press back if field centric gets off
            if (gamepad1.back) {
                Robot.resetHeading();
            }

            C270.update();
            AprilTagClusterDetection target = C270.getScorableCluster(ALLIANCE);

            // Hold X to align. Drops back to manual driving if the target is lost
            if (gamepad1.x && target != null) {
                Robot.alignToDistance(C270.getForwardDistance(target));
            } else {
                Robot.driveFieldCentric(x, y, omega);
            }

            // 0 = robot's front away from the driver. Point it that way and press back if this is off
            telemetry.addData("Field heading", "%.1f deg", Robot.getFieldHeading());

            if (target != null) {
                C270.displayClusterTelemetry(target);
                telemetry.addData("Align target", "%.1f cm", PracticeRobot.ALIGN_DISTANCE);
            } else {
                telemetry.addData("Align target", "not found");
            }

            switch (currentState) {
                case idle:
                    Robot.shooterServo.setPosition(0.15);
                    Robot.shooter.setPower(0);
                    if (gamepad1.dpad_up) {
                        time.reset();
                        currentState = shooterState.shooter;
                    }
                    break;
                case shooter:
                    Robot.shooter.setVelocity(PracticeShooter.TARGET_VELOCITY);
//                    Robot.shooter.setPower(0.9);
                    if (time.seconds() >= 3) {
                        time.reset();
                        currentState = shooterState.pre;
                    }
                    break;
                case pre:
                    Robot.shooterServo.setPosition(0.92);
                    if (time.seconds() >= 0.5) {
                        time.reset();
                        currentState = shooterState.intake;
                    }
                    break;
                case intake:
                    Robot.intake.setPower(0.3);
                    if (time.seconds() >= 4) {
                        time.reset();
                        currentState = shooterState.idle;
                    }
                    break;
            }

            if (gamepad1.y) {
                intakePower = 1;
            }

            if (gamepad1.a) {
                intakePower = 0;
            }

            // The intake state controls the intake while it's feeding
            if (currentState != shooterState.intake) {
                Robot.intake.setPower(intakePower);
            }

            if (gamepad1.dpad_down) {
                currentState = shooterState.idle;
            }

            if (gamepad1.right_bumper) {
                intakePower = -1;
                Robot.shooter.setPower(-1);
            }

            if (gamepad1.left_bumper) {
                intakePower = 0;
                Robot.shooter.setPower(0);
            }

            telemetry.addData("Shooter velocity", "%.0f / %.0f ticks/s", Robot.shooter.getVelocity(), PracticeShooter.TARGET_VELOCITY);
            telemetry.update();
        }

        C270.stop();
    }
}