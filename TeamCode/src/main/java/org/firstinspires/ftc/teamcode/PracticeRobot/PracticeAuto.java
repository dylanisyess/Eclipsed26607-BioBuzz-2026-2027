package org.firstinspires.ftc.teamcode.PracticeRobot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.C270;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

@Autonomous(name="PracticeAuto", group="Linear OpMode")

public class PracticeAuto extends LinearOpMode {
    private final PracticeRobot Robot = new PracticeRobot();
    private final C270 C270 = new C270();
    private static final String ALLIANCE = "RED"; // "RED" or "BLUE"
    private static final double ALIGN_TIMEOUT = 3; // seconds
    private static final double ALIGN_SETTLE = 0.3; // seconds
    double timer;

    double vx, vy, omega;

    public void runOpMode() {
        Robot.init(hardwareMap);
        C270.init(hardwareMap, telemetry);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        Robot.startAuto(PracticeRobot.START_FACING_DRIVER);

        sleep(500);

        Robot.driveDistance(this, 6);
        Robot.intakeServo.setPower(1);

        sleep(200);

        alignWithCamera();

        sleep(100);
        Robot.intakeServo.setPower(0);
        sleep(100);
        Robot.driveDistance(this, 7);
        sleep(100);
        Robot.intake.setPower(1);
        sleep(500);
        Robot.intake.setPower(0);
        sleep(100);
        shoot();

        sleep(300);

        Robot.turnToHeading(this, 35);

        sleep(200);

        Robot.driveDistance(this, 160);

        sleep(300);

        Robot.turnToHeading(this, 0);

        sleep(300);

        Robot.driveDistance(this, 110);

        C270.stop();
    }

    // Drives until the camera reads ALIGN_DISTANCE. If the target isn't seen, waits for it
    // until the timeout, then carries on from wherever the encoders put the robot
    private void alignWithCamera() {
        ElapsedTime timeout = new ElapsedTime();
        ElapsedTime settled = new ElapsedTime();

        while (opModeIsActive() && timeout.seconds() < ALIGN_TIMEOUT && settled.seconds() < ALIGN_SETTLE) {
            C270.update();
            AprilTagClusterDetection target = C270.getScorableCluster(ALLIANCE);

            if (target == null) {
                settled.reset();
                Robot.left.setPower(0);
                Robot.right.setPower(0);
                telemetry.addData("Align", "target not found");
            } else {
                double distance = C270.getForwardDistance(target);
                if (!Robot.alignToDistance(distance)) {
                    settled.reset();
                }
                telemetry.addData("Align", "%.1f / %.1f cm", distance, PracticeRobot.ALIGN_DISTANCE);
            }
            telemetry.update();
        }

        Robot.left.setPower(0);
        Robot.right.setPower(0);
    }

    // Same steps and timings as the PracticeTeleop shooter states. Change both together
    private void shoot() {
        // shooter: spin up with the servo down
        Robot.shooterServo.setPosition(0.15);
        Robot.shooter.setVelocity(PracticeShooter.TARGET_VELOCITY);
        sleep(3000);

        // pre: raise the servo. The hub keeps holding the shooter velocity
        Robot.shooterServo.setPosition(0.92);
        sleep(500);

        // intake: feed
        Robot.intake.setPower(0.3);
        sleep(4000);

        // idle: everything off, servo back down
        Robot.intake.setPower(0);
        Robot.shooter.setPower(0);
        Robot.shooterServo.setPosition(0.15);
    }
}
