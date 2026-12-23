package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPod;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.swerve.PositionServoPod;
import org.firstinspires.ftc.teamcode.pedro.swerve.TeamSwerve;

public class Constants {

    // ================= Swerve pods =================
    // Hardware names, same as Robot.java
    public static final String FL_MOTOR = "frontLeft",  FL_SERVO = "frontLeftServo",  FL_ENCODER = "frontLeftEncoder";
    public static final String FR_MOTOR = "frontRight", FR_SERVO = "frontRightServo", FR_ENCODER = "frontRightEncoder";
    public static final String BL_MOTOR = "backLeft",   BL_SERVO = "backLeftServo",   BL_ENCODER = "backLeftEncoder";
    public static final String BR_MOTOR = "backRight",  BR_SERVO = "backRightServo",  BR_ENCODER = "backRightEncoder";

    // Distance from robot center to each pod, in inches. Wheel centers are 200mm x 200mm apart (L and W in Robot.java)
    public static final double POD_FORWARD = 3.94;
    public static final double POD_RIGHT = 3.94;
    // Pedro's swerve math works out to +x = forward, +y = RIGHT for pod offsets, so this should stay 1.
    // If the turn test makes an X instead of a circle, the steering turns the wrong way: fix
    // SERVO_POSITION_SIGN (or STEER_DIRECTION / ENCODER_REVERSED for continuous rotation) instead.
    // Flipping this hides the problem for turning but leaves strafing mirrored
    public static final double POD_Y_SIGN = 1;

    // Steering controller. Error is in RADIANS (90 degrees = 1.57)
    // kS = smallest power that makes the servo move. Only applied outside Pedro's 2 degree deadband
    public static double STEER_KP = 0.8;
    public static double STEER_KD = 0.02;
    public static double STEER_KS = 0.05;

    // From SwerveCalibration. Hold A to spin the pods and read the min/max voltage
    public static double ENCODER_MIN_VOLTS = 0.0;
    public static double ENCODER_MAX_VOLTS = 3.3;
    // false if the raw angle goes UP when you turn a wheel clockwise (looking down from above)
    // Check in PositionSwerveCalibration: "cmd" and "enc" must match. If enc is the mirror of cmd
    // (cmd 45, enc -45), flip this and redo the offsets. A mirrored encoder cuts drive power to zero when turning
    public static boolean ENCODER_REVERSED = false;

    // Raw angle in radians when each wheel points straight forward. SwerveCalibration shows the value to copy.
    // These depend on ENCODER_REVERSED: flipping it moves every offset by PI (these were 5.0589, 0.1260,
    // 0.4379, 0.3732 with ENCODER_REVERSED = true)
    public static double FL_OFFSET_RAD = 1.9173;
    public static double FR_OFFSET_RAD = 3.2676;
    public static double BL_OFFSET_RAD = 3.5795;
    public static double BR_OFFSET_RAD = 3.5148;

    // Drive motor directions, copied from Robot.java. Flip one if that wheel spins backwards in the forward test
    public static Direction FL_DRIVE = Direction.REVERSE;
    public static Direction FR_DRIVE = Direction.FORWARD;
    public static Direction BL_DRIVE = Direction.FORWARD;
    public static Direction BR_DRIVE = Direction.REVERSE;

    // Flip if a wheel spins away from its target or never settles (positive power must make the raw angle go up)
    public static Direction STEER_DIRECTION = Direction.FORWARD;

    public static SwerveConfig swerveConfig = new SwerveConfig(c -> {
        c.voltageCompensation.set(true);
        // X_LOCK is broken in Pedro 3.0.2, so wheels just stay where they are when idle.
        // TeamSwerve.setXLock() does the X instead
        c.zeroPowerBehavior.set(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);
    });

    private static CoaxialPodConfig pod(String name, String motor, String servo, String encoder,
                                        Direction driveDirection, double forward, double right, double offsetRad) {
        return new CoaxialPodConfig(c -> {
            c.name.set(name);
            c.motorName.set(motor);
            c.servoName.set(servo);
            c.servoEncoderName.set(encoder);
            c.driveDirection.set(driveDirection);
            c.servoDirection.set(STEER_DIRECTION);
            c.podOffset.set(Vector2D.cartesian(forward, right * POD_Y_SIGN));
            c.angleOffsetRad.set(offsetRad);
            c.encoderReversed.set(ENCODER_REVERSED);
            c.analogMinVoltage.set(ENCODER_MIN_VOLTS);
            c.analogMaxVoltage.set(ENCODER_MAX_VOLTS);
            // A new controller per pod, since PID keeps state between loops
            c.turnController.set(Controller.pid(STEER_KP, 0, STEER_KD)
                    .plus(Controller.staticTargetFeedforward(STEER_KS)));
            // Pedro's default of 0.05 is too coarse for small steering corrections
            c.servoCachingThreshold.set(0.01);
        });
    }

    /** The four pods in order FL, FR, BL, BR, for whichever servo mode is selected. */
    public static SwervePod[] pods(HardwareMap hw) {
        return USE_POSITION_SERVOS ? positionPods(hw) : coaxialPods(hw);
    }

    /** Continuous rotation pods. Steering ports must be "Continuous Rotation Servo" in the config. */
    public static CoaxialPod[] coaxialPods(HardwareMap hw) {
        return new CoaxialPod[] {
                new CoaxialPod(hw, pod("frontLeft",  FL_MOTOR, FL_SERVO, FL_ENCODER, FL_DRIVE,  POD_FORWARD, -POD_RIGHT, FL_OFFSET_RAD)),
                new CoaxialPod(hw, pod("frontRight", FR_MOTOR, FR_SERVO, FR_ENCODER, FR_DRIVE,  POD_FORWARD,  POD_RIGHT, FR_OFFSET_RAD)),
                new CoaxialPod(hw, pod("backLeft",   BL_MOTOR, BL_SERVO, BL_ENCODER, BL_DRIVE, -POD_FORWARD, -POD_RIGHT, BL_OFFSET_RAD)),
                new CoaxialPod(hw, pod("backRight",  BR_MOTOR, BR_SERVO, BR_ENCODER, BR_DRIVE, -POD_FORWARD,  POD_RIGHT, BR_OFFSET_RAD)),
        };
    }

    // Caps every drive motor's power (0 to 1), in teleop, calibration and auto. Steering isn't affected.
    // Lower it to go easy on the gears while testing. Set to 1 for competition and before running the
    // Pedro tuners, or they'll measure a slower robot than you really have
    public static double MAX_DRIVE_POWER = 1.0;

    /** Swerve built from pods you already made. Use this when you also need the pods (calibration). */
    public static TeamSwerve swerve(HardwareMap hw, SwervePod[] pods) {
        TeamSwerve swerve = new TeamSwerve(hw, swerveConfig, pods);
        swerve.setMaxDrivePower(MAX_DRIVE_POWER);
        return swerve;
    }

    // ================= TEMPORARY: Axons in position (servo) mode =================
    // Until the Axons are programmed to continuous rotation. Steering ports must be "Servo" in the config.
    // Set to false (and change the ports back to "Continuous Rotation Servo") once they're programmed
    public static final boolean USE_POSITION_SERVOS = true;

    // From PositionSwerveCalibration
    public static double SERVO_RANGE_DEG = 300;   // wheel degrees from servo position 0 to 1
    // +1 if raising the position turns the wheel counterclockwise (looking down), -1 if clockwise.
    // Wrong sign = left and right mirrored: strafing goes the wrong way and the turn test makes an X
    public static double SERVO_POSITION_SIGN = -1;
    public static double FL_FORWARD_POSITION = 0.279; // servo position that points each wheel straight forward
    public static double FR_FORWARD_POSITION = 0.532;
    public static double BL_FORWARD_POSITION = 0.585;
    public static double BR_FORWARD_POSITION = 0.574;
    // Set false if the robot drives slowly because the encoder angles don't match where the wheels point
    public static boolean POSITION_PODS_USE_ENCODER = true;

    private static PositionServoPod positionPod(HardwareMap hw, String name, String motor, String servo, String encoder,
                                                Direction driveDirection, double forward, double right,
                                                double forwardPosition, double encoderOffsetRad) {
        PositionServoPod.Config c = new PositionServoPod.Config();
        c.name = name;
        c.motorName = motor;
        c.servoName = servo;
        c.encoderName = encoder;
        c.driveDirection = driveDirection;
        c.offset = Vector2D.cartesian(forward, right * POD_Y_SIGN);
        c.forwardPosition = forwardPosition;
        c.rangeDeg = SERVO_RANGE_DEG;
        c.positionSign = SERVO_POSITION_SIGN;
        c.useEncoder = POSITION_PODS_USE_ENCODER;
        // Same encoder settings as the continuous rotation pods
        c.encoderOffsetRad = encoderOffsetRad;
        c.encoderReversed = ENCODER_REVERSED;
        c.encoderMinVolts = ENCODER_MIN_VOLTS;
        c.encoderMaxVolts = ENCODER_MAX_VOLTS;
        return new PositionServoPod(hw, c);
    }

    public static PositionServoPod[] positionPods(HardwareMap hw) {
        return new PositionServoPod[] {
                positionPod(hw, "frontLeft",  FL_MOTOR, FL_SERVO, FL_ENCODER, FL_DRIVE,  POD_FORWARD, -POD_RIGHT, FL_FORWARD_POSITION, FL_OFFSET_RAD),
                positionPod(hw, "frontRight", FR_MOTOR, FR_SERVO, FR_ENCODER, FR_DRIVE,  POD_FORWARD,  POD_RIGHT, FR_FORWARD_POSITION, FR_OFFSET_RAD),
                positionPod(hw, "backLeft",   BL_MOTOR, BL_SERVO, BL_ENCODER, BL_DRIVE, -POD_FORWARD, -POD_RIGHT, BL_FORWARD_POSITION, BL_OFFSET_RAD),
                positionPod(hw, "backRight",  BR_MOTOR, BR_SERVO, BR_ENCODER, BR_DRIVE, -POD_FORWARD,  POD_RIGHT, BR_FORWARD_POSITION, BR_OFFSET_RAD),
        };
    }

    public static TeamSwerve swerve(HardwareMap hw) {
        return swerve(hw, pods(hw));
    }

    // ================= Odometry and path following =================
    // Flip to true once both pods are installed and the Two Wheel and Foresight tuners have been run
    public static final boolean HAS_ODOMETRY = false;

    // Control Hub mounting, used by both the teleop IMU and the localizer so they always agree
    public static final LogoFacingDirection HUB_LOGO = LogoFacingDirection.LEFT;
    public static final UsbFacingDirection HUB_USB = UsbFacingDirection.UP;
    public static final String IMU_NAME = "imu";

    // Two goBILDA 4-bar pods, plugged into the ENCODER ports of the front drive motors.
    // Pods are read through the motor names. The drive motors never use their own encoders,
    // and the motor's direction setting doesn't affect the pod reading (Pedro's Encoder undoes it)
    public static final String FORWARD_POD = FL_MOTOR; // measures forward/backward motion
    public static final String STRAFE_POD = FR_MOTOR;  // measures left/right motion

    // Copy these from the Two Wheel tuner's output. Until then they're placeholders
    public static double FORWARD_TICKS_TO_INCHES = 0.0019722003548789772; //1 / 505.316944406; // goBILDA 4-bar pod: 2000 ticks per rev, 32mm wheel
    public static double STRAFE_TICKS_TO_INCHES = 0.0019629713723787554; // 1 / 509.43177983700616;
    public static double FORWARD_POD_DIRECTION = Encoder.FORWARD; // Encoder.FORWARD or Encoder.REVERSE
    public static double STRAFE_POD_DIRECTION = Encoder.FORWARD;
    public static double FORWARD_POD_OFFSET = 1.0698589779929748; // xPodOffset from the tuner, inches
    public static double STRAFE_POD_OFFSET = 0.5307333433460371;  // yPodOffset from the tuner, inches

    public static TwoWheelConfig localizerConfig() {
        return new TwoWheelConfig(c -> {
            c.xPodName.set(FORWARD_POD);
            c.yPodName.set(STRAFE_POD);
            c.imuName.set(IMU_NAME);
            c.xPodOffset.set(FORWARD_POD_OFFSET);
            c.yPodOffset.set(STRAFE_POD_OFFSET);
            c.forwardTicksToInches.set(FORWARD_TICKS_TO_INCHES);
            c.strafeTicksToInches.set(STRAFE_TICKS_TO_INCHES);
            c.xPodDirection.set(FORWARD_POD_DIRECTION);
            c.yPodDirection.set(STRAFE_POD_DIRECTION);
            c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        });
    }

    public static Localizer localizer(HardwareMap hw) {
        return new TwoWheelLocalizer(hw, localizerConfig());
    }

    /**
     * Replace the throw with the ForesightConfig the Foresight tuner prints, e.g.
     *   return new ForesightConfig(c -> { c.forwardTranslational.set(...); ... });
     * Foresight reads its tuned values when it is created, so it can't be built before tuning.
     */
    public static ForesightConfig foresightConfig() {
        throw new IllegalStateException("Run the Foresight tuner and paste its config into Constants.foresightConfig()");
    }

    public static Algorithm algorithm() {
        return new Foresight(foresightConfig());
    }

    /** Follower with its own swerve. Used by the Pedro tuners and tests. */
    public static Follower create(HardwareMap hw) {
        return new Follower(localizer(hw), swerve(hw), algorithm());
    }
}
