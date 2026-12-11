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
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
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
    // Pedro's swerve math works out to +x = forward, +y = RIGHT for pod offsets.
    // Check with SwerveCalibration's turn test: the wheels should make a circle.
    // If they make an X instead, flip this to -1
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
    public static boolean ENCODER_REVERSED = false;

    // Raw angle in radians when each wheel points straight forward. SwerveCalibration shows the value to copy
    public static double FL_OFFSET_RAD = 0;
    public static double FR_OFFSET_RAD = 0;
    public static double BL_OFFSET_RAD = 0;
    public static double BR_OFFSET_RAD = 0;

    // Drive motor directions, copied from Robot.java. Flip one if that wheel spins backwards in the forward test
    public static Direction FL_DRIVE = Direction.REVERSE;
    public static Direction FR_DRIVE = Direction.FORWARD;
    public static Direction BL_DRIVE = Direction.REVERSE;
    public static Direction BR_DRIVE = Direction.FORWARD;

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

    /** The four pods in order FL, FR, BL, BR. */
    public static CoaxialPod[] pods(HardwareMap hw) {
        return new CoaxialPod[] {
                new CoaxialPod(hw, pod("frontLeft",  FL_MOTOR, FL_SERVO, FL_ENCODER, FL_DRIVE,  POD_FORWARD, -POD_RIGHT, FL_OFFSET_RAD)),
                new CoaxialPod(hw, pod("frontRight", FR_MOTOR, FR_SERVO, FR_ENCODER, FR_DRIVE,  POD_FORWARD,  POD_RIGHT, FR_OFFSET_RAD)),
                new CoaxialPod(hw, pod("backLeft",   BL_MOTOR, BL_SERVO, BL_ENCODER, BL_DRIVE, -POD_FORWARD, -POD_RIGHT, BL_OFFSET_RAD)),
                new CoaxialPod(hw, pod("backRight",  BR_MOTOR, BR_SERVO, BR_ENCODER, BR_DRIVE, -POD_FORWARD,  POD_RIGHT, BR_OFFSET_RAD)),
        };
    }

    /** Swerve built from pods you already made. Use this when you also need the pods (calibration). */
    public static TeamSwerve swerve(HardwareMap hw, CoaxialPod[] pods) {
        return new TeamSwerve(hw, swerveConfig, pods);
    }

    public static TeamSwerve swerve(HardwareMap hw) {
        return swerve(hw, pods(hw));
    }

    // ================= Odometry and path following =================
    // Flip to true once the OctoQuad is installed and both the OctoQuad and Foresight tuners have been run
    public static final boolean HAS_ODOMETRY = false;

    /** Replace with the config the OctoQuad tuner prints. These are placeholders. */
    public static OctoQuadConfig localizerConfig() {
        return new OctoQuadConfig(c -> {
            c.name.set("octoquad");
            c.xPodPort.set(0);
            c.yPodPort.set(1);
            c.ticksPerUnit.set(505.316944406); // goBILDA 4-bar pod, ticks per inch
            c.xPodOffset.set(0.0);
            c.yPodOffset.set(0.0);
            c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
            c.yPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.offsetUnits.set(DistanceUnit.INCH);
        });
    }

    public static Localizer localizer(HardwareMap hw) {
        return new OctoQuadLocalizer(hw, localizerConfig());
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
