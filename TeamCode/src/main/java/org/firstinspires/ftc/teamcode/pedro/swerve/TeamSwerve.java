package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Map;

/**
 * Pedro's Swerve with three changes:
 *  1. A working X-lock. Pedro 3.0.1/3.0.2's X_LOCK option points every wheel the same way,
 *     because it builds a zero-length vector and the angle of a zero vector comes out as 0.
 *  2. Zero power behavior is only sent to the motors when it changes. Pedro sets it on
 *     every drive() call, which costs hub writes every loop.
 *  3. A drive power limit (setMaxDrivePower) for testing without wearing the gears.
 *
 * Everything else (kinematics, path following, tuning) is Pedro's, so the Follower and the
 * tuners work with this class like they would with Pedro's Swerve.
 */
public class TeamSwerve extends Swerve {
    private final ScaledPod[] pods;
    private boolean xLock;
    // No initializer on purpose: Swerve's constructor calls setZeroPowerBehavior() before
    // this class's field initializers run, and an initializer would wipe that value out
    private DcMotor.ZeroPowerBehavior currentZeroPower;

    public TeamSwerve(HardwareMap hardwareMap, SwerveConfig config, SwervePod... pods) {
        this(hardwareMap, config, wrap(pods), true);
    }

    // Each pod is wrapped so the drive power limit applies right before power reaches the motor
    private TeamSwerve(HardwareMap hardwareMap, SwerveConfig config, ScaledPod[] pods, boolean wrapped) {
        super(hardwareMap, config, pods);
        this.pods = pods;
    }

    private static ScaledPod[] wrap(SwervePod[] pods) {
        ScaledPod[] wrapped = new ScaledPod[pods.length];
        for (int i = 0; i < pods.length; i++) {
            wrapped[i] = new ScaledPod(pods[i]);
        }
        return wrapped;
    }

    /**
     * Caps every drive motor at this power (0 to 1), whatever the sticks or the follower ask for.
     * Steering isn't affected. Use something like 0.7 to go easy on the gears while testing.
     * Set back to 1 for competition and before running the Pedro tuners, or they'll measure a slow robot.
     */
    public void setMaxDrivePower(double maxPower) {
        double scale = Math.max(0, Math.min(1, maxPower));
        for (ScaledPod pod : pods) {
            pod.scale = scale;
        }
    }

    public double getMaxDrivePower() {
        return pods.length > 0 ? pods[0].scale : 1;
    }

    /** While on, every drive/stop call points the wheels in an X and brakes the drive motors. */
    public void setXLock(boolean on) {
        xLock = on;
    }

    public boolean isXLocked() {
        return xLock;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (xLock) {
            applyXLock();
            return;
        }
        super.drive(powers, manual);
    }

    @Override
    public void stop(boolean brake) {
        if (xLock) {
            applyXLock();
            return;
        }
        super.stop(brake);
    }

    @Override
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        if (behavior == currentZeroPower) return;
        currentZeroPower = behavior;
        super.setZeroPowerBehavior(behavior);
    }

    private void applyXLock() {
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        for (SwervePod pod : pods) {
            // Same direction Pedro's X_LOCK means to use: the pod's turning direction rotated
            // 90 degrees, so each wheel lines up with the robot's center. If turning in place
            // works, this is guaranteed to make an X
            Vector2D offset = pod.getOffset();
            pod.move(Math.atan2(-offset.x(), -offset.y()), 0, false);
        }
    }

    /** Passes everything through to the real pod, except drive power is multiplied by scale. */
    private static class ScaledPod implements SwervePod {
        private final SwervePod pod;
        private double scale = 1;

        ScaledPod(SwervePod pod) {
            this.pod = pod;
        }

        @Override
        public void move(double targetAngleRad, double drivePower, boolean ignoreAngleChanges) {
            pod.move(targetAngleRad, drivePower * scale, ignoreAngleChanges);
        }

        @Override public String name() { return pod.name(); }
        @Override public Vector2D getOffset() { return pod.getOffset(); }
        @Override public double getAngle() { return pod.getAngle(); }
        @Override public double adjustThetaForEncoder(double wheelTheta) { return pod.adjustThetaForEncoder(wheelTheta); }
        @Override public void setToFloat() { pod.setToFloat(); }
        @Override public void setToBreak() { pod.setToBreak(); }
        @Override public Map<String, Object> debug() { return pod.debug(); }
    }
}
