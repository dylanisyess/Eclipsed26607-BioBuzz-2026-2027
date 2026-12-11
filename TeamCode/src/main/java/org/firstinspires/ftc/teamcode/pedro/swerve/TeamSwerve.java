package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Pedro's Swerve with two changes:
 *  1. A working X-lock. Pedro 3.0.1/3.0.2's X_LOCK option points every wheel the same way,
 *     because it builds a zero-length vector and the angle of a zero vector comes out as 0.
 *  2. Zero power behavior is only sent to the motors when it changes. Pedro sets it on
 *     every drive() call, which costs hub writes every loop.
 *
 * Everything else (kinematics, path following, tuning) is Pedro's, so the Follower and the
 * tuners work with this class like they would with Pedro's Swerve.
 */
public class TeamSwerve extends Swerve {
    private final SwervePod[] pods;
    private boolean xLock;
    // No initializer on purpose: Swerve's constructor calls setZeroPowerBehavior() before
    // this class's field initializers run, and an initializer would wipe that value out
    private DcMotor.ZeroPowerBehavior currentZeroPower;

    public TeamSwerve(HardwareMap hardwareMap, SwerveConfig config, SwervePod... pods) {
        super(hardwareMap, config, pods);
        this.pods = pods;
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
}
