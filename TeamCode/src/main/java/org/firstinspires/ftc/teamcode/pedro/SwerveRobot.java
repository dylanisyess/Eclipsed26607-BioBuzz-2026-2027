package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.swerve.TeamSwerve;
import com.pedropathing.revhub.drivetrains.CoaxialPod;

import java.util.List;

/**
 * Hardware for the swerve robot, like Robot.java. Add subsystems (turret, shooter, intake)
 * as fields here and init them in init(), the same way Shooter.java works.
 */
public class SwerveRobot {
    public CoaxialPod[] pods;          // FL, FR, BL, BR
    public TeamSwerve swerve;
    public Follower follower;          // null until Constants.HAS_ODOMETRY is true
    public IMU imu;
    public boolean fieldCentric = true;
    private List<LynxModule> hubs;

    // Subsystems go here, e.g.
    // public Turret turret = new Turret();

    public void init(HardwareMap hardwareMap) {
        // Read every sensor on a hub in one transaction per loop. update() clears the cache
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        pods = Constants.pods(hardwareMap);
        swerve = Constants.swerve(hardwareMap, pods);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(LogoFacingDirection.LEFT, UsbFacingDirection.UP)));
        imu.resetYaw();

        if (Constants.HAS_ODOMETRY) {
            follower = new Follower(Constants.localizer(hardwareMap), swerve, Constants.algorithm());
        }

        // turret.init(hardwareMap);
    }

    /** Call once at the start of every loop, before reading any sensors. */
    public void update() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    /**
     * Teleop drive. Call exactly once per loop.
     * forward and strafe are +forward and +LEFT, turn is +counterclockwise (Pedro's convention).
     */
    public void drive(double forward, double strafe, double turn) {
        DrivePowers powers = new DrivePowers(forward, strafe, turn);
        if (fieldCentric) {
            powers = ManualDrive.fieldCentric(powers, getHeading());
        }

        if (follower != null) {
            follower.manual(powers);
            follower.update(); // also updates odometry
        } else {
            swerve.drive(powers, true);
        }
    }

    /** Defense: wheels in an X with the drive motors braked. Overrides drive() while on. */
    public void setXLock(boolean on) {
        swerve.setXLock(on);
    }

    /** Heading in radians, counterclockwise positive. Uses odometry once it's installed. */
    public double getHeading() {
        if (follower != null) {
            return follower.pose().heading();
        }
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public void resetHeading() {
        if (follower != null) {
            follower.setHeading(0);
        } else {
            imu.resetYaw();
        }
    }
}
