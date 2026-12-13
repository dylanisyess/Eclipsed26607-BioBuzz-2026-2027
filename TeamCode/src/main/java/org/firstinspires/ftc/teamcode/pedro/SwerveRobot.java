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
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.swerve.TeamSwerve;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.qualcomm.robotcore.hardware.DcMotor;

import java.util.List;

/**
 * Hardware for the swerve robot, like Robot.java. Each subsystem (Shooter, Intake, later Turret)
 * is its own class, created here and set up in init().
 */
public class SwerveRobot {
    public SwervePod[] pods;           // FL, FR, BL, BR
    public TeamSwerve swerve;
    public Follower follower;          // null until Constants.HAS_ODOMETRY is true
    public IMU imu;
    public boolean fieldCentric = true;
    private List<LynxModule> hubs;

    // Subsystems. Add more (turret) the same way
    public Shooter shooter = new Shooter();
    public Intake intake = new Intake();

    // Shot sequence: back the shooter off, spin up, then feed with the intake
    public static final double BACK_OFF_POWER = -0.4;
    public static final double BACK_OFF_TIME = 1;    // seconds
    public static final double SPIN_UP_TIMEOUT = 2.5; // feed anyway if it never reaches speed
    public static final double FEED_TIME = 4;        // seconds

    public enum shotState {
        idle,
        backwards,
        spinUp,
        feed
    }

    private shotState currentShotState = shotState.idle;
    private final ElapsedTime shotTimer = new ElapsedTime();
    private double driverIntakePower = 0;

    public void init(HardwareMap hardwareMap) {
        // Read every sensor on a hub in one transaction per loop. update() clears the cache
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Run mode carries over from the last OpMode, and Pedro's CoaxialPod doesn't set it
        for (String name : new String[] {Constants.FL_MOTOR, Constants.FR_MOTOR, Constants.BL_MOTOR, Constants.BR_MOTOR}) {
            hardwareMap.get(DcMotor.class, name).setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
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

        shooter.init(hardwareMap);
        intake.init(hardwareMap);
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

    // ================= Shooting =================
    // Nothing here waits in a loop, so it works in teleop and while auto follows a path.
    // Call updateShooter() once every loop

    /** Starts the shot sequence. Does nothing if a shot is already going. */
    public void startShot() {
        if (currentShotState == shotState.idle) {
            shotTimer.reset();
            currentShotState = shotState.backwards;
        }
    }

    public void cancelShot() {
        currentShotState = shotState.idle;
    }

    public boolean isShooting() {
        return currentShotState != shotState.idle;
    }

    public shotState getShotState() {
        return currentShotState;
    }

    /** Intake power for when the shot sequence isn't feeding. */
    public void setIntakePower(double power) {
        driverIntakePower = power;
    }

    /** Runs the shot sequence. Also runs the intake, since feeding uses it. */
    public void updateShooter() {
        switch (currentShotState) {
            case idle:
                shooter.setPower(0);
                break;
            case backwards:
                shooter.setPower(BACK_OFF_POWER);
                if (shotTimer.seconds() >= BACK_OFF_TIME) {
                    shotTimer.reset();
                    currentShotState = shotState.spinUp;
                }
                break;
            case spinUp:
                shooter.setVelocity(Shooter.TARGET_VELOCITY);
                if (shooter.atSpeed() || shotTimer.seconds() >= SPIN_UP_TIMEOUT) {
                    shotTimer.reset();
                    currentShotState = shotState.feed;
                }
                break;
            case feed:
                shooter.setVelocity(Shooter.TARGET_VELOCITY);
                if (shotTimer.seconds() >= FEED_TIME) {
                    currentShotState = shotState.idle;
                }
                break;
        }

        // The feed state controls the intake while it's feeding
        intake.setPower(currentShotState == shotState.feed ? Intake.FEED_POWER : driverIntakePower);
    }
}
