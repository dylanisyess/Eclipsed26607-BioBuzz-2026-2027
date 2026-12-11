package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor.RunMode;
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class Shooter {
    // Untuned estimates for a bare UltraPlanetary (2800 ticks/s with no load)
    // Replace these with the values from PracticeShooterTuner
    public static final double P = 30;
    public static final double F = 15;
    public static final double TARGET_VELOCITY = 1900; // ticks per second, max is about 2200
    // How close to TARGET_VELOCITY counts as ready to shoot
    public static final double SPEED_TOLERANCE = 50; // ticks per second

    private DcMotorEx shooter;
    private RunMode currentMode;

    public void init(HardwareMap hwMap) {
        shooter = hwMap.get(DcMotorEx.class, "shooter");
        // REVERSE matches Robot.java, which the current Teleop uses. Flip if it spins backwards
        shooter.setDirection(Direction.REVERSE);
        // Coast so the flywheel doesn't slam to a stop
        shooter.setZeroPowerBehavior(ZeroPowerBehavior.FLOAT);
        setMode(RunMode.RUN_WITHOUT_ENCODER);
        setPIDF(P, F);
    }

    // PIDF values only last for the current OpMode, so init() has to set them every time
    public void setPIDF(double p, double f) {
        shooter.setPIDFCoefficients(RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, 0, 0, f));
    }

    // Closed loop, the hub keeps holding this speed between calls
    public void setVelocity(double ticksPerSecond) {
        setMode(RunMode.RUN_USING_ENCODER);
        shooter.setVelocity(ticksPerSecond);
    }

    // Open loop, for backing the shooter off and for letting it coast to a stop
    public void setPower(double power) {
        setMode(RunMode.RUN_WITHOUT_ENCODER);
        shooter.setPower(power);
    }

    public double getVelocity() {
        return shooter.getVelocity();
    }

    public boolean atSpeed() {
        return Math.abs(getVelocity() - TARGET_VELOCITY) < SPEED_TOLERANCE;
    }

    // Remembers the mode so it isn't read from the hub every loop
    private void setMode(RunMode mode) {
        if (currentMode != mode) {
            shooter.setMode(mode);
            currentMode = mode;
        }
    }
}
