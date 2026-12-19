package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;
import org.firstinspires.ftc.teamcode.pedro.procedures.TwoWheelTuner;

// Pedro AutoTune finds every static, no-argument @Tuner method that returns a Procedure
public class Tuning {
    // Step 1: odometry (two pods + Control Hub IMU). Copy the numbers it prints into the
    // pod settings in Constants. Passing the swerve lets it find the pod offsets by spinning the robot
    @Tuner(name = "Two Wheel")
    public static Procedure twoWheel() {
        return new TwoWheelTuner(Constants::swerve);
    }

    // Step 2: path following. Needs the pod settings from step 1 in Constants
    @Tuner(name = "Foresight")
    public static Procedure foresight() {
        return new ForesightTuner(Constants::localizer, Constants::swerve);
    }

    // Step 3: check everything. Needs the Foresight config from step 2 in Constants
    @Tuner(name = "Tests")
    public static Procedure tests() {
        return new Tests(Constants::swerve, Constants::localizer, Constants::algorithm);
    }
}
