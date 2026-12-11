package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.OctoQuadTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

// Pedro AutoTune finds every static, no-argument @Tuner method that returns a Procedure
public class Tuning {
    // Step 1: odometry. After merging the latest Pedro Quickstart, use
    // new OctoQuadTuner(Constants::swerve) so it can find the pod offsets by spinning the robot itself
    @Tuner(name = "OctoQuad")
    public static Procedure octoQuad() {
        return new OctoQuadTuner();
    }

    // Step 2: path following. Needs the OctoQuad config from step 1 in Constants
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
