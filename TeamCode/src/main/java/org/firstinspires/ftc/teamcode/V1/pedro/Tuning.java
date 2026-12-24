package org.firstinspires.ftc.teamcode.V1.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.V1.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.V1.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.V1.pedro.procedures.Tests;

public class Tuning {
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                MecanumLocalizer::new,
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig)
        );
    }

    @Tuner
    public static Procedure tests() {
        return new Tests(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig),
                MecanumLocalizer::new,
                () -> new Foresight(Constants.foresightConfig));
    }
}

