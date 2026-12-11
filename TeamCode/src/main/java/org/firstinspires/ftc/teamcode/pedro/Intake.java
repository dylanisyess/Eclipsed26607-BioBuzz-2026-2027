package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotor.RunMode;
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    public static final double INTAKE_POWER = 1;
    // Slower power used to feed into the shooter
    public static final double FEED_POWER = 0.3;

    private DcMotor intake;

    public void init(HardwareMap hwMap) {
        intake = hwMap.get(DcMotor.class, "intake");
        intake.setDirection(Direction.REVERSE);
        intake.setZeroPowerBehavior(ZeroPowerBehavior.BRAKE);
        intake.setMode(RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setPower(double power) {
        intake.setPower(power);
    }
}
