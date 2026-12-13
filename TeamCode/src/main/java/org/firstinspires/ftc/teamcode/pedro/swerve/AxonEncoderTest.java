package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

/**
 * Tests one Axon's encoder while the Axon is still in normal (position) servo mode,
 * before it's been programmed to continuous rotation.
 *
 * Setup: in the robot config, set the servo port to "Servo" (not "Continuous Rotation Servo"),
 * and plug the Axon's encoder wire into an analog port named ENCODER_NAME.
 * The encoder is powered by the servo, so the servo has to be plugged in too.
 *
 * dpad up/down: move 5% at a time
 * a / b / y:    go to 0 / 0.5 / 1
 * back:         turn the servo signal off/on (it may go limp so you can turn it by hand)
 *
 * What to check:
 *  - angle changes smoothly as the servo moves, and the same amount for each 5% step
 *  - which way the angle goes when the position goes up (that's the encoder direction)
 *  - the min/max volts once it has been all the way around (only reachable by hand in servo mode)
 */
@TeleOp(name="AxonEncoderTest", group="Debug")
public class AxonEncoderTest extends LinearOpMode {

    private static final String SERVO_NAME = "frontLeftServo";
    private static final String ENCODER_NAME = "frontLeftEncoder";
    private static final double STEP = 0.05;

    @Override
    public void runOpMode() {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);
        AnalogInput encoder = hardwareMap.get(AnalogInput.class, ENCODER_NAME);
        DcMotor motor = hardwareMap.get(DcMotor.class, "frontLeft");

        double position = 0.5;
        boolean signalOn = true;
        double minVolts = 99;
        double maxVolts = 0;
        boolean lastUp = false, lastDown = false, lastBack = false;

        telemetry.addLine("Servo port must be set to \"Servo\" in the config for this test");
        telemetry.update();
        waitForStart();

        servo.setPosition(position);

        while (opModeIsActive()) {

            motor.setPower(gamepad1.left_stick_y);

            if (gamepad1.dpad_up && !lastUp) position += STEP;
            if (gamepad1.dpad_down && !lastDown) position -= STEP;
            if (gamepad1.a) position = 0;
            if (gamepad1.b) position = 0.5;
            if (gamepad1.y) position = 1;
            position = Range.clip(position, 0, 1);

            if (gamepad1.back && !lastBack) {
                signalOn = !signalOn;
                if (signalOn) servo.setPwmEnable(); else servo.setPwmDisable();
            }

            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastBack = gamepad1.back;

            if (signalOn) servo.setPosition(position);

            double volts = encoder.getVoltage();
            minVolts = Math.min(minVolts, volts);
            maxVolts = Math.max(maxVolts, volts);

            telemetry.addData("Signal", signalOn ? "on" : "off (turn by hand)");
            telemetry.addData("Position", "%.2f", position);
            telemetry.addData("Volts", "%.3f V", volts);
            telemetry.addData("Angle", "%.1f deg", volts / 3.3 * 360);
            telemetry.addData("Min / max", "%.3f / %.3f V", minVolts, maxVolts);
            telemetry.update();
        }
    }
}
