package org.firstinspires.ftc.teamcode.Robot;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import org.firstinspires.ftc.teamcode.util.PID;

@TeleOp(name="axontest", group="Linear OpMode")

public class axontest extends LinearOpMode {

    double targetAngle = 0;
    double angle;
    CRServo frontLeft;
    public AnalogInput frontLeftEncoder;
    private PID PID;

    public void runOpMode() {

        frontLeft = hardwareMap.get(CRServo.class, "frontLeft");
        frontLeftEncoder = hardwareMap.get(AnalogInput.class, "frontLeftEncoder");

        PID PID = new PID(0, 0, 0);

        waitForStart();

        telemetry.addData("Status", "Initialized");
        telemetry.update();


        while (opModeIsActive()) {

            if (gamepad1.dpad_up) {
                targetAngle = 0;
            }
            if (gamepad1.dpad_up) {
                targetAngle = 90;
            }
            if (gamepad1.dpad_up) {
                targetAngle = 180;
            }

            double volts = frontLeftEncoder.getVoltage();
            double angle = (volts / 3.3) * 360.0;

            angle = (angle % 360 + 360) % 360;

            double output = PID.calculate(targetAngle - angle);

            frontLeft.setPower(output);

            telemetry.addData("volts", "%.0 V", volts);
            telemetry.addData("angle", "%.0 degrees", angle);
            telemetry.addData("Target", "%.0 degrees", targetAngle);
            telemetry.update();
        }
    }
}
