package org.firstinspires.ftc.teamcode.pedro.swerve;

import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.pedropathing.revhub.drivetrains.SwervePod;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.HashMap;
import java.util.Map;

/**
 * TEMPORARY swerve pod for Axons still in position (servo) mode, until they're programmed
 * to continuous rotation. Plugs into Pedro's Swerve in place of CoaxialPod.
 *
 * A position servo can't spin forever, but swerve never needs more than 180 degrees: any
 * direction is either straight ahead or straight behind with the drive motor reversed.
 * So each loop this picks whichever way of pointing the wheel stays inside the servo's travel
 * and is closest to where the servo already is. The Axon's own controller does the steering,
 * so there's no steering PID to tune.
 *
 * The downside: near the end of its travel a wheel sometimes has to swing ~180 degrees the
 * long way around instead of taking the short way.
 *
 * Angles: Pedro's wheel frame, radians counterclockwise from the robot's right, so straight
 * forward is PI/2. The encoder settings mean the same thing as in CoaxialPod, so the
 * calibration carries over when you switch to continuous rotation.
 */
public class PositionServoPod implements SwervePod {

    public static class Config {
        public String name, motorName, servoName, encoderName;
        public DcMotorSimple.Direction driveDirection = DcMotorSimple.Direction.FORWARD;
        /** Pod position from robot center, same convention as CoaxialPod's podOffset. */
        public Vector2D offset = Vector2D.zero();

        /** Servo position (0-1) that points this wheel straight forward. */
        public double forwardPosition = 0.5;
        /** Degrees the wheel turns going from servo position 0 to 1. */
        public double rangeDeg = 300;
        /** +1 if raising the servo position turns the wheel counterclockwise (looking down), -1 if clockwise. */
        public double positionSign = 1;
        /** Keep this far away from positions 0 and 1. */
        public double margin = 0.03;

        /** true: read the real wheel angle from the encoder. false: assume the wheel is where it was told to go. */
        public boolean useEncoder = true;
        public double encoderOffsetRad = 0;
        public boolean encoderReversed = false;
        public double encoderMinVolts = 0;
        public double encoderMaxVolts = 3.3;
    }

    private final Config config;
    private final CachedMotor drive;
    private final Servo steer;
    private final AnalogInput encoder;

    // Two choices this close (in servo position) count as a tie. 0.01 is 3 degrees with a 300 degree servo
    private static final double TIE_TOLERANCE = 0.01;

    private double commandedPosition;
    private boolean hasCommanded = false;
    private boolean flipped = false;
    private double lastDrivePower = 0;
    private double lastAlignment = 1;
    // Encoder angle Pedro just read through getAngle(), reused by move() so each loop reads it once
    private double cachedEncoderAngle = Double.NaN;

    public PositionServoPod(HardwareMap hardwareMap, Config config) {
        this.config = config;

        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, config.motorName);
        // Run mode carries over from the last OpMode, so set it here
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        drive = new CachedMotor(motor, 0.02);
        drive.setDirection(config.driveDirection);
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        steer = hardwareMap.get(Servo.class, config.servoName);
        encoder = hardwareMap.get(AnalogInput.class, config.encoderName);

        // The servo isn't sent anything until the first move() after start, so nothing moves during init.
        // Start from where the encoder says the servo really is (the last OpMode may have left the wheel
        // sideways), so the first move picks the closest way to the target
        commandedPosition = config.useEncoder ? positionFromEncoder() : config.forwardPosition;
    }

    @Override
    public String name() {
        return config.name;
    }

    @Override
    public Vector2D getOffset() {
        return config.offset;
    }

    /** Wheel angle in Pedro's wheel frame (forward = PI/2). */
    @Override
    public double getAngle() {
        if (!config.useEncoder) return getCommandedWheelAngleRad();
        cachedEncoderAngle = getEncoderWheelAngleRad();
        return cachedEncoderAngle;
    }

    /** getAngle() already uses Pedro's wheel frame, so nothing to convert. */
    @Override
    public double adjustThetaForEncoder(double wheelTheta) {
        return Angle.normalize(wheelTheta);
    }

    @Override
    public void move(double targetAngleRad, double drivePower, boolean ignoreAngleChanges) {
        if (!ignoreAngleChanges) {
            // Wheel angle from straight forward, counterclockwise positive
            double fromForward = Angle.normalizeSigned(targetAngleRad - Math.PI / 2);

            // Try the target and the target +/- 180 (with the drive reversed), and keep whichever
            // one the servo can reach that's closest to where it is now.
            // On a tie (a 90 degree turn, like starting a strafe) every pod picks the higher position,
            // so they all turn the same way. Otherwise rounding picks a direction per pod, some turn
            // left and some right, and they twist the robot until they finish turning
            double bestPosition = Double.NaN;
            boolean bestFlipped = false;
            double bestDistance = Double.MAX_VALUE;
            for (int halfTurns = -2; halfTurns <= 2; halfTurns++) {
                double position = positionFor(fromForward + halfTurns * Math.PI);
                if (position < config.margin || position > 1 - config.margin) continue;

                double distance = Math.abs(position - commandedPosition);
                boolean tie = Math.abs(distance - bestDistance) <= TIE_TOLERANCE;
                if ((!tie && distance < bestDistance) || (tie && position > bestPosition)) {
                    bestDistance = distance;
                    bestPosition = position;
                    bestFlipped = halfTurns % 2 != 0;
                }
            }

            if (!Double.isNaN(bestPosition)) {
                setServoPosition(bestPosition);
                flipped = bestFlipped;
            }
        }

        // Hold back this wheel's power until it points where it's going. Pedro only scales by the
        // average of all four, so one wheel still mid-turn would otherwise push the robot sideways or
        // spin it. Squared cosine: about 88% at 20 degrees off, 50% at 45, nothing at 90
        lastAlignment = 1;
        if (config.useEncoder && drivePower != 0) {
            double encoderAngle = Double.isNaN(cachedEncoderAngle) ? getEncoderWheelAngleRad() : cachedEncoderAngle;
            double error = Angle.smallestDifference(encoderAngle, getCommandedWheelAngleRad());
            double cos = Math.max(0, Math.cos(error));
            lastAlignment = cos * cos;
        }
        cachedEncoderAngle = Double.NaN;

        lastDrivePower = (flipped ? -drivePower : drivePower) * lastAlignment;
        drive.setPower(lastDrivePower);
    }

    @Override
    public void setToFloat() {
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void setToBreak() {
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = new HashMap<>();
        map.put("servoPosition", commandedPosition);
        map.put("flipped", flipped);
        map.put("drivePower", lastDrivePower);
        map.put("alignment", lastAlignment);
        map.put("commandedAngleDeg", Math.toDegrees(getCommandedWheelAngleRad()));
        map.put("encoderAngleDeg", Math.toDegrees(getEncoderWheelAngleRad()));
        return map;
    }

    // ================= Used by calibration =================

    /** Sends the servo straight to a position, skipping the angle logic. */
    public void setServoPosition(double position) {
        position = Math.max(0, Math.min(1, position));
        if (!hasCommanded || Math.abs(position - commandedPosition) > 0.0005) {
            steer.setPosition(position);
            hasCommanded = true;
        }
        commandedPosition = position;
    }

    public double getCommandedPosition() {
        return commandedPosition;
    }

    /** Raw encoder angle, 0 to 2PI, before the offset. */
    public double getRawEncoderAngleRad() {
        double range = config.encoderMaxVolts - config.encoderMinVolts;
        if (range <= 0) return 0;
        double normalized = (encoder.getVoltage() - config.encoderMinVolts) / range;
        return Math.max(0, Math.min(1, normalized)) * 2 * Math.PI;
    }

    /** Wheel angle from the encoder, in Pedro's wheel frame. Same math as CoaxialPod. */
    public double getEncoderWheelAngleRad() {
        double encoderAngle = Angle.normalize(getRawEncoderAngleRad() - config.encoderOffsetRad);
        // Not reversed: encoder counts up clockwise. Reversed: counterclockwise
        double wheel = config.encoderReversed ? encoderAngle - Math.PI / 2 : 2.5 * Math.PI - encoderAngle;
        return Angle.normalize(wheel);
    }

    /** Wheel angle from the last servo position sent, in Pedro's wheel frame. */
    public double getCommandedWheelAngleRad() {
        double fromForward = config.positionSign * (commandedPosition - config.forwardPosition)
                * Math.toRadians(config.rangeDeg);
        return Angle.normalize(Math.PI / 2 + fromForward);
    }

    private double positionFor(double fromForwardRad) {
        return config.forwardPosition
                + config.positionSign * Math.toDegrees(fromForwardRad) / config.rangeDeg;
    }

    /**
     * Servo position matching the wheel angle the encoder reads now. The servo covers less than a
     * full turn, so each wheel angle has at most one position. Falls back to forward if the wheel is
     * somewhere the servo can't reach (pushed there by hand, say).
     */
    private double positionFromEncoder() {
        double fromForward = Angle.normalizeSigned(getEncoderWheelAngleRad() - Math.PI / 2);
        for (int turns = -1; turns <= 1; turns++) {
            double position = positionFor(fromForward + turns * 2 * Math.PI);
            if (position >= 0 && position <= 1) return position;
        }
        return config.forwardPosition;
    }
}
