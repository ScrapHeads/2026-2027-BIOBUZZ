package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.FlywheelConfig.*;
import static org.firstinspires.ftc.teamcode.config.RobotConstants.*;
import static org.firstinspires.ftc.teamcode.util.PIDUtil.updatePIDController;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.FlywheelConfig;
import org.firstinspires.ftc.teamcode.util.FlywheelInterpolation;

public class FlyWheelSubsystem extends SubsystemBase {
    private static final long VELOCITY_WINDOW_NS = 100_000_000L;
    private final java.util.ArrayDeque<EncoderSample> velocitySamples = new java.util.ArrayDeque<>();
    private long accumulatedEncoderCounts;
    private double rawTicksPerSecond;
    private double velocityWindowMs;

    private static final class EncoderSample {
        final long timeNs;
        final long counts;

        EncoderSample(long timeNs, long counts) {
            this.timeNs = timeNs;
            this.counts = counts;
        }
    }
    private final MotorEx flywheel;
    private double powerLimit = 1.0;
    private int lastEncoderPosition;
    private long lastEncoderTimeNs;
    private double measuredTicksPerSecond;
    private double profiledRPM;
    private double previousRPM, filteredRPMAcceleration;
    private double lastControlSeconds = Double.NaN;
    private final PIDFController controller;
    private final MultipleTelemetry telemetry;

    private final FlywheelInterpolation flywheelInterpolator;

//    private static final int COUNTS_PER_ENCODER_REV = 2048 * 4;
    // Encoder is on the input shaft; flywheel speed is 81.8% of input speed.
    private static final int COUNTS_PER_ENCODER_REV = 28;
//    public static final double TICKS_PER_REV = COUNTS_PER_ENCODER_REV / 0.818;
    public static final double TICKS_PER_REV = COUNTS_PER_ENCODER_REV;



    public FlyWheelSubsystem(HardwareMap hm, MultipleTelemetry telemetry) {
        flywheel = new MotorEx(hm, "flywheel");

        flywheelInterpolator = new FlywheelInterpolation();

        this.telemetry = telemetry;

        flywheel.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        flywheel.encoder.reset();
        flywheel.setInverted(true);

        lastEncoderPosition = flywheel.encoder.getPosition();
        lastEncoderTimeNs = System.nanoTime();
        velocitySamples.addLast(new EncoderSample(lastEncoderTimeNs, 0));
        RobotState.getInstance().setFlywheelTicksPerSec(0.0);

        controller = new PIDFController(
                pidfValues.kP,
                pidfValues.kI,
                pidfValues.kD,
                pidfValues.kF
        );

        pidfValues.setLasts();

        targetRPM = 3100;
        enablePID = true;
    }

    public void setPower(double power) {
        flywheel.set(Double.isFinite(power) ? Math.max(-powerLimit, Math.min(powerLimit, power)) : 0.0);
    }

    public void setPowerLimit(double limit) {
        powerLimit = Math.max(0.0, Math.min(1.0, limit));
    }

    public void resetController() {
        controller.reset();
        profiledRPM = Math.max(0.0, getRPM());
        lastControlSeconds = Double.NaN;
    }

    public double getProfiledTargetRPM() {
        return profiledRPM;
    }

    public double getPower () {
        return flywheel.get();
    }

    public double getTicksPerSec() { return measuredTicksPerSecond; }

    // Sample position once per loop because high-resolution counts can exceed the hub velocity range.
    private void updateEncoderVelocity() {
        int position = flywheel.encoder.getPosition();
        long now = System.nanoTime();
        long elapsedNs = now - lastEncoderTimeNs;
        if (elapsedNs <= 0) return;
        int deltaCounts = position - lastEncoderPosition;
        rawTicksPerSecond = deltaCounts * 1e9 / elapsedNs;
        lastEncoderPosition = position;
        lastEncoderTimeNs = now;

        // Accumulate signed int deltas so a position-counter rollover remains continuous.
        accumulatedEncoderCounts += deltaCounts;
        long cutoff = now - VELOCITY_WINDOW_NS;
        EncoderSample oldest = velocitySamples.removeFirst();
        while (!velocitySamples.isEmpty() && velocitySamples.peekFirst().timeNs <= cutoff) {
            oldest = velocitySamples.removeFirst();
        }
        velocitySamples.addFirst(oldest);
        velocitySamples.addLast(new EncoderSample(now, accumulatedEncoderCounts));

        // Keep the sample just before the cutoff: the window is at least 100 ms once
        // warmed up (up to one loop longer). Use actual elapsed time, not loop count.
        long windowNs = now - oldest.timeNs;
        measuredTicksPerSecond = (accumulatedEncoderCounts - oldest.counts) * 1e9 / windowNs;
        velocityWindowMs = windowNs * 1e-6;
    }
    public double getRPM() { return (getTicksPerSec() * 60.0) / TICKS_PER_REV;}

    public void setTargetRPM (double rpm) {
        targetRPM = Math.max(0, rpm);
    }

    public double getTargetRPM () {
        return targetRPM;
    }

    /**
     * @param enablePID true if you want the PID on, false if off
     */
    public void setEnablePID (boolean enablePID) {
        FlywheelConfig.enablePID = enablePID;
    }

    public boolean getEnablePID () {
        return enablePID;
    }

    public void calcTargetRPM (double distanceCm) {
        // An unavailable shot must not reuse the RPM from a previous target but not set power to zero do reduce spinup time
        if (!Double.isFinite(distanceCm) || distanceCm < 0.0) {
            setTargetRPM(LOWEST_RPM);
            return;
        }
        double targetRPM;

        if (REFRESH_TABLE) {
            targetRPM = flywheelInterpolator.getRPMRefresh(distanceCm);
        } else {
            targetRPM = flywheelInterpolator.getRPM(distanceCm);
        }

        setTargetRPM(Double.isFinite(targetRPM) && targetRPM >= 0.0 ? targetRPM : 0.0);
    }

    /** Shot distance in centimeters using the table's shooter offset; NaN if no shot exists. */
    public double getDistance () {
        return RobotState.getInstance().getAimSolution()
                .map(aim -> aim.distanceCm)
                .orElse(Double.NaN);
    }

    private void sendTelemetry () {
        double distanceCm = getDistance();
        if (Double.isFinite(distanceCm) && distanceCm >= 0.0) {
            telemetry.addData("Shot distance to target (cm)", distanceCm);
        } else {
            telemetry.addData("Shot distance to target (cm)", "Unavailable");
        }
        telemetry.addData("Current RPM: ", getRPM()); // Rolling-window RPM used by PID and RobotState.
        telemetry.addData("Raw RPM: ", rawTicksPerSecond * 60.0 / TICKS_PER_REV);
        telemetry.addData("Velocity window ms: ", velocityWindowMs);
        telemetry.addData("Is PID controller on: ", getEnablePID());
    }

    @Override
    public void periodic () {
        updateEncoderVelocity();
        // Publish measured rotation even with PID disabled, including flywheel coast-down.
        RobotState.getInstance().setFlywheelTicksPerSec(getTicksPerSec());
        updatePIDController(controller, pidfValues);
        org.firstinspires.ftc.teamcode.util.PIDUtil.limitIntegralPower(controller, pidfValues.kI, 0.15);

        if (enablePID) {
            if (setByDistance) {
                calcTargetRPM(getDistance());
            }
            double seconds = System.nanoTime() * 1e-9;
            double dt = seconds - lastControlSeconds;
            if (Double.isNaN(lastControlSeconds) || dt <= 0.0 || dt > 0.25) {
                profiledRPM = Math.max(0.0, getRPM());
                previousRPM = getRPM();
                filteredRPMAcceleration = 0;
                dt = 0.0;
            }
            double measuredRPM = getRPM();
            if (dt > 0) filteredRPMAcceleration += dt / (0.05 + dt)
                    * ((measuredRPM - previousRPM) / dt - filteredRPMAcceleration);
            previousRPM = measuredRPM;
            lastControlSeconds = seconds;
            if (targetRampRPMPerSecond > 0.0) {
                double step = targetRampRPMPerSecond * dt;
                profiledRPM += Math.max(-step, Math.min(step, targetRPM - profiledRPM));
            } else {
                profiledRPM = targetRPM;
            }
            // A zero request must stop driving immediately, without integral-driven spin at rest.
            if (targetRPM <= 0.0) {
                controller.reset();
                setPower(0.0);
            } else {
                controller.setPIDF(pidfValues.kP, pidfValues.kI, 0, pidfValues.kF);
                setPower(Math.max(0.0, controller.calculate(measuredRPM, profiledRPM)
                        - pidfValues.kD * filteredRPMAcceleration));
            }
        } else {
            lastControlSeconds = Double.NaN;
            controller.reset();
            setPower(targetPower);
        }

        sendTelemetry();
    }
}
