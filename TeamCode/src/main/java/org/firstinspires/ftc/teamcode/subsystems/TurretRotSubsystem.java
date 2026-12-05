package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.TurretPosConfig.*;
import static org.firstinspires.ftc.teamcode.util.PIDUtil.updatePIDController;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.RilLib.Math.Units;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TurretPosConfig;
import org.firstinspires.ftc.teamcode.localization.DrivetrainLocalizer;
import org.firstinspires.ftc.teamcode.util.ConversionUtil;
import org.firstinspires.ftc.teamcode.util.FlywheelTorqueCompensation;
import org.firstinspires.ftc.teamcode.util.aim.AimSolution;
import org.firstinspires.ftc.teamcode.util.aim.HiveAim;
import org.firstinspires.ftc.teamcode.util.aim.HiveAimDashboard;

import java.util.Optional;

public class TurretRotSubsystem extends SubsystemBase {
    // TODO: Set encoder ticks per motor output-shaft revolution, including the motor's gearbox.
    //1150: ((1+(46.0/11.0)) * 28)
    //312: ((((1+(46/17))) * (1+(46/11))) * 28)
    public static final double MOTOR_TPR = ((((1+(46.0/17.0))) * (1+(46.0/11.0))) * 28);
    // TODO: Set turret revolutions per motor output-shaft revolution (1/3 means 3:1 reduction).
    public static final double GEAR_RATIO = 1.0 / 3.0;
    // TODO: Set the turret's known physical angle at initialization; the encoder resets there.
    public static final double START_ANGLE_DEGREES = 0.0;

    public static final double TICKS_PER_REV = MOTOR_TPR / GEAR_RATIO;

    private final MotorEx turretRot;
    private final FlywheelTorqueCompensation torque = new FlywheelTorqueCompensation();
    private double powerLimit = 1.0;
    private double profilePosition, profileVelocity, filteredVelocity;
    private double lastPositionTime = Double.NaN;
    private double flywheelTicksPerSec;
    private double appliedFlywheelCompensation;
    private final PIDFController controller;
    private final MultipleTelemetry telemetry;

    public TurretRotSubsystem(HardwareMap hm, MultipleTelemetry telemetry) {
        turretRot = new MotorEx(hm, "turretRot");
        this.telemetry = telemetry;

        turretRot.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        turretRot.encoder.reset();

        controller = new PIDFController(
                pidfValues.kP,
                pidfValues.kI,
                pidfValues.kD,
                pidfValues.kF
        );
        pidfValues.setLasts();
    }

    public void setPower(double power) {
        double angle = getAngleDegrees();
        double limit = getRotationLimitDegrees();
        double output = Double.isFinite(power) ? Math.max(-powerLimit, Math.min(powerLimit, power)) : 0.0;
        // Apply after PID and compensation, and to manual power as well. Inward motion is allowed.
        if (!Double.isFinite(angle)
                || (angle >= START_ANGLE_DEGREES + limit && output > 0)
                || (angle <= START_ANGLE_DEGREES - limit && output < 0)) {
            output = 0;
            controller.reset();
        }
        turretRot.set(output);
    }

    private double getRotationLimitDegrees() {
        return Double.isFinite(rotationLimitDegrees) ? Math.max(0.0, rotationLimitDegrees) : 0.0;
    }

    private double clampAngle(double angle) {
        double limit = getRotationLimitDegrees();
        return Double.isFinite(angle)
                ? Math.max(START_ANGLE_DEGREES - limit, Math.min(START_ANGLE_DEGREES + limit, angle))
                : START_ANGLE_DEGREES;
    }

    /** Per-instance limit used by the tuning OpMode; normal operation defaults to full range. */
    public void setPowerLimit(double limit) {
        powerLimit = Math.max(0.0, Math.min(1.0, limit));
    }

    public void resetController() {
        controller.reset();
        lastPositionTime = Double.NaN;
    }

    public double getFlywheelAcceleration() {
        return torque.getAcceleration();
    }

    public double getAppliedFlywheelCompensation() {
        return appliedFlywheelCompensation;
    }

    public double getPower() {
        return turretRot.get();
    }

    public double getTicksPerSec() {
        return turretRot.encoder.getRawVelocity();
    }

    /** Returns the unwrapped turret angle in degrees, relative to the startup reference. */
    public double getAngleDegrees() {
        return START_ANGLE_DEGREES + ((turretRot.encoder.getPosition() * 360.0) / TICKS_PER_REV);
    }

    /** Sets a signed angle in degrees and enables PID to turn to and hold that angle. */
    public void turnToAngle(double angleDegrees) {
        targetAngleDegrees = clampAngle(angleDegrees);
        setEnablePID(true);
    }

    public double getTargetAngleDegrees() {
        return targetAngleDegrees;
    }

    public void setEnablePID(boolean enablePID) {
        TurretPosConfig.enablePID = enablePID;
    }

    public boolean getEnablePID() {
        return enablePID;
    }

    private void sendTelemetry() {
        telemetry.addData("Current Angle (deg): ", getAngleDegrees());
        telemetry.addData("Target Angle (deg): ", getTargetAngleDegrees());
        telemetry.addData("Turret rotation limit (+/- deg)", getRotationLimitDegrees());
        telemetry.addData("Is PID controller on: ", getEnablePID());
        telemetry.addData("Flywheel velocity (ticks/s)", flywheelTicksPerSec);
        telemetry.addData("Turret flywheel compensation", appliedFlywheelCompensation);
        telemetry.addData("Flywheel acceleration (ticks/s^2)", torque.getAcceleration());
    }

    @Override
    public void periodic() {
        updatePIDController(controller, pidfValues);
        org.firstinspires.ftc.teamcode.util.PIDUtil.limitIntegralPower(controller, pidfValues.kI, 0.15);

        RobotState robotState = RobotState.getInstance();
        flywheelTicksPerSec = robotState.getFlywheelTicksPerSec();
        torque.update(flywheelTicksPerSec, System.nanoTime() * 1e-9,
                flywheelAccelerationFilterSeconds);
        appliedFlywheelCompensation = enablePID && enableFlywheelCompensation
                ? torque.power(flywheelTicksPerSec, flywheelSpinThresholdTicksPerSec,
                    flywheelCompensationPower, flywheelVelocityGain, flywheelAccelerationGain,
                    flywheelDecelerationGain, maxFlywheelCompensationPower)
                : 0.0;
        Optional<AimSolution> sharedAim = robotState.getAimSolution();
        Pose pose = robotState.getEstimatedPedroPose();
        HiveAim.Cell cell = robotState.getTargetCell();
        double currentAngleDegrees = getAngleDegrees();
        Optional<HiveAim.Solution> solution = sharedAim.map(aim -> aim.solution);

        if (enablePID) {
            if (solveAngle) {
                targetAngleDegrees = getPosToAngle(solution);
            }
            targetAngleDegrees = clampAngle(targetAngleDegrees);
            double errorDegrees = ConversionUtil.wrapAngleDeg(
                    targetAngleDegrees - currentAngleDegrees);
            double goal = currentAngleDegrees + errorDegrees;
            // If the shortest wrapped route leaves the travel range, unwind to the bounded target.
            if (goal < START_ANGLE_DEGREES - getRotationLimitDegrees()
                    || goal > START_ANGLE_DEGREES + getRotationLimitDegrees()) {
                goal = targetAngleDegrees;
            }

            double seconds = System.nanoTime() * 1e-9;
            double dt = seconds - lastPositionTime;
            if (!Double.isFinite(dt) || dt <= 0 || dt > 0.25) {
                profilePosition = currentAngleDegrees; profileVelocity = 0; filteredVelocity = 0; dt = 0;
            }
            lastPositionTime = seconds;
            if (profileSpeedDegreesPerSecond > 0 && profileAccelerationDegreesPerSecond2 > 0) {
                double remaining = goal - profilePosition;
                double desired = Math.copySign(Math.min(profileSpeedDegreesPerSecond,
                        Math.sqrt(2 * profileAccelerationDegreesPerSecond2 * Math.abs(remaining))), remaining);
                double change = profileAccelerationDegreesPerSecond2 * dt;
                profileVelocity += Math.max(-change, Math.min(change, desired - profileVelocity));
                double advance = profileVelocity * dt;
                if (Math.signum(advance) == Math.signum(remaining) && Math.abs(advance) >= Math.abs(remaining)) {
                    profilePosition = goal; profileVelocity = 0;
                } else profilePosition += advance;
            } else { profilePosition = goal; profileVelocity = 0; }
            double boundedProfilePosition = clampAngle(profilePosition);
            if (boundedProfilePosition != profilePosition) {
                profilePosition = boundedProfilePosition;
                profileVelocity = 0;
            }
            double velocity = getTicksPerSec() * 360.0 / TICKS_PER_REV;
            filteredVelocity += dt / (0.05 + dt) * (velocity - filteredVelocity);
            // D uses measured velocity, avoiding derivative kick on setpoint changes.
            controller.setPIDF(pidfValues.kP, pidfValues.kI, 0, 0);
            double pidOut = controller.calculate(currentAngleDegrees, profilePosition)
                    - pidfValues.kD * filteredVelocity;
            setPower(pidOut + appliedFlywheelCompensation);
        } else {
            lastPositionTime = Double.NaN;
            setPower(targetPower);
        }

        sendTelemetry();
        if (showAimDashboard) {
            sendAimDashboard(pose, cell, solution, currentAngleDegrees);
        }
    }

    /** Returns the solved turret angle in degrees, or the existing target if no shot is available. */
    private double getPosToAngle(Optional<HiveAim.Solution> solution) {
        return solution.map(aim -> Units.radiansToDegrees(aim.turretAngle))
                .orElse(getTargetAngleDegrees());
    }

    private void sendAimDashboard(Pose pose, HiveAim.Cell cell,
                                  Optional<HiveAim.Solution> solution, double currentAngleDegrees) {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Turret/Cell", cell == null ? "Alliance not set" : cell.name());
        packet.put("Turret/Pose available", pose != null);
        packet.put("Turret/Solution available", solution.isPresent());
        packet.put("Turret/Current angle (deg)", currentAngleDegrees);
        packet.put("Turret/Target angle (deg)", getTargetAngleDegrees());
        packet.put("Turret/Flywheel velocity (ticks/s)", flywheelTicksPerSec);
        packet.put("Turret/Flywheel compensation", appliedFlywheelCompensation);
        packet.put("Turret/Motor power", getPower());
        packet.put("Turret/PID enabled", enablePID);
        packet.put("Turret/Auto aim enabled", solveAngle);
        if (solution.isPresent()) {
            HiveAim.Solution aim = solution.get();
            packet.put("Turret/Solved angle (deg)", Units.radiansToDegrees(aim.turretAngle));
            packet.put("Turret/Heading tolerance (deg)", Units.radiansToDegrees(aim.headingTolerance));
        }

        // With no pose, draw just the hive outlines; no aiming line is available.
        HiveAimDashboard.draw(packet.fieldOverlay(),
                pose == null ? 0.0 : pose.x(),
                pose == null ? 0.0 : pose.y(), solution);
        DrivetrainLocalizer.appendEstimatedRobot(packet, pose);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }
}
