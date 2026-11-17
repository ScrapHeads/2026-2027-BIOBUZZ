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
    private final MotorEx flywheel;
    private final PIDFController controller;
    private final MultipleTelemetry telemetry;

    private final FlywheelInterpolation flywheelInterpolator;

    public static final double MOTOR_TPR = 28;

    public static final double GEAR_RATIO = 9.0/11.0;

    public static final double TICKS_PER_REV = MOTOR_TPR / GEAR_RATIO;

    public FlyWheelSubsystem(HardwareMap hm, MultipleTelemetry telemetry) {
        flywheel = new MotorEx(hm, "flywheel");

        flywheelInterpolator = new FlywheelInterpolation();

        this.telemetry = telemetry;

        flywheel.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        flywheel.encoder.reset();
        RobotState.getInstance().setFlywheelTicksPerSec(0.0);

        controller = new PIDFController(
                pidfValues.kP,
                pidfValues.kI,
                pidfValues.kD,
                pidfValues.kF
        );

        pidfValues.setLasts();

        targetRPM = 585;
        enablePID = true;
    }

    public void setPower(double power) {
        flywheel.set(power);
//        flywheel.set(Math.max(-1.0, Math.min(1.0, power)));
    }

    public double getPower () {
        return flywheel.get();
    }

    public double getTicksPerSec() { return flywheel.encoder.getRawVelocity(); }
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
        // An unavailable shot must not reuse the RPM from a previous target.
        if (!Double.isFinite(distanceCm) || distanceCm < 0.0) {
            setTargetRPM(0.0);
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
                .map(aim -> aim.distanceCm - CENTER_TO_FRONT_OFFSET_CM)
                .orElse(Double.NaN);
    }

    private void sendTelemetry () {
        telemetry.addData("Current RPM: ", getRPM());
        telemetry.addData("Is PID controller on: ", getEnablePID());
    }

    @Override
    public void periodic () {
        // Publish measured rotation even with PID disabled, including flywheel coast-down.
        RobotState.getInstance().setFlywheelTicksPerSec(getTicksPerSec());
        updatePIDController(controller, pidfValues);

        if (enablePID) {
            if (setByDistance) {
                calcTargetRPM(getDistance());
            }
            double pidOut = controller.calculate(getRPM(), targetRPM);
            pidOut = pidOut > 0 ? pidOut : 0;
            setPower(pidOut);
        } else {
            setPower(targetPower);
        }

        sendTelemetry();
    }
}
