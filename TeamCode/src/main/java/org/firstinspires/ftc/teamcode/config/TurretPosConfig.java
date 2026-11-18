package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.util.PIDFValues;

@Config
public class TurretPosConfig {
    // Target turret angle in degrees, using the subsystem's startup reference.
    public static double targetAngleDegrees = 0;
    public static double targetPower = 0;

    public static boolean enablePID = false;
    public static boolean solveAngle = false;

    public static boolean enableFlywheelCompensation = true;
    // TODO: Tune the signed holding power that opposes the flywheel's normal rotation.
    public static double flywheelCompensationPower = -0.08;
    // Signed power per motor tick/s and tick/s^2, identified by FlywheelTurretAutoTune.
    public static double flywheelVelocityGain = 0.0;
    public static double flywheelAccelerationGain = 0.0;
    public static double flywheelDecelerationGain = 0.0;
    public static double flywheelAccelerationFilterSeconds = 0.10;
    public static double maxFlywheelCompensationPower = 0.5;
    // TODO: Tune the minimum measured flywheel encoder speed that enables compensation.
    public static double flywheelSpinThresholdTicksPerSec = 5.0;
    // Show hive outlines and the solved shot on the FTC Dashboard field overlay.
    public static boolean showAimDashboard = true;

    // TODO: Tune turret PIDF gains with the position error measured in degrees.
    public static PIDFValues pidfValues = new PIDFValues(
            0.031, 0.0, 0.001, 0.0
    );
}
