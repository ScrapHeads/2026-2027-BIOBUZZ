package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.util.PIDFValues;

@Config
public class TurretPosConfig {
    // Target turret angle in degrees, using the subsystem's startup reference.
    public static double targetAngleDegrees = 0;
    // Maximum travel in either direction from the startup angle. TODO: Set the physical limit.
    public static double rotationLimitDegrees = 190;
    public static double targetPower = 0;
    public static double profileSpeedDegreesPerSecond = 0;
    public static double profileAccelerationDegreesPerSecond2 = 60;

    public static boolean enablePID = true;
    public static boolean solveAngle = true;

    public static boolean enableFlywheelCompensation = false;
    // TODO: Tune the signed holding power that opposes the flywheel's normal rotation.
    public static double flywheelCompensationPower = -0.08;
    // Signed power per flywheel encoder count/s and count/s^2, identified by FlywheelTurretAutoTune.
    public static double flywheelVelocityGain = 0.0;
    public static double flywheelAccelerationGain = 0.0;
    public static double flywheelDecelerationGain = 0.0;
    public static double flywheelAccelerationFilterSeconds = 0.10;
    public static double maxFlywheelCompensationPower = 0.5;
    // TODO: Tune the minimum measured flywheel encoder speed that enables compensation.
    // About 8.8 encoder-shaft RPM, or 10.7 output RPM.
    public static double flywheelSpinThresholdTicksPerSec = 1200.0;
    // Show hive outlines and the solved shot on the FTC Dashboard field overlay.
    public static boolean showAimDashboard = true;

    // TODO: Tune turret PIDF gains with the position error measured in degrees.
    public static PIDFValues pidfValues = new PIDFValues(
            0.025, 0.02, 0.001, 0.0
    );

    //kp: 0.08912500000000001
}
