package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.RilLib.Math.Interpolation.InterpolatingTreeMap;
import org.firstinspires.ftc.teamcode.util.PIDFValues;

@Config
public class FlywheelConfig {
    public static double targetRPM = 0.0;
    public static double targetPower = 0.0;
    public static boolean enablePID = true;
    public static boolean setByDistance = true;
    // Zero preserves immediate setpoints; the autotuner proposes a measured ramp rate.
    public static double targetRampRPMPerSecond = 0.0;

    public static PIDFValues pidfValues = new PIDFValues(
            0.0080, 0.0, 0.00012, 0.0001
    );
    // 0.006, 0.0, 0.0, 0.0004

    public static boolean REFRESH_TABLE = false;

    public static double LOWEST_RPM = 3035;

    public static double[][] FLYWHEEL_TABLE = {
            {120, 3035},
            {139, 3125},
            {150, 3220},
            {170, 3300},
            {185, 3400},
            {200, 3520},
    };

}
