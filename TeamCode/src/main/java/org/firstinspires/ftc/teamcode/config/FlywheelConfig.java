package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.RilLib.Math.Interpolation.InterpolatingTreeMap;
import org.firstinspires.ftc.teamcode.util.PIDFValues;

@Config
public class FlywheelConfig {
    public static double targetRPM = 0.0;
    public static double targetPower = 0.0;
    public static boolean enablePID = true;
    public static boolean setByDistance = false;
    // Zero preserves immediate setpoints; the autotuner proposes a measured ramp rate.
    public static double targetRampRPMPerSecond = 0.0;

    public static PIDFValues pidfValues = new PIDFValues(
            0.000685123, 0.0, 0.0000275405, 0.00037
    );
    // 0.006, 0.0, 0.0, 0.0004

    public static boolean REFRESH_TABLE = false;

    public static double[][] FLYWHEEL_TABLE = {
            {0, 2000},
            {25, 2300},
            {50, 2600},
            {75, 2900},
            {100, 3200},
            {125, 3500},
            {150, 3800},
            {175, 4100},
            {200, 4400}
    };

}
