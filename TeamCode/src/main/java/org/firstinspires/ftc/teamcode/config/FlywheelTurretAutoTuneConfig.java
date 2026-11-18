package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.util.tuning.FlywheelTurretTuning;

@Config
public final class FlywheelTurretAutoTuneConfig {
    /** Internal names only; Dashboard exposes a plain integer, avoiding enum selection controls. */
    public enum Action {
        NONE(0), RUN_ALL(1), TUNE_TURRET(2), TUNE_FLYWHEEL(3), TUNE_COMPENSATION(4),
        VERIFY(5), TEST(6), APPLY(7), SAVE(8), LOAD(9), STOP(10), INVALID(-1);

        public final int requestCode;

        Action(int requestCode) {
            this.requestCode = requestCode;
        }

        public static Action fromRequest(int code) {
            for (Action action : values()) {
                if (action.requestCode == code) return action;
            }
            return INVALID;
        }
    }

    // Save a changed number after START to run once. The OpMode never overwrites this field.
    // To repeat a number, save 0 first, then the desired number. Gamepad A runs all directly.
    // 1=all, 2=turret PID, 3=flywheel PIDF, 4=compensation, 5=verify,
    // 6=test, 7=apply, 8=save results, 9=load results, 10=stop.
    public static volatile int REQUEST = 0;
    // Keep this instance: Dashboard's nested field providers retain a reference to it.
    public static FlywheelTurretTuning RESULT = new FlywheelTurretTuning();

    // Copied and validated once per command; changing limits during a run has no effect.
    public static double MAX_RPM = 3000;
    public static double FLYWHEEL_POWER_LIMIT = 0.85;
    public static double TURRET_POWER_LIMIT = 0.40;
    public static double TURRET_STEP_DEGREES = 20;
    public static double MAX_TURRET_ERROR_DEGREES = 60;
    public static double RAMP_RPM_PER_SECOND = 600;
    // Zero derives the flywheel search center from measured kF / uses the current turret kP.
    // Search floors; raise to exclude gains already known to be too weak.
    public static double TUNING_MIN_RPM = 1800;
    public static double TUNING_MAX_RPM = 2250;
    public static double FLYWHEEL_MIN_P = 0.0001;
    public static double TURRET_MIN_P = 0.001;
    public static double FLYWHEEL_P_SEED = 0;
    public static double TURRET_P_SEED = 0;
    public static double HOLD_SECONDS = 3;
    public static double STEADY_WINDOW_SECONDS = 1;
    public static double COAST_TIMEOUT_SECONDS = 40;
    public static double FLYWHEEL_ACCEPTABLE_ERROR_RPM = 50;
    public static double FLYWHEEL_PREFERRED_ERROR_RPM = 20;
    public static double TURRET_ACCEPTABLE_ERROR_DEGREES = 0.9;
    // Zero rejects any measured crossing. Increase only to explicitly allow encoder noise.
    public static double FLYWHEEL_OVERSHOOT_ALLOWANCE_RPM = 20;
    public static double TURRET_OVERSHOOT_ALLOWANCE_DEGREES = 720.0 / org.firstinspires.ftc.teamcode.subsystems.TurretRotSubsystem.TICKS_PER_REV;
    public static double TEST_RPM = 1900;
    public static double TEST_ANGLE_DEGREES = 0;
    public static double TEST_SECONDS = 10;

    private FlywheelTurretAutoTuneConfig() { }
}
