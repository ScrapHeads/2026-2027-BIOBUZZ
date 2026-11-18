package org.firstinspires.ftc.teamcode.opmodes.test;

import static org.junit.jupiter.api.Assertions.*;
import static org.firstinspires.ftc.teamcode.config.FlywheelTurretAutoTuneConfig.*;
import org.junit.jupiter.api.Test;

class FlywheelTurretAutoTuneOptionsTest {
    private double savedMaxRPM;
    @org.junit.jupiter.api.BeforeEach
    void useValidRpmLimit() { savedMaxRPM = MAX_RPM; MAX_RPM = 2500; }
    @org.junit.jupiter.api.AfterEach
    void restoreRpmLimit() { MAX_RPM = savedMaxRPM; }
    @Test
    void invalidManualTestSettingsDoNotBlockRunAllOrIndividualStages() {
        double oldRPM = TEST_RPM, oldAngle = TEST_ANGLE_DEGREES, oldSeconds = TEST_SECONDS;
        try {
            TEST_RPM = 99999;
            TEST_ANGLE_DEGREES = Double.NaN;
            TEST_SECONDS = -1;
            for (Action command : new Action[]{Action.RUN_ALL, Action.TUNE_TURRET,
                    Action.TUNE_FLYWHEEL, Action.TUNE_COMPENSATION, Action.VERIFY}) {
                assertDoesNotThrow(() -> new FlywheelTurretAutoTune.Options(command));
            }
            IllegalArgumentException error = assertThrows(IllegalArgumentException.class,
                    () -> new FlywheelTurretAutoTune.Options(Action.TEST));
            assertTrue(error.getMessage().contains("TEST_RPM"));
        } finally {
            TEST_RPM = oldRPM;
            TEST_ANGLE_DEGREES = oldAngle;
            TEST_SECONDS = oldSeconds;
        }
    }

    @Test
    void lowerRpmLimitDoesNotMakeUnrelatedDefaultManualTargetBlockFullTune() {
        double oldMax = MAX_RPM;
        try {
            MAX_RPM = 2500;
            assertDoesNotThrow(() -> new FlywheelTurretAutoTune.Options(Action.RUN_ALL));
        } finally {
            MAX_RPM = oldMax;
        }
    }
    @Test
    void independentMinimumGainsAreFrozenAndInvalidBoundsRejected() {
        double fly = FLYWHEEL_MIN_P, turret = TURRET_MIN_P;
        try {
            FLYWHEEL_MIN_P = 0.0002; TURRET_MIN_P = 0.02;
            FlywheelTurretAutoTune.Options options = new FlywheelTurretAutoTune.Options(Action.RUN_ALL);
            FLYWHEEL_MIN_P = 0.001; TURRET_MIN_P = 0.03;
            assertEquals(0.0002, options.flyMinP);
            assertEquals(0.02, options.turretMinP);
            for (double invalid : new double[]{0, -1, Double.NaN, Double.POSITIVE_INFINITY, 1.01}) {
                FLYWHEEL_MIN_P = invalid;
                assertThrows(IllegalArgumentException.class, () -> new FlywheelTurretAutoTune.Options(Action.RUN_ALL));
                FLYWHEEL_MIN_P = fly;
                TURRET_MIN_P = invalid;
                assertThrows(IllegalArgumentException.class, () -> new FlywheelTurretAutoTune.Options(Action.RUN_ALL));
                TURRET_MIN_P = turret;
            }
        } finally { FLYWHEEL_MIN_P = fly; TURRET_MIN_P = turret; }
    }
    @Test
    void tuningTargetsUseRequestedRangeAndRespectSpeedLimit() {
        double low=TUNING_MIN_RPM, high=TUNING_MAX_RPM;
        try {
            TUNING_MIN_RPM=1800; TUNING_MAX_RPM=2250;
            FlywheelTurretAutoTune.Options o=new FlywheelTurretAutoTune.Options(Action.RUN_ALL);
            assertEquals(1800,o.tuningRPM(0)); assertEquals(2025,o.tuningRPM(0.5));
            assertEquals(2250,o.tuningRPM(1));
            TUNING_MAX_RPM=2400;
            assertThrows(IllegalArgumentException.class,()->new FlywheelTurretAutoTune.Options(Action.RUN_ALL));
        } finally { TUNING_MIN_RPM=low; TUNING_MAX_RPM=high; }
    }
}
