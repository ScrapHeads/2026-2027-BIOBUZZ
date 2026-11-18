package org.firstinspires.ftc.teamcode.opmodes.test;

import static org.junit.jupiter.api.Assertions.*;
import static org.firstinspires.ftc.teamcode.config.FlywheelTurretAutoTuneConfig.*;
import org.junit.jupiter.api.Test;

class FlywheelTurretAutoTuneOptionsTest {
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
            MAX_RPM = 1500;
            assertDoesNotThrow(() -> new FlywheelTurretAutoTune.Options(Action.RUN_ALL));
        } finally {
            MAX_RPM = oldMax;
        }
    }
}
