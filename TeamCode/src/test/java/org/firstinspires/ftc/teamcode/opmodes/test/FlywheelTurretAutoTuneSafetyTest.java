package org.firstinspires.ftc.teamcode.opmodes.test;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

class FlywheelTurretAutoTuneSafetyTest {
    @Test
    void passiveReverseRotationDuringTurretSweepDoesNotAbortTheTrial() {
        // A turret reversal can back-drive the unpowered flywheel encoder.
        for (double rpm : new double[]{0, 80, -80, -200, 0}) {
            assertNull(FlywheelTurretAutoTune.flywheelRPMStopReason(rpm, 2500, 0));
        }
    }

    @Test
    void reversedFeedbackStillAbortsWhenFlywheelIsDriven() {
        assertTrue(FlywheelTurretAutoTune.flywheelRPMStopReason(-80, 2500, 0.2)
                .contains("encoder direction"));
        assertNull(FlywheelTurretAutoTune.flywheelRPMStopReason(-30, 2500, 0.2));
        assertNull(FlywheelTurretAutoTune.flywheelRPMStopReason(800, 2500, 0.2));
    }

    @Test
    void overspeedAbortsInEitherDirectionEvenWithoutPower() {
        for (double power : new double[]{0, 0.2}) {
            for (double rpm : new double[]{2501, -2501}) {
                assertTrue(FlywheelTurretAutoTune.flywheelRPMStopReason(rpm, 2500, power)
                        .contains("RPM limit"));
            }
        }
    }
}
