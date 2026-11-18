package org.firstinspires.ftc.teamcode.robotTests.util;

import static org.junit.jupiter.api.Assertions.*;
import com.google.gson.Gson;
import org.firstinspires.ftc.teamcode.config.FlywheelConfig;
import org.firstinspires.ftc.teamcode.config.TurretPosConfig;
import org.firstinspires.ftc.teamcode.util.tuning.FlywheelTurretTuning;
import org.junit.jupiter.api.Test;

class FlywheelTurretTuningTest {
    @Test
    void savedProposalRoundTripsAndRemainsIsolatedUntilApplied() {
        FlywheelTurretTuning original = FlywheelTurretTuning.capture();
        try {
            FlywheelTurretTuning proposal = original.copy();
            proposal.flywheelP = 0.0005;
            proposal.turretP = 0.025;
            proposal.turretProfileSpeed = 30;
            proposal.turretProfileAcceleration = 60;
            proposal.accelerationGain = -0.0001;
            proposal.decelerationGain = -0.0002;
            proposal.rampRPMPerSecond = 600;
            FlywheelTurretTuning loaded = FlywheelTurretTuning.fromSavedJson(new Gson().toJson(proposal));
            assertEquals(original.flywheelP, FlywheelConfig.pidfValues.kP);
            assertEquals(original.accelerationGain, TurretPosConfig.flywheelAccelerationGain);
            assertEquals(-0.0002, loaded.decelerationGain);
            loaded.apply();
            assertEquals(0.0005, FlywheelConfig.pidfValues.kP);
            assertEquals(0.025, TurretPosConfig.pidfValues.kP);
            assertEquals(30, TurretPosConfig.profileSpeedDegreesPerSecond);
            assertEquals(60, TurretPosConfig.profileAccelerationDegreesPerSecond2);
            assertEquals(30, loaded.copy().turretProfileSpeed);
            assertEquals(-0.0001, TurretPosConfig.flywheelAccelerationGain);
            assertEquals(600, FlywheelConfig.targetRampRPMPerSecond);
            proposal.flywheelP = 0.5;
            assertEquals(0.0005, loaded.flywheelP);
        } finally {
            original.apply();
        }
    }

    @Test
    void rejectsPartialCorruptAndIncompatibleSavedResults() {
        assertThrows(IllegalArgumentException.class, () -> FlywheelTurretTuning.fromSavedJson("{}"));
        assertThrows(IllegalArgumentException.class, () -> FlywheelTurretTuning.fromSavedJson("null"));
        Gson gson = new Gson();
        FlywheelTurretTuning r = FlywheelTurretTuning.capture();
        r.schemaVersion = 2;
        assertThrows(IllegalArgumentException.class, () -> FlywheelTurretTuning.fromSavedJson(gson.toJson(r)));
        r.schemaVersion = 1;
        r.flywheelP = -1;
        assertThrows(IllegalArgumentException.class, () -> FlywheelTurretTuning.fromSavedJson(gson.toJson(r)));
    }

    @Test
    void invalidManualProposalCannotPartiallyChangeLiveSettings() {
        FlywheelTurretTuning before = FlywheelTurretTuning.capture();
        FlywheelTurretTuning invalid = before.copy();
        invalid.flywheelP = 0.7;
        invalid.accelerationGain = Double.NaN;
        assertThrows(IllegalArgumentException.class, invalid::apply);
        assertEquals(before.flywheelP, FlywheelConfig.pidfValues.kP);
        invalid = before.copy();
        invalid.accelerationFilterSeconds = 0;
        assertThrows(IllegalArgumentException.class, invalid::validate);
    }
}
