package org.firstinspires.ftc.teamcode.robotTests.util;

import static org.junit.jupiter.api.Assertions.*;
import org.firstinspires.ftc.teamcode.util.FlywheelTorqueCompensation;
import org.junit.jupiter.api.Test;

class FlywheelTorqueCompensationTest {
    @Test
    void opposesSpinUpAndSlowdownWithIndependentlyIdentifiedGains() {
        FlywheelTorqueCompensation model = new FlywheelTorqueCompensation();
        model.update(100, 1.0, 0);
        model.update(200, 1.1, 0);
        assertEquals(1000, model.getAcceleration(), 1e-8);
        assertEquals(-0.18, model.power(200, 5, -0.08, 0, -0.0001, -0.0002, 1), 1e-8);
        model.update(150, 1.2, 0);
        assertEquals(-500, model.getAcceleration(), 1e-8);
        assertEquals(0.02, model.power(150, 5, -0.08, 0, -0.0001, -0.0002, 1), 1e-8);
    }

    @Test
    void constantSpeedRetainsHoldingPowerAndOptionalSpeedTerm() {
        FlywheelTorqueCompensation model = new FlywheelTorqueCompensation();
        model.update(500, 1, 0.1);
        model.update(500, 1.1, 0.1);
        assertEquals(-0.08, model.power(500, 5, -0.08, 0, -1, -1, 0.5), 1e-9);
        assertEquals(-0.13, model.power(500, 5, -0.08, -0.0001, -1, -1, 0.5), 1e-9);
        assertEquals(0, model.power(0, 5, -0.08, -0.0001, -1, -1, 0.5));
    }

    @Test
    void filtersEncoderNoiseAndSuppressesKickAfterPauseOrReset() {
        FlywheelTorqueCompensation model = new FlywheelTorqueCompensation();
        model.update(0, 1, 0.1);
        model.update(100, 1.1, 0.1);
        assertEquals(500, model.getAcceleration(), 1e-8);
        model.update(300, 2.0, 0.1);
        assertEquals(0, model.getAcceleration());
        model.reset();
        model.update(2000, 2.1, 0.1);
        assertEquals(0, model.getAcceleration());
        model.update(Double.NaN, 2.2, 0.1);
        assertEquals(0, model.getAcceleration());
        model.update(1000, 2.3, 0.1);
        assertEquals(0, model.getAcceleration());
    }

    @Test
    void limitsAccelerationSpikesAndRejectsInvalidPower() {
        FlywheelTorqueCompensation model = new FlywheelTorqueCompensation();
        model.update(0, 0, 0);
        model.update(1000, 0.01, 0);
        assertEquals(-0.3, model.power(1000, 5, 0, 0, -1, -1, 0.3));
        assertEquals(0, model.power(1000, 5, Double.NaN, 0, 0, 0, 0.3));
    }
}
