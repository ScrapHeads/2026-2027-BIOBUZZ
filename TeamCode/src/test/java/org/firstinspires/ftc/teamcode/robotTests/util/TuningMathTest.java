package org.firstinspires.ftc.teamcode.robotTests.util;

import static org.junit.jupiter.api.Assertions.*;
import org.firstinspires.ftc.teamcode.util.tuning.TuningMath.Fit;
import org.firstinspires.ftc.teamcode.util.tuning.TuningMath.Metrics;
import org.firstinspires.ftc.teamcode.util.tuning.TuningMath.SpeedWindow;
import org.junit.jupiter.api.Test;

class TuningMathTest {
    @Test
    void identifiesSpeedDependentHoldingAndSignedAccelerationResiduals() {
        Fit steady = new Fit();
        for (double speed : new double[]{300, 700, 1100, 1400}) {
            steady.add(speed, -0.07 - 0.00002 * speed);
        }
        assertTrue(steady.supportsSlope());
        assertEquals(-0.07, steady.intercept(), 1e-9);
        assertEquals(-0.00002, steady.slope(), 1e-9);
        Fit up = new Fit();
        Fit down = new Fit();
        for (int i = 1; i <= 100; i++) {
            double a = 100 + i;
            up.add(a, -0.0001 * a);
            down.add(-a, 0.0002 * a);
        }
        assertEquals(-0.0001, up.throughOrigin(), 1e-9);
        assertEquals(-0.0002, down.throughOrigin(), 1e-9);
    }

    @Test
    void keepsConstantHoldingWhenSpeedDoesNotExplainPower() {
        Fit constant = new Fit();
        for (double speed : new double[]{300, 700, 1100}) constant.add(speed, -0.08);
        assertFalse(constant.supportsSlope());
        assertEquals(-0.08, constant.mean(), 1e-9);
    }

    @Test
    void insufficientExcitationCannotProduceSuccessfulFit() {
        Fit noSamples = new Fit();
        assertThrows(IllegalStateException.class, noSamples::throughOrigin);
        Fit sameSpeed = new Fit();
        for (int i = 0; i < 10; i++) sameSpeed.add(100, -0.08);
        assertThrows(IllegalStateException.class, sameSpeed::slope);
        assertThrows(IllegalArgumentException.class, () -> sameSpeed.add(Double.NaN, 0));
    }

    @Test
    void rejectsOvershootInBothDirectionsAndInsufficientSteadyData() {
        Metrics up = new Metrics();
        up.add(999, 1000, 1, true);
        assertFalse(up.passes(20, 0)); // one sample cannot certify a plateau
        for (int i = 0; i < 20; i++) up.add(999, 1000, 1, true);
        assertTrue(up.passes(20, 0));
        up.add(1000.1, 1000, 1, false);
        assertFalse(up.passes(20, 0));

        Metrics down = new Metrics();
        for (int i = 0; i < 20; i++) down.add(501, 500, -1, true);
        assertTrue(down.passes(20, 0));
        down.add(499.9, 500, -1, false);
        assertFalse(down.passes(20, 0));
    }

    @Test
    void usesWorstSteadyErrorRatherThanAnAverageThatHidesSpikes() {
        Metrics m = new Metrics();
        for (int i = 0; i < 100; i++) m.add(1000, 1000, 1, true);
        m.add(940, 1000, 1, true);
        assertTrue(m.rms() < 20);
        assertFalse(m.passes(50, 0));
    }

    @Test
    public void screeningRequiresContinuousInBandTime() {
        SpeedWindow window = new SpeedWindow();
        for (int i = 0; i < 10; i++) assertFalse(window.record(i * 0.01, 0, 10, false, 0.5));
        assertFalse(window.record(0.45, 11, 10, false, 0.5));
        for (int i = 0; i < 10; i++) assertFalse(window.record(0.5 + i * 0.01, 0, 10, false, 0.5));
        assertTrue(window.record(1.0, 0, 10, false, 0.5));
    }

    @Test
    public void screeningReportsOnlyContinuousUnderSpeedSaturation() {
        SpeedWindow window = new SpeedWindow();
        assertFalse(window.powerLimited());
        window.record(0, -20, 10, true, 0.5);
        assertTrue(window.powerLimited());
        window.record(0.1, -20, 10, false, 0.5);
        window.record(0.2, -20, 10, true, 0.5);
        assertFalse(window.powerLimited());
    }
}
