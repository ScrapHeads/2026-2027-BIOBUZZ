package org.firstinspires.ftc.teamcode.robotTests.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import com.seattlesolvers.solverslib.controller.PIDFController;
import org.firstinspires.ftc.teamcode.util.PIDUtil;
import org.junit.jupiter.api.Test;

class PIDIntegralLimitTest {
    @Test
    void integralContributionUsesPowerBoundsForSmallRpmGains() {
        PIDFController controller = new PIDFController(0, 0.0001, 0, 0);
        PIDUtil.limitIntegralPower(controller, 0.0001, 0.15);
        assertEquals(-1500, controller.integrationControl.getMinIntegral(), 1e-9);
        assertEquals(1500, controller.integrationControl.getMaxIntegral(), 1e-9);
        PIDUtil.limitIntegralPower(controller, 0, 0.15);
        assertEquals(-1, controller.integrationControl.getMinIntegral());
        assertEquals(1, controller.integrationControl.getMaxIntegral());
    }
}
