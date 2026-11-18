package org.firstinspires.ftc.teamcode.util;

import com.seattlesolvers.solverslib.controller.PIDFController;

public class PIDUtil {
    /** Bound the integral contribution in power units rather than raw RPM-seconds / degree-seconds. */
    public static void limitIntegralPower(PIDFController controller, double kI, double power) {
        double bound = kI > 0.0 ? Math.max(0.0, power) / kI : 1.0;
        controller.integrationControl.setIntegrationBounds(-bound, bound);
    }

    public static void updatePIDController (PIDFController controller, PIDFValues values) {
        if (values.hasChanged()) {
            controller.setPIDF(
                    values.kP,
                    values.kI,
                    values.kD,
                    values.kF
            );
            // Clear accumulated history once when gains change, not on every loop.
            controller.reset();
            values.setLasts();
        }
    }
}
