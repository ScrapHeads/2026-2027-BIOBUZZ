package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

/** Display-only conversion from Pedro inches/radians to Dashboard over the BioBuzz field image. */
public final class DashboardCoordinates {
    private static final double FIELD_CENTER_IN = 72.0;

    private DashboardCoordinates() {}

    public static double toDashboardX(double pedroY) {
        return pedroY - FIELD_CENTER_IN;
    }

    public static double toDashboardY(double pedroX) {
        return FIELD_CENTER_IN - pedroX;
    }

    /** Returns drawing coordinates only; do not feed this pose back into localization. */
    public static Pose toDashboard(Pose pedroPose) {
        return new Pose(toDashboardX(pedroPose.y()), toDashboardY(pedroPose.x()),
                pedroPose.heading() - Math.PI / 2.0);
    }
}
