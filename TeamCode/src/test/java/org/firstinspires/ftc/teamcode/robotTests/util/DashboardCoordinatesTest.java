package org.firstinspires.ftc.teamcode.robotTests.util;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.util.DashboardCoordinates;
import org.junit.jupiter.api.Test;

class DashboardCoordinatesTest {
    @Test
    void mapsCenterAndFieldCorners() {
        checkPosition(72, 72, 0, 0);
        checkPosition(0, 0, -72, 72);
        checkPosition(144, 0, -72, -72);
        checkPosition(0, 144, 72, 72);
        checkPosition(144, 144, 72, -72);
        // Surveyed pose near the bottom of the BioBuzz image, not the opposite edge.
        checkPosition(80, 9, -63, -8);
        assertEquals(0.0, DashboardCoordinates.toDashboard(
                new Pose(80, 9, Math.PI / 2)).heading(), 1e-9);
    }

    @Test
    void headingMatchesTransformedForwardDirection() {
        for (double heading : new double[]{0, Math.PI / 2, Math.PI, -Math.PI / 2}) {
            Pose original = new Pose(80, 9, heading);
            double originalHeading = original.heading();
            Pose drawing = DashboardCoordinates.toDashboard(original);
            Pose tip = DashboardCoordinates.toDashboard(new Pose(
                    original.x() + Math.cos(heading),
                    original.y() + Math.sin(heading), heading));
            assertEquals(Math.cos(drawing.heading()), tip.x() - drawing.x(), 1e-9);
            assertEquals(Math.sin(drawing.heading()), tip.y() - drawing.y(), 1e-9);
            assertEquals(originalHeading, original.heading(), 1e-9);
            assertEquals(80, original.x(), 1e-9);
            assertEquals(9, original.y(), 1e-9);
        }
    }

    private void checkPosition(double x, double y, double expectedX, double expectedY) {
        Pose drawing = DashboardCoordinates.toDashboard(new Pose(x, y, 0));
        assertEquals(expectedX, drawing.x(), 1e-9);
        assertEquals(expectedY, drawing.y(), 1e-9);
    }
}
