package org.firstinspires.ftc.teamcode.util.aim;

import com.acmerobotics.dashboard.canvas.Canvas;

import static org.firstinspires.ftc.teamcode.util.DashboardCoordinates.toDashboardX;
import static org.firstinspires.ftc.teamcode.util.DashboardCoordinates.toDashboardY;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Optional;

/** Draws the Hive model on FTC Dashboard. Use the same package as HiveAim. */
public final class HiveAimDashboard {
    private static final EnumMap<HiveAim.Cell, List<HiveAim.Wall>> WALLS =
            new EnumMap<>(HiveAim.Cell.class);

    static {
        for (HiveAim.Cell cell : HiveAim.Cell.values()) {
            List<HiveAim.Wall> walls = new ArrayList<>();
            HiveAim.addWalls(walls, cell, 0.0);
            WALLS.put(cell, walls);
        }
    }

    private HiveAimDashboard() {}

    /**
     * Draws all four hive outlines and, when present, the line to the solved aim point.
     * Pass Pedro Pathing field coordinates in inches and the solution from the same pose.
     * Use a field overlay in FTC Dashboard's default field frame.
     */
    public static void draw(Canvas overlay, double robotX, double robotY,
            Optional<HiveAim.Solution> solution) {
        overlay.setStrokeWidth(1);
        for (HiveAim.Cell cell : HiveAim.Cell.values()) {
            boolean red = cell == HiveAim.Cell.RED_NORTH || cell == HiveAim.Cell.RED_SOUTH;
            overlay.setStroke(red ? "#ef4444" : "#3b82f6");
            for (HiveAim.Wall wall : WALLS.get(cell)) {
                // Rotating the rectangle into the FTC frame swaps width and height.
                overlay.strokeRect(toDashboardX(wall.low), toDashboardY(wall.right),
                        wall.high - wall.low, wall.right - wall.left);
            }
        }

        if (solution.isPresent()) {
            HiveAim.Solution aim = solution.get();
            double aimX = toDashboardX(aim.aimY);
            double aimY = toDashboardY(aim.aimX);
            overlay.setStroke("#22c55e").setStrokeWidth(2);
            overlay.strokeLine(toDashboardX(robotY), toDashboardY(robotX), aimX, aimY);
            overlay.strokeCircle(aimX, aimY, 1.0);
        }
    }

}
