package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

@Config
public class VisionConstants {
    // Live Dashboard toggle: apply new vision position/heading corrections to localization.
    // Disabling preserves prior corrections and keeps hive detection/target selection running.
    public static boolean ENABLE_VISION_POS_CORRECTION = true;
    public static final int APRIL_TAG_PIPELINE = 0;
    public static final int GAME_ELEMENT_TRACKER_PIPELINE = 3;
    public static final int START_PIPELINE = 0;

    // Measured mount relative to the robot localization origin: +X forward, +Y left, +Z up.
    public static final double CAMERA_X_IN = 4.7;
    public static final double CAMERA_Y_IN = 0.0;
    public static final double CAMERA_HEIGHT_IN = 15.0;
    // this camera points 45 degrees upward.
    public static final double CAMERA_PITCH_DEG = 45.0;
    // Positive yaw turns the camera left (counterclockwise).
    public static final double CAMERA_YAW_DEG = 0.0;

    // Indices within each [id, fieldX_m, fieldY_m, confidence] Python output slot.
    public static final int VALUES_PER_ELEMENT = 4;
    public static final int ID_OFFSET = 0;
    public static final int X_OFFSET = 1;
    public static final int Y_OFFSET = 2;
    public static final int CONFIDENCE_OFFSET = 3;
    public static final int EMPTY_ID = -1;
}
