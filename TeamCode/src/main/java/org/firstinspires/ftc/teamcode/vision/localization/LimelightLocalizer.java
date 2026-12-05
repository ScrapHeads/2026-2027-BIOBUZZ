package org.firstinspires.ftc.teamcode.vision.localization;

import org.firstinspires.ftc.teamcode.RilLib.Math.Geometry.Pose2d;
import org.firstinspires.ftc.teamcode.RilLib.Math.Geometry.Pose3d;
import org.firstinspires.ftc.teamcode.RilLib.Math.Geometry.Rotation2d;
import org.firstinspires.ftc.teamcode.RilLib.Math.VecBuilder;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.HiveLocalizationConfig;
import org.firstinspires.ftc.teamcode.config.VisionConstants;
import org.firstinspires.ftc.teamcode.config.HiveLocalizationConfig.Parameters;

import java.util.Locale;
import java.util.Optional;

/** Upstream MT1 correction and gates; RobotState remains the only pose estimator. */
public final class LimelightLocalizer {
    public enum Status { NO_FRAME, DISABLED, POSE_CORRECTION_DISABLED, CONFIGURATION, DUPLICATE, CLOCK_RESTART, STALE,
        INVALID_FRAME, WRONG_PIPELINE, WRONG_HIVE, NON_TARGET_HIVE, ANGLE_REJECTED, NO_HISTORY, OUTLIER, ACCEPTED }

    /** Immutable snapshot; camera time is an identity token, not a local timestamp. */
    public static final class Frame {
        public final double cameraTime, readTime, captureMs, processingMs, averageDistance;
        public final long readWallMs, receiptWallMs;
        public final int pipeline, tagCount;
        public final boolean valid;
        public final Pose3d rawPose;
        private final int[] tagIds;
        public Frame(double cameraTime, double readTime, long readWallMs, long receiptWallMs,
                     double captureMs, double processingMs, int pipeline, boolean valid,
                     Pose3d rawPose, int tagCount, double averageDistance, int[] tagIds) {
            this.cameraTime = cameraTime; this.readTime = readTime;
            this.readWallMs = readWallMs; this.receiptWallMs = receiptWallMs;
            this.captureMs = captureMs; this.processingMs = processingMs;
            this.pipeline = pipeline; this.valid = valid; this.rawPose = rawPose;
            this.tagCount = tagCount; this.averageDistance = averageDistance;
            this.tagIds = tagIds == null ? new int[0] : tagIds.clone();
        }

        /** Returns null when the frame cannot be attributed to a single hive. */
        public RobotState.Hive detectedHive() {
            RobotState.Hive hive = null;
            for (int id : tagIds) {
                RobotState.Hive side;
                if ((id >= 30 && id <= 33) || (id >= 42 && id <= 45)) {
                    side = RobotState.Hive.NORTH;
                } else if (id >= 34 && id <= 41) {
                    side = RobotState.Hive.SOUTH;
                } else {
                    return null;
                }
                if (hive != null && hive != side) return null;
                hive = side;
            }
            return hive;
        }
    }

    private static final int REQUIRED_READINGS = 4;
    private static final double UP_THRESHOLD = Math.toRadians(28);
    private RobotState.Hive observedHive;
    private int tippedReadings, upReadings;

    public boolean isHiveTipped() { return tippedReadings == REQUIRED_READINGS; }
    public int getTippedReadings() { return tippedReadings; }
    public int getUpReadings() { return upReadings; }

    public void resetHiveReadings() {
        observedHive = null;
        tippedReadings = 0;
        upReadings = 0;
    }

    private final Parameters config;
    private final HiveAngleEstimator solver = new HiveAngleEstimator();
    private final VisionFrameClock clock = new VisionFrameClock();
    private Status status = Status.NO_FRAME;
    private HiveAngleEstimator.Result angleResult;
    private Pose2d correctedPose;
    // Last geometry-valid frame comparison; retained across duplicate reads for telemetry.
    private Pose2d comparisonCorrectedPose, predictedPose;
    private double poseCheckCaptureTime = Double.NaN;
    private double translationError = Double.NaN, headingError = Double.NaN;
    private String poseCheckReason = "No corrected pose evaluated";
    private double lastAcceptedTime = Double.NaN;
    private Pose2d lastAcceptedPose;
    private double minimumCaptureTime;
    private long acceptedCount;
    public LimelightLocalizer(Parameters config, double startTime) {
        this.config = config;
        minimumCaptureTime = startTime;
    }
    public void invalidateBefore(double time) { minimumCaptureTime = time; }
    public Status getStatus() { return status; }
    public HiveAngleEstimator.Result getAngleResult() { return angleResult; }
    public Pose2d getCorrectedPose() { return correctedPose; }
    public Pose2d getComparisonCorrectedPose() { return comparisonCorrectedPose; }
    public Pose2d getPredictedPose() { return predictedPose; }
    public double getPoseCheckCaptureTime() { return poseCheckCaptureTime; }
    public double getTranslationError() { return translationError; }
    public double getHeadingError() { return headingError; }
    public String getPoseCheckReason() { return poseCheckReason; }
    public double getLastAcceptedTime() { return lastAcceptedTime; }
    public Pose2d getLastAcceptedPose() { return lastAcceptedPose; }
    public long getAcceptedCount() { return acceptedCount; }

    public void update(Frame frame, double now, RobotState state) {
        update(frame, now, state, true);
    }

    public void update(Frame frame, double now, RobotState state, boolean visionControlsTarget) {
        processFrame(frame, now, state, visionControlsTarget);
        if (status != Status.DUPLICATE && (angleResult == null || !angleResult.isValid())) {
            resetHiveReadings();
        }
    }

    private void processFrame(Frame frame, double now, RobotState state, boolean visionControlsTarget) {
        angleResult = null;
        correctedPose = null;
        if (!HiveLocalizationConfig.ENABLED) { status = Status.DISABLED; return; }
        if (!validConfig()) { status = Status.CONFIGURATION; return; }
        if (frame == null) { status = Status.NO_FRAME; return; }
        if (!Double.isFinite(now) || !Double.isFinite(frame.readTime)
                || frame.readTime > now || now - frame.readTime > config.maxAge) {
            status = Status.STALE; return;
        }
        VisionFrameClock.Reading timing = clock.read(frame.cameraTime, frame.readTime,
                frame.readWallMs, frame.receiptWallMs, frame.captureMs, frame.processingMs,
                config.transportDelay, config.maxAge);
        switch (timing.status) {
            case DUPLICATE: status = Status.DUPLICATE; return;
            case RESTART: status = Status.CLOCK_RESTART; return;
            case STALE: status = Status.STALE; return;
            case INVALID: status = Status.INVALID_FRAME; return;
            default: break;
        }
        double captureTime = timing.captureTime;
        if (!Double.isFinite(now) || captureTime < minimumCaptureTime || captureTime > now
                || now - captureTime > config.maxAge) { status = Status.STALE; return; }
        if (frame.pipeline != config.pipeline) { status = Status.WRONG_PIPELINE; return; }
        if (!frame.valid || frame.rawPose == null || frame.tagCount < config.minTags
                || frame.tagIds.length < frame.tagCount
                || !Double.isFinite(frame.averageDistance) || frame.averageDistance <= 0
                || frame.averageDistance > config.maxDistance) {
            status = Status.INVALID_FRAME; return;
        }
        // Conservative: the SDK detection list does not identify the exact MT1 contributors.
        for (int id : frame.tagIds) {
            if (id < config.firstTag || id > config.lastTag) {
                status = Status.WRONG_HIVE; return;
            }
        }
        RobotState.Hive hive = frame.detectedHive();
        if (hive == null) { status = Status.WRONG_HIVE; return; }
        angleResult = solver.estimate(frame.rawPose, config.geometry, config.maxTilt,
                config.maxLevelError, config.minSensitivity, config.rootMargin);
        if (!angleResult.isValid()) { status = Status.ANGLE_REJECTED; return; }
        if (hive != observedHive) resetHiveReadings();
        observedHive = hive;
        if (Math.abs(angleResult.hiveAngle) >= UP_THRESHOLD) {
            tippedReadings = 0;
            upReadings = Math.min(REQUIRED_READINGS, upReadings + 1);
            if (visionControlsTarget && upReadings == REQUIRED_READINGS) state.setCurrentHive(hive);
        } else {
            upReadings = 0;
            tippedReadings = Math.min(REQUIRED_READINGS, tippedReadings + 1);
            if (visionControlsTarget && isHiveTipped()) {
                state.setCurrentHive(hive == RobotState.Hive.NORTH ? RobotState.Hive.SOUTH : RobotState.Hive.NORTH);
            }
        }
        if (hive != state.getCurrentHive()) { status = Status.NON_TARGET_HIVE; return; }
        Pose3d mapPose = angleResult.correctedPose;
        double c = Math.cos(config.fieldYaw), s = Math.sin(config.fieldYaw);
        correctedPose = new Pose2d(config.fieldX + c * mapPose.getX() - s * mapPose.getY(),
                config.fieldY + s * mapPose.getX() + c * mapPose.getY(),
                new Rotation2d(mapPose.getRotation().getZ() + config.fieldYaw));
        Optional<Pose2d> prediction = state.sampleEstimatedPose(captureTime);
        comparisonCorrectedPose = correctedPose;
        predictedPose = prediction.orElse(null);
        poseCheckCaptureTime = captureTime;
        translationError = predictedPose == null ? Double.NaN : Math.hypot(
                correctedPose.getX() - predictedPose.getX(), correctedPose.getY() - predictedPose.getY());
        headingError = predictedPose == null ? Double.NaN : Math.abs(HiveAngleEstimator.wrap(
                correctedPose.getRotation().getRadians() - predictedPose.getRotation().getRadians()));
        poseCheckReason = "PASS";
        if (!RobotState.validPose(correctedPose)) {
            poseCheckReason = "NONFINITE corrected pose";
            status = Status.OUTLIER; return;
        }
        StringBuilder boundsReason = new StringBuilder();
        if (correctedPose.getX() < config.minX || correctedPose.getX() > config.maxX) {
            boundsReason.append(String.format(Locale.US,
                    "FIELD_X: %.3f m outside [%.3f, %.3f] m; ",
                    correctedPose.getX(), config.minX, config.maxX));
        }
        if (correctedPose.getY() < config.minY || correctedPose.getY() > config.maxY) {
            boundsReason.append(String.format(Locale.US,
                    "FIELD_Y: %.3f m outside [%.3f, %.3f] m; ",
                    correctedPose.getY(), config.minY, config.maxY));
        }
        if (boundsReason.length() > 0) {
            poseCheckReason = boundsReason.toString();
            status = Status.OUTLIER; return;
        }
        if (!prediction.isPresent()) {
            poseCheckReason = "NO_HISTORY: no predicted pose at capture time";
            status = Status.NO_HISTORY; return;
        }
        StringBuilder errorReason = new StringBuilder();
        if (translationError > config.maxTranslationError) {
            errorReason.append(String.format(Locale.US, "TRANSLATION: %.3f m > %.3f m; ",
                    translationError, config.maxTranslationError));
        }
        if (headingError > config.maxHeadingError) {
            errorReason.append(String.format(Locale.US, "HEADING: %.2f deg > %.2f deg; ",
                    Math.toDegrees(headingError), Math.toDegrees(config.maxHeadingError)));
        }
        if (errorReason.length() > 0) {
            poseCheckReason = errorReason.toString();
            status = Status.OUTLIER; return;
        }
        // Bounded heuristic, not a covariance estimate from the SDK.
        double quality = (1 + 0.15 * frame.averageDistance * frame.averageDistance)
                / Math.sqrt(frame.tagCount);
        quality *= 1 + angleResult.orientationError / config.maxLevelError
                + Math.min(3, 0.2 / angleResult.sensitivity);
        double xyStd = Math.min(config.maxPositionStd, config.positionStd * Math.max(1, quality));
        double yawStd = Math.min(config.maxHeadingStd, config.headingStd * Math.max(1, quality));
        if (!VisionConstants.ENABLE_VISION_POS_CORRECTION) {
            poseCheckReason = "Vision pose correction disabled";
            status = Status.POSE_CORRECTION_DISABLED;
            return;
        }
        if (state.tryAddVisionObservation(correctedPose, captureTime,
                VecBuilder.fill(xyStd, xyStd, yawStd))) {
            status = Status.ACCEPTED;
            lastAcceptedTime = captureTime;
            lastAcceptedPose = correctedPose;
            acceptedCount++;
        } else status = Status.NO_HISTORY;
    }

    private boolean validConfig() {
        return config != null && config.pipeline >= 0 && config.pipeline <= 9 && config.minTags > 0
                && HiveAngleEstimator.finite(config.fieldX, config.fieldY, config.fieldYaw,
                config.maxDistance, config.maxAge, config.maxTranslationError,
                config.maxHeadingError, config.minX, config.maxX, config.minY, config.maxY,
                config.transportDelay, config.positionStd, config.headingStd,
                config.maxPositionStd, config.maxHeadingStd)
                && config.maxDistance > 0 && config.maxAge > 0 && config.maxAge < 1.5
                && config.maxTranslationError > 0 && config.maxHeadingError > 0
                && config.minX < config.maxX && config.minY < config.maxY
                && config.transportDelay >= 0 && config.positionStd > 0 && config.headingStd > 0
                && config.maxPositionStd >= config.positionStd
                && config.maxHeadingStd >= config.headingStd;
    }
}
