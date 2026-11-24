package org.firstinspires.ftc.teamcode.util.tuning;

import org.firstinspires.ftc.teamcode.config.FlywheelConfig;
import org.firstinspires.ftc.teamcode.config.TurretPosConfig;
import org.firstinspires.ftc.teamcode.util.PIDFValues;

/** Editable Dashboard proposal and versioned persistence payload. No target positions are saved. */
public final class FlywheelTurretTuning {
    public int schemaVersion = 1;
    public double flywheelP, flywheelI, flywheelD, flywheelF;
    public double turretP, turretI, turretD, turretF;
    public double turretProfileSpeed = 0, turretProfileAcceleration = 60;
    public double holdingPower, velocityGain, accelerationGain, decelerationGain;
    public double accelerationFilterSeconds = 0.10;
    public double spinThresholdTicksPerSecond = 5.0;
    public double maxCompensationPower = 0.5;
    public double rampRPMPerSecond = 600.0;

    public static FlywheelTurretTuning capture() {
        FlywheelTurretTuning r = new FlywheelTurretTuning();
        r.flywheelP = FlywheelConfig.pidfValues.kP;
        r.flywheelI = FlywheelConfig.pidfValues.kI;
        r.flywheelD = FlywheelConfig.pidfValues.kD;
        r.flywheelF = FlywheelConfig.pidfValues.kF;
        r.turretProfileSpeed = TurretPosConfig.profileSpeedDegreesPerSecond;
        r.turretProfileAcceleration = TurretPosConfig.profileAccelerationDegreesPerSecond2;
        r.turretP = TurretPosConfig.pidfValues.kP;
        r.turretI = TurretPosConfig.pidfValues.kI;
        r.turretD = TurretPosConfig.pidfValues.kD;
        r.turretF = TurretPosConfig.pidfValues.kF;
        r.holdingPower = TurretPosConfig.flywheelCompensationPower;
        r.velocityGain = TurretPosConfig.flywheelVelocityGain;
        r.accelerationGain = TurretPosConfig.flywheelAccelerationGain;
        r.decelerationGain = TurretPosConfig.flywheelDecelerationGain;
        r.accelerationFilterSeconds = TurretPosConfig.flywheelAccelerationFilterSeconds;
        r.spinThresholdTicksPerSecond = TurretPosConfig.flywheelSpinThresholdTicksPerSec;
        r.maxCompensationPower = TurretPosConfig.maxFlywheelCompensationPower;
        r.rampRPMPerSecond = FlywheelConfig.targetRampRPMPerSecond;
        return r;
    }

    public FlywheelTurretTuning copy() {
        FlywheelTurretTuning r = new FlywheelTurretTuning();
        r.copyFrom(this);
        return r;
    }

    /** Update fields in place so Dashboard's reflection providers keep reading/editing this object. */
    public void copyFrom(FlywheelTurretTuning source) {
        schemaVersion = source.schemaVersion;
        turretProfileSpeed = source.turretProfileSpeed; turretProfileAcceleration = source.turretProfileAcceleration;
        flywheelP = source.flywheelP; flywheelI = source.flywheelI;
        flywheelD = source.flywheelD; flywheelF = source.flywheelF;
        turretP = source.turretP; turretI = source.turretI;
        turretD = source.turretD; turretF = source.turretF;
        holdingPower = source.holdingPower; velocityGain = source.velocityGain;
        accelerationGain = source.accelerationGain; decelerationGain = source.decelerationGain;
        accelerationFilterSeconds = source.accelerationFilterSeconds;
        spinThresholdTicksPerSecond = source.spinThresholdTicksPerSecond;
        maxCompensationPower = source.maxCompensationPower;
        rampRPMPerSecond = source.rampRPMPerSecond;
    }

    /** Reject truncated, partial or incompatible saved payloads before constructing a proposal. */
    public static FlywheelTurretTuning fromSavedJson(String json) {
        com.google.gson.Gson gson = new com.google.gson.Gson();
        com.google.gson.JsonElement element;
        try {
            element = gson.fromJson(json, com.google.gson.JsonElement.class);
        } catch (com.google.gson.JsonParseException e) {
            throw new IllegalArgumentException("Invalid saved tuning JSON", e);
        }
        if (element == null || !element.isJsonObject()) {
            throw new IllegalArgumentException("Saved tuning must be a JSON object");
        }
        com.google.gson.JsonObject object = element.getAsJsonObject();
        String[] required = {"schemaVersion", "flywheelP", "flywheelI", "flywheelD", "flywheelF",
                "turretP", "turretI", "turretD", "turretF", "holdingPower", "velocityGain",
                "accelerationGain", "decelerationGain", "accelerationFilterSeconds",
                "spinThresholdTicksPerSecond", "maxCompensationPower", "rampRPMPerSecond"};
        for (String field : required) {
            com.google.gson.JsonElement value = object.get(field);
            if (value == null || !value.isJsonPrimitive() || !value.getAsJsonPrimitive().isNumber()) {
                throw new IllegalArgumentException("Missing or nonnumeric saved field: " + field);
            }
        }
        if (object.get("schemaVersion").getAsDouble() != 1.0) {
            throw new IllegalArgumentException("Unsupported tuning schema");
        }
        FlywheelTurretTuning r = gson.fromJson(object, FlywheelTurretTuning.class);
        r.validate();
        return r;
    }

    public void validate() {
        if (schemaVersion != 1) throw new IllegalArgumentException("Unsupported tuning schema");
        nonnegative(flywheelP, 10); nonnegative(flywheelI, 10);
        nonnegative(flywheelD, 10); nonnegative(flywheelF, 1);
        nonnegative(turretProfileSpeed, 180); range(turretProfileAcceleration, 1, 720);
        nonnegative(turretP, 10); nonnegative(turretI, 10); nonnegative(turretD, 10);
        signed(turretF, 1); signed(holdingPower, 1); signed(velocityGain, 1);
        signed(accelerationGain, 1); signed(decelerationGain, 1);
        range(accelerationFilterSeconds, 0.01, 1);
        // Upper limit of approximately 1760 encoder-shaft RPM.
        nonnegative(spinThresholdTicksPerSecond, 240_000);
        range(maxCompensationPower, 0.01, 1);
        nonnegative(rampRPMPerSecond, 5000);
    }

    public void apply() {
        validate();
        // Mutate existing objects: PIDUtil detects these changes and resets controller history.
        set(FlywheelConfig.pidfValues, flywheelP, flywheelI, flywheelD, flywheelF);
        set(TurretPosConfig.pidfValues, turretP, turretI, turretD, turretF);
        FlywheelConfig.targetRampRPMPerSecond = rampRPMPerSecond;
        TurretPosConfig.profileSpeedDegreesPerSecond = turretProfileSpeed;
        TurretPosConfig.profileAccelerationDegreesPerSecond2 = turretProfileAcceleration;
        TurretPosConfig.flywheelCompensationPower = holdingPower;
        TurretPosConfig.flywheelVelocityGain = velocityGain;
        TurretPosConfig.flywheelAccelerationGain = accelerationGain;
        TurretPosConfig.flywheelDecelerationGain = decelerationGain;
        TurretPosConfig.flywheelAccelerationFilterSeconds = accelerationFilterSeconds;
        TurretPosConfig.flywheelSpinThresholdTicksPerSec = spinThresholdTicksPerSecond;
        TurretPosConfig.maxFlywheelCompensationPower = maxCompensationPower;
    }

    private static void set(PIDFValues v, double p, double i, double d, double f) {
        v.kP = p; v.kI = i; v.kD = d; v.kF = f;
    }

    private static void signed(double v, double max) { range(v, -max, max); }
    private static void nonnegative(double v, double max) { range(v, 0, max); }
    private static void range(double v, double min, double max) {
        if (!Double.isFinite(v) || v < min || v > max) {
            throw new IllegalArgumentException("Invalid tuning value: " + v);
        }
    }
}
