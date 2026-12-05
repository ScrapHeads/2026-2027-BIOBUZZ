package org.firstinspires.ftc.teamcode.util;

/** Measured motor velocity is ticks/s; acceleration is ticks/s^2. Coefficients are signed power. */
public final class FlywheelTorqueCompensation {
    private double lastTime = Double.NaN;
    private double lastVelocity;
    private double acceleration;

    public void reset() {
        lastTime = Double.NaN;
        acceleration = 0.0;
    }

    /** Always update, even with compensation disabled, so enabling it cannot create a derivative kick. */
    public void update(double velocity, double seconds, double filterSeconds) {
        double dt = seconds - lastTime;
        if (!Double.isFinite(velocity) || !Double.isFinite(seconds)) {
            reset();
            return;
        }
        if (Double.isNaN(lastTime) || dt <= 0.0 || dt > 0.25) {
            acceleration = 0.0;
        } else {
            double weight = dt / (Math.max(0.0, filterSeconds) + dt);
            acceleration += weight * ((velocity - lastVelocity) / dt - acceleration);
        }
        lastVelocity = velocity;
        lastTime = seconds;
    }

    public double getAcceleration() {
        return acceleration;
    }

    public double power(double velocity, double threshold, double holding, double velocityGain,
                        double accelerationGain, double decelerationGain, double maxPower) {
        if (!Double.isFinite(velocity) || Math.abs(velocity) <= Math.max(0.0, threshold)) {
            return 0.0;
        }
        // Normal flywheel operation is positive velocity. Slowdown retains the signed acceleration.
        boolean speedingUp = velocity * acceleration >= 0.0;
        double gain = speedingUp ? accelerationGain : decelerationGain;
        double power = holding + velocityGain * Math.abs(velocity) + gain * acceleration;
        double limit = Math.max(0.0, Math.min(1.0, maxPower));
        return Double.isFinite(power) ? Math.max(-limit, Math.min(limit, power)) : 0.0;
    }
}
