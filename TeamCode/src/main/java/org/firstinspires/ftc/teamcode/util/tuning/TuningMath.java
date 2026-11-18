package org.firstinspires.ftc.teamcode.util.tuning;

/** Small, host-testable estimators and acceptance criteria used by the hardware tuner. */
public final class TuningMath {
    private TuningMath() { }

    public static final class Fit {
        private int count;
        private double x, y, xx, xy, yy;

        public void add(double input, double output) {
            if (!Double.isFinite(input) || !Double.isFinite(output)) {
                throw new IllegalArgumentException("Non-finite identification sample");
            }
            count++;
            x += input;
            y += output;
            xx += input * input;
            xy += input * output;
            yy += output * output;
        }

        public int count() { return count; }

        public double throughOrigin() {
            if (count < 2 || xx < 1e-9) throw new IllegalStateException("Insufficient excitation");
            return xy / xx;
        }

        public double slope() {
            double variance = xx - x * x / Math.max(1, count);
            if (count < 3 || variance < 1e-9) throw new IllegalStateException("Insufficient speed variation");
            return (xy - x * y / count) / variance;
        }

        public double mean() {
            if (count == 0) throw new IllegalStateException("No stable samples");
            return y / count;
        }

        public double intercept() { return mean() - slope() * x / count; }

        /** Only introduce speed dependence if it explains at least 25% of steady power variance. */
        public boolean supportsSlope() {
            double constantError = yy - y * y / Math.max(1, count);
            if (constantError < 1e-6) return false;
            double explained = slope() * (xy - x * y / count);
            return explained / constantError >= 0.25;
        }
    }

    public static final class Metrics {
        public int samples;
        public int steadySamples;
        public double squaredError;
        public double maxSteadyError;
        public double maxOvershoot;
        public double maxHoldError;

        public void add(double actual, double target, double direction, boolean steady) {
            if (!Double.isFinite(actual) || !Double.isFinite(target)) {
                throw new IllegalArgumentException("Non-finite feedback");
            }
            double error = actual - target;
            samples++;
            squaredError += error * error;
            if (direction != 0.0) maxOvershoot = Math.max(maxOvershoot, error * direction);
            if (steady) {
                steadySamples++;
                maxSteadyError = Math.max(maxSteadyError, Math.abs(error));
            }
        }

        public double rms() { return Math.sqrt(squaredError / Math.max(1, samples)); }

        public boolean passes(double tolerance, double overshootAllowance) {
            return steadySamples >= 10 && maxSteadyError <= tolerance
                    && maxOvershoot <= overshootAllowance;
        }

        public double score(double tolerance) {
            return rms() / tolerance + maxSteadyError / tolerance;
        }
    }
}
