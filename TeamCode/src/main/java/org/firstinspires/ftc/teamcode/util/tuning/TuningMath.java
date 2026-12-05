package org.firstinspires.ftc.teamcode.util.tuning;

/** Small, host-testable estimators and acceptance criteria used by the hardware tuner. */
public final class TuningMath {
    private TuningMath() { }

    /** Whole-window statistics tolerate encoder quantization without accepting a ramp. */
    public static final class Plateau {
        private int n, earlyN, lateN;
        private double rpmSum, powerSum, squares, earlySum, lateSum;
        public void add(double rpm, double power, boolean late) {
            if (!Double.isFinite(rpm) || !Double.isFinite(power))
                throw new IllegalArgumentException("Non-finite identification sample");
            n++; rpmSum += rpm; powerSum += power; squares += rpm * rpm;
            if (late) { lateN++; lateSum += rpm; } else { earlyN++; earlySum += rpm; }
        }
        public double meanRPM() { return n == 0 ? 0 : rpmSum / n; }
        public double meanPower() { return n == 0 ? 0 : powerSum / n; }
        public double deviation() { return Math.sqrt(Math.max(0, squares / Math.max(1, n) - meanRPM() * meanRPM())); }
        public double drift() { return earlyN == 0 || lateN == 0 ? Double.POSITIVE_INFINITY
                : Math.abs(lateSum / lateN - earlySum / earlyN); }
        public boolean usable() {
            return n >= 10 && earlyN >= 5 && lateN >= 5 && meanRPM() >= 100
                    && drift() <= Math.max(40, meanRPM() * 0.03)
                    && deviation() <= Math.max(40, meanRPM() * 0.05);
        }
        public String summary() { return "samples=" + n + "; mean RPM=" + meanRPM()
                + "; half-window drift=" + drift() + "; RPM deviation=" + deviation(); }
    }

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

    /** Tracks the post-ramp portion of a single gain-screening step. */
    public static final class SpeedWindow {
        private double inBandSince = Double.NaN;
        private int inBandSamples;
        private boolean limited = true;
        private boolean sampled;

        public boolean record(double time, double error, double tolerance, boolean atLimit, double window) {
            sampled = true;
            limited &= error < -tolerance && atLimit;
            if (Math.abs(error) > tolerance) {
                inBandSince = Double.NaN;
                inBandSamples = 0;
                return false;
            }
            if (Double.isNaN(inBandSince)) inBandSince = time;
            inBandSamples++;
            return inBandSamples >= 10 && time - inBandSince >= window;
        }

        public boolean powerLimited() { return sampled && limited; }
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
