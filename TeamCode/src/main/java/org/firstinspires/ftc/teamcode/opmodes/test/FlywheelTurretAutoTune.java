package org.firstinspires.ftc.teamcode.opmodes.test;

import static org.firstinspires.ftc.teamcode.config.FlywheelTurretAutoTuneConfig.*;

import android.content.Context;
import android.content.SharedPreferences;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.google.gson.Gson;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.config.FlywheelConfig;
import org.firstinspires.ftc.teamcode.config.TurretPosConfig;
import org.firstinspires.ftc.teamcode.subsystems.FlyWheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretRotSubsystem;
import org.firstinspires.ftc.teamcode.util.tuning.FlywheelTurretTuning;
import org.firstinspires.ftc.teamcode.util.tuning.AutoTuneCommandGate;
import org.firstinspires.ftc.teamcode.util.tuning.TuningMath.Fit;
import org.firstinspires.ftc.teamcode.util.tuning.TuningMath.Metrics;

import org.firstinspires.ftc.teamcode.util.tuning.TuningMath.Plateau;
import org.firstinspires.ftc.teamcode.util.tuning.TuningMath.SpeedWindow;

import java.util.ArrayDeque;
import java.io.FileWriter;
import java.io.IOException;

/**
 * Unloaded, stationary-robot identification and bounded PID search. Does not drive or feed balls.
 * All motion requires START plus an explicit Dashboard command. B/STOP abort immediately.
 */
@TeleOp(name = "Flywheel + Turret Auto Tune", group = "Test")
public class FlywheelTurretAutoTune extends LinearOpMode {
    private static final String PREFS = "flywheel_turret_autotune";
    private static final String LOG_FILE = "FlywheelTurretAutoTune-last.csv";
    private final Gson gson = new Gson();
    private final AutoTuneCommandGate commands = new AutoTuneCommandGate();
    private FlyWheelSubsystem flywheel;
    private TurretRotSubsystem turret;
    private MultipleTelemetry output;
    private FlywheelTurretTuning baseline;
    private Options options;
    private String status = "Idle";
    private String lastRequest = "NONE";
    private String phase = "Idle";
    private String lastTrial = "No trials";
    private String verification = "Not verified";
    private String lastStop = "None";
    private double lastTick, lastDisplay, actionStart;
    private double center;
    private double stalledSince = Double.NaN;
    private StringBuilder log;
    private int logSamples;
    private boolean originalCompensationEnabled;
    private boolean turretOnlyTrial;

    @Override
    public void runOpMode() throws InterruptedException {
        output = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        baseline = FlywheelTurretTuning.capture();
        originalCompensationEnabled = TurretPosConfig.enableFlywheelCompensation;
        boolean oldAimDashboard = TurretPosConfig.showAimDashboard;
        flywheel = new FlyWheelSubsystem(hardwareMap, output);
        turret = new TurretRotSubsystem(hardwareMap, output);
        RESULT.copyFrom(baseline);
        try {
            stopMotors();
            TurretPosConfig.showAimDashboard = false;
            output.addLine("Stationary robot; no game pieces. Turret zero is its INIT position.");
            output.addLine("START, then press gamepad A for RUN_ALL, or change numeric REQUEST and Save.");
            output.addLine("RUN_ALL: turret PID -> flywheel PIDF -> compensation -> verification.");
            output.addLine("B / REQUEST=10 / Driver Station STOP: stop both motors.");
            output.addLine("RESULT is a proposal. APPLY changes live configs; SAVE persists the proposal.");
            output.update();
            waitForStart();
            // Ignore inherited/pre-START commands without resetting the visible Dashboard field.
            commands.synchronize(gamepad1.a);
            status = "Ready: press A for RUN_ALL, or change REQUEST and Save.";
            while (opModeIsActive()) {
                Action command = commands.poll(gamepad1.a, gamepad1.b, false);
                if (command != Action.NONE) lastRequest = command.name();
                if (command == Action.STOP) {
                    stopMotors();
                    status = "Stopped; choose a new command after releasing B";
                } else if (command == Action.INVALID) {
                    status = "Unknown REQUEST number; enter 0..10. No action started.";
                } else if (command != Action.NONE) {
                    execute(command);
                }
                // Never call subsystem.periodic() while idle: unrelated Dashboard enables cannot start motors.
                display();
                sleep(20);
            }
        } finally {
            stopMotors();
            baseline.apply();
            TurretPosConfig.enableFlywheelCompensation = originalCompensationEnabled;
            TurretPosConfig.showAimDashboard = oldAimDashboard;
        }
    }

    private void execute(Action command) throws InterruptedException {
        stopMotors();
        status = "Received " + command + "; checking settings";
        phase = "Startup checks";
        RobotLog.ii("FlywheelTurretAutoTune", status);
        display();
        try {
            if (command == Action.LOAD) {
                String json = preferences().getString("result", null);
                if (json == null) throw new IllegalStateException("No saved tuning");
                FlywheelTurretTuning loaded = FlywheelTurretTuning.fromSavedJson(json);
                RESULT.copyFrom(loaded);
                verification = "Loaded proposal; VERIFY before use";
                status = "Loaded saved RESULT; not applied";
                return;
            }
            FlywheelTurretTuning working = RESULT.copy();
            working.validate();
            if (command == Action.SAVE) {
                if (!preferences().edit().putString("result", gson.toJson(working)).commit()) {
                    throw new IllegalStateException("Robot storage write failed");
                }
                status = "Saved RESULT on robot; live configs unchanged";
                return;
            }
            if (command == Action.APPLY) {
                baseline = working.copy();
                baseline.apply();
                originalCompensationEnabled = true;
                status = "Applied RESULT to FlywheelConfig / TurretPosConfig; motors remain off";
                return;
            }

            options = new Options(command);
            status = "Running " + command + "; B stops";
            flywheel.setPowerLimit(options.flyPower);
            turret.setPowerLimit(options.turretPower);
            center = turret.getAngleDegrees();
            actionStart = lastTick = now();
            stalledSince = Double.NaN;
            lastDisplay = 0;
            logSamples = 0;
            log = new StringBuilder("seconds,phase,targetRPM,profileRPM,rpm,motorTicksPerSecond,accelerationTicksPerSecond2,targetDegrees,degrees,flywheelPower,turretPower,compensationPower\n");
            verification = "Not verified after this command";
            lastStop = "None";
            lastTrial = "No completed trials after this command";
            // The proposal is isolated from the active baseline until explicit APPLY.
            working.rampRPMPerSecond = options.ramp;
            prepare(working);
            if (command == Action.RUN_ALL || command == Action.TUNE_TURRET) {
                working = tuneTurret(working);
                RESULT.copyFrom(working);
            }
            if (command == Action.RUN_ALL || command == Action.TUNE_FLYWHEEL) {
                working = identifyFlywheel(working);
                working = tuneFlywheel(working);
                RESULT.copyFrom(working);
            }
            if (command == Action.RUN_ALL || command == Action.TUNE_COMPENSATION) {
                working = identifyCompensation(working);
                RESULT.copyFrom(working);
            }
            if (command == Action.RUN_ALL || command == Action.VERIFY) {
                verify(working);
            } else if (command == Action.TEST) {
                phase = "Manual fixed test";
                FlywheelConfig.targetRPM = options.testRPM;
                TurretPosConfig.targetAngleDegrees = options.testAngle;
                observeRecovery();
            }
            status = command + " finished. RESULT is not applied; inspect plots then APPLY / SAVE.";
        } catch (TuningStopped e) {
            status = "Stopped: " + e.getMessage();
            // Preserve the fault before cleanup changes the phase, targets and motor powers.
            lastStop = phase + "; " + e.getMessage()
                    + "; rpm=" + flywheel.getRPM()
                    + "; ticks/s=" + flywheel.getTicksPerSec()
                    + "; flywheelPower=" + flywheel.getPower()
                    + "; targetRPM=" + FlywheelConfig.targetRPM
                    + "; angle=" + turret.getAngleDegrees()
                    + "; targetAngle=" + TurretPosConfig.targetAngleDegrees;
            appendLog(now(), flywheel.getRPM(), turret.getAngleDegrees());
            RobotLog.ii("FlywheelTurretAutoTune", lastStop);
        } catch (IllegalArgumentException | IllegalStateException e) {
            status = "No result: " + e.getMessage();
        } finally {
            stopMotors();
            baseline.apply();
            TurretPosConfig.enableFlywheelCompensation = originalCompensationEnabled;
            if (log != null) {
                // Disk I/O happens with motors off, never in the control loop.
                try (FileWriter writer = new FileWriter(AppUtil.getInstance().getSettingsFile(LOG_FILE))) {
                    writer.write(log.toString());
                } catch (IOException e) {
                    status += "; CSV write failed: " + e.getMessage();
                }
                log = null;
            }
            phase = "Idle";
            turretOnlyTrial = false;
            commands.synchronize(gamepad1.a);
            RobotLog.ii("FlywheelTurretAutoTune", status);
        }
    }

    private SharedPreferences preferences() {
        return hardwareMap.appContext.getSharedPreferences(PREFS, Context.MODE_PRIVATE);
    }

    private void prepare(FlywheelTurretTuning r) {
        r.apply();
        FlywheelConfig.setByDistance = false;
        FlywheelConfig.targetPower = 0;
        FlywheelConfig.targetRPM = 0;
        FlywheelConfig.enablePID = true;
        TurretPosConfig.solveAngle = false;
        TurretPosConfig.showAimDashboard = false;
        TurretPosConfig.targetAngleDegrees = center;
        TurretPosConfig.enablePID = true;
        TurretPosConfig.enableFlywheelCompensation = !turretOnlyTrial;
        flywheel.resetController();
        turret.resetController();
    }

    private FlywheelTurretTuning identifyFlywheel(FlywheelTurretTuning seed)
            throws InterruptedException {
        phase = "Flywheel feedforward identification";
        prepare(seed);
        coast();
        FlywheelConfig.enablePID = false;
        Fit fit = new Fit();
        double previousPower = -1;
        double lastMeanRPM = 0;
        String lastPlateau = "No samples";
        for (double fraction : new double[]{0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 1.0}) {
            double power = Math.min(fraction, options.flyPower);
            if (power <= previousPower) continue;
            previousPower = power;
            phase = "Flywheel identification power=" + power + "; usable points=" + fit.count();
            FlywheelConfig.targetPower = power;
            Plateau plateau = measurePlateau();
            lastMeanRPM = plateau.meanRPM();
            lastPlateau = plateau.summary();
            if (!plateau.usable()) {
                lastTrial = "Identification skipped power=" + power + "; " + lastPlateau;
                continue;
            }
            fit.add(lastMeanRPM, plateau.meanPower());
        }
        FlywheelConfig.targetPower = 0;
        coast();
        FlywheelTurretTuning r = seed.copy();
        if (fit.count() < 3) {
            throw new IllegalStateException("Flywheel identification needs 3 usable power levels; got "
                    + fit.count() + "; power limit=" + options.flyPower + "; last mean RPM=" + lastMeanRPM
                    + "; " + lastPlateau + ". Insufficient stable plateaus; RESULT unchanged");
        }
        r.flywheelF = fit.throughOrigin();
        if (!(r.flywheelF > 0)) throw new IllegalStateException("Invalid flywheel feedforward");
        return r;
    }

    private Plateau measurePlateau() throws InterruptedException {
        ArrayDeque<double[]> samples = new ArrayDeque<>();
        double start = now();
        double end = start + options.hold + 1.0;
        double nextCheck = start + options.window;
        Plateau plateau;
        while (true) {
            tick();
            double time = now();
            double rpm = flywheel.getRPM();
            if (rpm > options.maxRPM * 0.95)
                throw new TuningStopped("Identification reached 95% RPM limit; lower power limit");
            samples.addLast(new double[]{time, rpm, flywheel.getPower()});
            while (samples.getFirst()[0] < time - options.window) samples.removeFirst();
            if (time < nextCheck && time < end) continue;
            plateau = new Plateau();
            for (double[] sample : samples)
                plateau.add(sample[1], sample[2], sample[0] >= time - options.window / 2);
            if (plateau.usable() || time >= end) return plateau;
            nextCheck = time + options.window / 4;
        }
    }

    private enum Response { PASS, SLOW, OVERSHOOT, POWER_LIMIT }

    private FlywheelTurretTuning tuneFlywheel(FlywheelTurretTuning seed) throws InterruptedException {
        turretOnlyTrial = false;
        prepare(seed);
        FlywheelTurretTuning candidate = seed.copy();
        candidate.flywheelI = candidate.flywheelD = 0;
        double p = Math.max(options.flyMinP, options.flyPSeed > 0 ? options.flyPSeed : seed.flywheelF);
        double low = 0;
        double high = Double.NaN;
        for (int trial = 1; trial <= 24; trial++) {
            candidate.flywheelP = Math.min(1, p);
            candidate.apply();
            phase = "Flywheel screen " + trial + " P=" + candidate.flywheelP + " baseline";
            Response response = screenSpeed(options.tuningRPM(0.25), false);
            if (response == Response.PASS) {
                phase = "Flywheel screen " + trial + " P=" + candidate.flywheelP + " step";
                response = screenSpeed(options.tuningRPM(0.75), true);
            }
            if (response == Response.PASS) {
                phase = "Flywheel finalist validation P=" + candidate.flywheelP;
                coast();
                for (double fraction : new double[]{0.25, 0.75, 0, 1, 0.5}) {
                    Metrics leg = flywheelLeg(options.tuningRPM(fraction), null, null);
                    if (!leg.passes(options.flyTolerance, options.flyOvershoot)) {
                        response = leg.maxOvershoot > options.flyOvershoot ? Response.OVERSHOOT : Response.SLOW;
                        break;
                    }
                }
            }
            lastTrial = phase + " " + response;
            if (response == Response.PASS) return candidate;
            if (response == Response.POWER_LIMIT)
                throw new IllegalStateException("Flywheel below target at power limit throughout recovery window");
            if (response == Response.OVERSHOOT) high = candidate.flywheelP;
            else low = candidate.flywheelP;
            double next = Double.isNaN(high) ? Math.min(1, 2 * low)
                    : Math.max(options.flyMinP, (low + high) / 2);
            if (Math.abs(next - candidate.flywheelP) < 0.000001) break;
            p = next;
        }
        throw new IllegalStateException("No passing flywheel P; last trial: " + lastTrial);
    }

    private Response screenSpeed(double goal, boolean rejectOvershoot) throws InterruptedException {
        FlywheelConfig.targetRPM = goal;
        double deadline = now() + Math.abs(goal - flywheel.getProfiledTargetRPM()) / options.ramp
                + options.hold + 0.25;
        double reached = Double.NaN;
        SpeedWindow window = new SpeedWindow();
        while (now() < deadline) {
            tick();
            double time = now();
            double error = flywheel.getRPM() - goal;
            if (rejectOvershoot && error > options.flyOvershoot) return Response.OVERSHOOT;
            if (Math.abs(flywheel.getProfiledTargetRPM() - goal) > 0.01) continue;
            if (Double.isNaN(reached)) {
                reached = time;
                deadline = reached + options.hold;
            }
            if (window.record(time, error, options.flyTolerance,
                    flywheel.getPower() >= options.flyPower - 0.001, options.window)) return Response.PASS;
        }
        return window.powerLimited() ? Response.POWER_LIMIT : Response.SLOW;
    }

    private FlywheelTurretTuning tuneTurret(FlywheelTurretTuning seed)
            throws InterruptedException {
        turretOnlyTrial = true;
        double p = options.turretPSeed > 0 ? options.turretPSeed
                : Math.max(seed.turretP * 0.5, measureTurretFriction(seed) / options.step);
        double minP = options.turretMinP;
        double[] gains = {Math.max(minP, Math.max(0.00001, p)), 0, 0};
        java.util.Set<String> testedGains = new java.util.HashSet<>();
        double[] steps = {gains[0], gains[0] * 0.2, gains[0] * 0.08};
        double bestScore = Double.POSITIVE_INFINITY, passingScore = Double.POSITIVE_INFINITY;
        FlywheelTurretTuning bestPassing = null;
        for (int round = 0; round < 4; round++) {
            for (int axis : new int[]{0, 2, 1}) {
                double[] origin = gains.clone();
                for (int direction : new int[]{-1, 1}) {
                    double[] trial = origin.clone();
                    trial[axis] = Math.max(axis == 0 ? minP : 0, Math.min(1, origin[axis] + direction * steps[axis]));
                    if (!testedGains.add(java.util.Arrays.toString(trial))) continue;
                    FlywheelTurretTuning candidate = seed.copy();
                    candidate.turretF = 0;
                    candidate.turretP = trial[0]; candidate.turretI = trial[1]; candidate.turretD = trial[2];
                    candidate.turretProfileSpeed = 30; candidate.turretProfileAcceleration = 60;
                    phase = "Turret adaptive round " + (round + 1)
                            + " P=" + trial[0] + " I=" + trial[1] + " D=" + trial[2];
                    Metrics m = evaluateTurret(candidate, false);
                    double tolerance = options.turretTolerance;
                    double overshoot = options.turretOvershoot;
                    double score = m.score(tolerance) + 4 * m.maxOvershoot / Math.max(overshoot, 0.01);
                    boolean pass = m.passes(tolerance, overshoot);
                    lastTrial = phase + (pass ? " PASS" : " FAIL") + " holdError=" + m.maxSteadyError
                            + " overshoot=" + m.maxOvershoot;
                    if (score < bestScore) { bestScore = score; gains = trial.clone(); }
                    if (pass && score < passingScore) { bestPassing = candidate.copy(); passingScore = score; }
                    display();
                }
                steps[axis] *= gains[axis] != origin[axis] ? 1.5 : 0.5;
            }
        }
        if (bestPassing == null) throw new IllegalStateException("No adaptive turret candidate passed; best score=" + bestScore);
        phase = "Turret selected gains validation";
        Metrics validation = evaluateTurret(bestPassing, true);
        if (!validation.passes(options.turretTolerance,
                options.turretOvershoot)) {
            throw new IllegalStateException("Selected gains failed independent validation; RESULT unchanged");
        }
        lastTrial = "Selected gains PASS validation; P=" + bestPassing.turretP
                + " I=" + bestPassing.turretI
                + " D=" + bestPassing.turretD;
        turretOnlyTrial = false;
        return bestPassing;
    }

    private Metrics evaluateTurret(FlywheelTurretTuning candidate, boolean validation)
            throws InterruptedException {
        prepare(candidate);

        runFor(options.hold, null);
        Metrics total = new Metrics();
        for (double offset : validation ? new double[]{-0.5, 0.5, -1, 0} : new double[]{1, -1, 0}) {
            merge(total, turretLeg(center + offset * options.step));
        }
        return total;
    }

    private double measureTurretFriction(FlywheelTurretTuning seed) throws InterruptedException {
        double measured = 0;
        for (double direction : new double[]{1, -1}) {
            phase = "Turret breakaway measurement " + direction;
            prepare(seed);
            TurretPosConfig.enablePID = false;
            TurretPosConfig.targetPower = 0;
            runFor(0.5, null);
            double origin = turret.getAngleDegrees();
            boolean moved = false;
            for (double power = 0.02; power <= options.turretPower + 1e-9; power += 0.02) {
                TurretPosConfig.targetPower = direction * power;
                runFor(0.2, null);
                double travel = direction * (turret.getAngleDegrees() - origin);
                if (travel < -720.0 / TurretRotSubsystem.TICKS_PER_REV)
                    throw new TuningStopped("Turret encoder direction reversed during friction measurement");
                if (travel >= 720.0 / TurretRotSubsystem.TICKS_PER_REV) {
                    measured = Math.max(measured, power); moved = true; break;
                }
            }
            TurretPosConfig.targetPower = 0;
            turret.setPower(0);
            if (!moved) throw new IllegalStateException("Turret did not move within power limit");
        }
        return measured;
    }

    private FlywheelTurretTuning identifyCompensation(FlywheelTurretTuning seed)
            throws InterruptedException {
        prepare(seed);
        coast();
        phase = "Compensation steady power";
        Fit steady = new Fit();
        for (double fraction : new double[]{0, 0.5, 1}) {
            final double[] sums = new double[3];
            double goal = options.tuningRPM(fraction);
            double duration = Math.abs(goal - flywheel.getRPM()) / options.ramp + options.hold;
            double start = now();
            flywheelLeg(goal, null, () -> {
                if (now() - start >= duration - options.window && usableTorqueSample()) {
                    sums[0] += Math.abs(flywheel.getTicksPerSec());
                    sums[1] += turret.getPower();
                    sums[2]++;
                }
            });
            if (sums[2] < 10) throw new IllegalStateException("Not enough stationary turret samples");
            steady.add(sums[0] / sums[2], sums[1] / sums[2]);
        }
        FlywheelTurretTuning r = seed.copy();
        r.velocityGain = steady.supportsSlope() ? steady.slope() : 0.0;
        r.holdingPower = r.velocityGain == 0.0 ? steady.mean() : steady.intercept();
        r.accelerationGain = r.decelerationGain = 0.0;
        r.maxCompensationPower = Math.min(seed.maxCompensationPower, options.turretPower * 0.8);
        r.validate();

        // Fit residual total power while the turret is nearly stationary. Total commanded power
        // includes the seed compensation, so it is not counted twice in the identified model.
        Fit up = new Fit();
        Fit down = new Fit();
        for (double rate : new double[]{options.ramp * 0.5, options.ramp}) {
            phase = "Acceleration compensation identification";
            FlywheelConfig.targetRampRPMPerSecond = rate;
            flywheelLeg(options.tuningRPM(0), null, null);
            collectAcceleration(options.tuningRPM(1), 1.0, r, up);
            phase = "Deceleration compensation identification";
            collectAcceleration(options.tuningRPM(0), -1.0, r, down);
        }
        if (up.count() < 20 || down.count() < 20) {
            throw new IllegalStateException("Insufficient acceleration / slowdown data; no compensation proposed");
        }
        r.accelerationGain = up.throughOrigin();
        r.decelerationGain = down.throughOrigin();
        r.validate();
        // Do not publish a fit that fails its primary purpose.
        phase = "Compensation validation";
        prepare(r);
        coast();
        runFor(options.hold, null);
        Metrics hold = new Metrics();
        for (double fraction : new double[]{0, 1, 0.5}) {
            flywheelLeg(options.tuningRPM(fraction), hold, null);
        }
        coast(hold);
        if (hold.maxHoldError >= options.turretTolerance) {
            throw new IllegalStateException("Compensation fit drifted " + hold.maxHoldError
                    + " deg; previous RESULT retained");
        }
        return r;
    }

    private void collectAcceleration(double goal, double direction,
                                     FlywheelTurretTuning model, Fit fit) throws InterruptedException {
        double start = now();
        flywheelLeg(goal, null, () -> {
            double a = turret.getFlywheelAcceleration();
            double velocity = flywheel.getTicksPerSec();
            // Use the interior of a ramp, after the derivative filter has settled.
            // Plateau encoder noise must not masquerade as acceleration excitation.
            if (now() - start > model.accelerationFilterSeconds * 4
                    && Math.abs(flywheel.getProfiledTargetRPM() - goal) > 40
                    && a * direction > 30 && velocity > 30 && usableTorqueSample()
                    && Math.abs(flywheel.getRPM() - flywheel.getProfiledTargetRPM()) < options.flyTolerance) {
                double residual = turret.getPower() - model.holdingPower
                        - model.velocityGain * Math.abs(velocity);
                fit.add(a, residual);
            }
        });
    }

    private boolean usableTorqueSample() {
        double degreesPerSecond = turret.getTicksPerSec() * 360.0 / TurretRotSubsystem.TICKS_PER_REV;
        return Math.abs(degreesPerSecond) < 3.0
                && Math.abs(turret.getPower()) < options.turretPower * 0.95;
    }

    private void verify(FlywheelTurretTuning r) throws InterruptedException {
        prepare(r);
        coast();
        phase = "Combined verification";
        Metrics fly = new Metrics();
        Metrics hold = new Metrics();
        Metrics turns = new Metrics();
        boolean pass = true;
        for (double offset : new double[]{0.0, options.step, -options.step}) {
            Metrics turn = turretLeg(center + offset);
            pass &= turn.passes(options.turretTolerance, options.turretOvershoot);
            merge(turns, turn);
            for (double fraction : new double[]{0, 1, 0.5}) {
                Metrics leg = flywheelLeg(options.tuningRPM(fraction), hold, null);
                pass &= leg.passes(options.flyTolerance, options.flyOvershoot);
                merge(fly, leg);
            }
            coast(hold);
        }
        pass &= hold.maxHoldError < options.turretTolerance;
        verification = (pass ? "PASS" : "FAIL")
                + "; max flywheel steady error=" + fly.maxSteadyError
                + " RPM; overshoot=" + fly.maxOvershoot
                + "; turret spin drift=" + hold.maxHoldError
                + " deg; turn overshoot=" + turns.maxOvershoot;
        if (!pass) throw new IllegalStateException(verification + "; RESULT remains available for inspection");
    }

    /** Observe speed dips after spin-up. TEST never commands a feeder. */
    private void observeRecovery() throws InterruptedException {
        double end = now() + options.testSeconds;
        double inBandSince = Double.NaN;
        double dipStart = Double.NaN;
        double lowest = 0;
        boolean armed = false;
        int dips = 0;
        verification = "TEST waiting for steady RPM";
        while (now() < end) {
            tick();
            double time = now();
            double rpm = flywheel.getRPM();
            if (options.testRPM <= 0 || flywheel.getProfiledTargetRPM() < options.testRPM) continue;
            if (Math.abs(rpm - options.testRPM) <= options.flyTolerance) {
                if (Double.isNaN(inBandSince)) inBandSince = time;
                if (time - inBandSince >= options.window) {
                    if (Double.isFinite(dipStart)) {
                        verification = "TEST dip " + dips + " minimum=" + lowest
                                + " RPM; recovery=" + (inBandSince - dipStart) + " s";
                        dipStart = Double.NaN;
                    } else if (!armed && dips == 0) verification = "TEST ready for a manual feed";
                    armed = true;
                }
            } else {
                inBandSince = Double.NaN;
                if (armed && rpm < options.testRPM - options.flyTolerance) {
                    dips++;
                    dipStart = time;
                    lowest = rpm;
                    armed = false;
                    verification = "TEST dip " + dips + " awaiting recovery";
                }
            }
            if (Double.isFinite(dipStart)) lowest = Math.min(lowest, rpm);
        }
        if (Double.isFinite(dipStart)) verification = "TEST dip " + dips + " minimum=" + lowest
                + " RPM; recovery incomplete at test end";
    }

    private Metrics turretLeg(double goal) throws InterruptedException {
        Metrics m = new Metrics();
        double direction = Math.signum(goal - turret.getAngleDegrees());
        TurretPosConfig.targetAngleDegrees = goal;
        double start = now();
        double duration = options.hold;
        if (TurretPosConfig.profileSpeedDegreesPerSecond > 0) {
            duration += Math.abs(goal - turret.getAngleDegrees()) / TurretPosConfig.profileSpeedDegreesPerSecond
                    + 2 * TurretPosConfig.profileSpeedDegreesPerSecond / TurretPosConfig.profileAccelerationDegreesPerSecond2;
        }
        final double steadyStart = duration - options.window;
        runFor(duration, () -> m.add(turret.getAngleDegrees(), goal, direction,
                now() - start >= steadyStart));
        return m;
    }

    private Metrics flywheelLeg(double goal, Metrics hold, Sample extra) throws InterruptedException {
        Metrics m = new Metrics();
        double initial = flywheel.getRPM();
        double direction = Math.signum(goal - initial);
        double rate = FlywheelConfig.targetRampRPMPerSecond;
        double duration = Math.abs(goal - initial) / Math.max(1.0, rate) + options.hold;
        double start = now();
        FlywheelConfig.targetRPM = goal;
        FlywheelConfig.enablePID = true;
        runFor(duration, () -> {
            m.add(flywheel.getRPM(), goal, direction, now() - start >= duration - options.window);
            recordHold(hold);
            if (extra != null) extra.take();
        });
        return m;
    }

    private void coast() throws InterruptedException { coast(null); }

    private void coast(Metrics hold) throws InterruptedException {
        FlywheelConfig.targetRPM = 0;
        FlywheelConfig.targetPower = 0;
        double start = now();
        double stoppedSince = Double.NaN;
        while (true) {
            tick();
            recordHold(hold);
            double stoppedRPM = Math.min(5.0, TurretPosConfig.flywheelSpinThresholdTicksPerSec
                    * 60.0 / FlyWheelSubsystem.TICKS_PER_REV * 0.8);
            if (Math.abs(flywheel.getRPM()) <= Math.max(0.5, stoppedRPM)) {
                if (Double.isNaN(stoppedSince)) stoppedSince = now();
                if (now() - stoppedSince >= 0.5) break;
            } else {
                stoppedSince = Double.NaN;
            }
            if (now() - start > options.coastTimeout) {
                throw new TuningStopped("Flywheel coast-down timeout");
            }
        }
        flywheel.resetController();
    }

    private void recordHold(Metrics m) {
        if (m != null) {
            m.maxHoldError = Math.max(m.maxHoldError,
                    Math.abs(turret.getAngleDegrees() - TurretPosConfig.targetAngleDegrees));
        }
    }

    private void runFor(double seconds, Sample sample) throws InterruptedException {
        double end = now() + seconds;
        while (now() < end) {
            tick();
            if (sample != null) sample.take();
        }
    }

    private void tick() throws InterruptedException {
        double time = now();
        if (!opModeIsActive() || commands.poll(gamepad1.a, gamepad1.b, true) == Action.STOP) {
            throw new TuningStopped("Operator stop");
        }
        // Track and ignore non-stop Dashboard changes and A presses while busy.
        if (time - lastTick > 0.25) throw new TuningStopped("Control loop paused over 250 ms");
        if (time - actionStart > 3600) throw new TuningStopped("60 minute action timeout");
        lastTick = time;
        double rpm = flywheel.getRPM();
        double angle = turret.getAngleDegrees();
        if ((!turretOnlyTrial && !Double.isFinite(rpm)) || !Double.isFinite(angle)
                || !Double.isFinite(turret.getTicksPerSec())) {
            throw new TuningStopped("Invalid encoder feedback");
        }
        String rpmStop = turretOnlyTrial ? null
                : flywheelRPMStopReason(rpm, options.maxRPM, flywheel.getPower());
        if (rpmStop != null) throw new TuningStopped(rpmStop);
        if (Math.abs(angle - TurretPosConfig.targetAngleDegrees) > options.maxTurretError) {
            throw new TuningStopped("Turret error limit");
        }
        if (!turretOnlyTrial && FlywheelConfig.targetRPM > 300 && flywheel.getPower() > 0.20 && rpm < 5) {
            if (Double.isNaN(stalledSince)) stalledSince = time;
            if (time - stalledSince > 1.5) throw new TuningStopped("Flywheel stalled / encoder not responding");
        } else {
            stalledSince = Double.NaN;
        }
        if (turretOnlyTrial) flywheel.setPower(0);
        else flywheel.periodic();
        // Consume the newest measured velocity for acceleration compensation.
        turret.periodic();
        if (time - lastDisplay >= 0.1) {
            lastDisplay = time;
            appendLog(time, rpm, angle);
            display();
        }
        sleep(10);
    }

    /** Passive rotation during turret motion/coast-down does not establish motor direction. */
    static String flywheelRPMStopReason(double rpm, double maxRPM, double appliedPower) {
        if (Math.abs(rpm) > maxRPM) return "Flywheel RPM limit exceeded: rpm=" + rpm + "; limit=" + maxRPM;
        if (rpm < -30 && appliedPower > 0.0) {
            return "Flywheel encoder direction reversed while powered: rpm=" + rpm;
        }
        return null;
    }

    private void appendLog(double time, double rpm, double angle) {
        if (log != null && logSamples++ < 15000) {
            log.append(time - actionStart).append(',').append(phase).append(',')
                        .append(FlywheelConfig.targetRPM).append(',').append(flywheel.getProfiledTargetRPM()).append(',')
                        .append(rpm).append(',').append(flywheel.getTicksPerSec()).append(',')
                        .append(turret.getFlywheelAcceleration()).append(',')
                        .append(TurretPosConfig.targetAngleDegrees).append(',').append(angle).append(',')
                        .append(flywheel.getPower()).append(',').append(turret.getPower()).append(',')
                        .append(turret.getAppliedFlywheelCompensation()).append('\n');
        }
    }

    private void display() {
        output.addData("AutoTune/Status", status);
        output.addData("AutoTune/Dashboard request number", REQUEST);
        output.addData("AutoTune/Last request", lastRequest);
        output.addData("AutoTune/Phase", phase);
        output.addData("AutoTune/Last trial", lastTrial);
        output.addData("AutoTune/Verification", verification);
        output.addData("AutoTune/Last stop", lastStop);
        output.addData("AutoTune/RPM", flywheel.getRPM());
        output.addData("AutoTune/Motor ticks per second", flywheel.getTicksPerSec());
        output.addData("AutoTune/Angle degrees", turret.getAngleDegrees());
        output.addData("AutoTune/Flywheel power", flywheel.getPower());
        output.addData("AutoTune/Turret power", turret.getPower());
        output.addData("AutoTune/CSV", LOG_FILE);
        output.addLine("REQUEST: 1=All 2=Turret 3=Flywheel 4=Compensation 5=Verify 6=Test");
        output.addLine("7=Apply 8=Save results 9=Load results 10=Stop. A=RUN_ALL; B=Stop.");
        output.update();
    }

    private void stopMotors() {
        FlywheelConfig.enablePID = false;
        FlywheelConfig.setByDistance = false;
        FlywheelConfig.targetRPM = 0;
        FlywheelConfig.targetPower = 0;
        TurretPosConfig.enablePID = false;
        TurretPosConfig.solveAngle = false;
        TurretPosConfig.targetPower = 0;
        if (flywheel != null) flywheel.setPower(0);
        if (turret != null) turret.setPower(0);
    }

    private static void merge(Metrics total, Metrics leg) {
        total.samples += leg.samples;
        total.steadySamples += leg.steadySamples;
        total.squaredError += leg.squaredError;
        total.maxSteadyError = Math.max(total.maxSteadyError, leg.maxSteadyError);
        total.maxOvershoot = Math.max(total.maxOvershoot, leg.maxOvershoot);
    }

    private static double now() { return System.nanoTime() * 1e-9; }
    private interface Sample { void take(); }
    private static final class TuningStopped extends RuntimeException {
        TuningStopped(String message) { super(message); }
    }

    /** Snapshot Dashboard limits once; malformed values must fail before either motor moves. */
    static final class Options {
        final double maxRPM = checked(MAX_RPM, 1500, 6000);
        final double flyPower = checked(FLYWHEEL_POWER_LIMIT, 0.1, 1);
        final double turretPower = checked(TURRET_POWER_LIMIT, 0.05, 0.8);
        final double step = checked(TURRET_STEP_DEGREES, 2, 60);
        final double maxTurretError = checked(MAX_TURRET_ERROR_DEGREES, step * 2 + 1, 150);
        final double ramp = checked(RAMP_RPM_PER_SECOND, 100, 2000);
        final double tuningMinRPM = checkedNamed("TUNING_MIN_RPM", TUNING_MIN_RPM, 100, 6000);
        final double tuningMaxRPM = checkedNamed("TUNING_MAX_RPM", TUNING_MAX_RPM, tuningMinRPM + 1, 6000);
        double tuningRPM(double fraction) { return tuningMinRPM + fraction * (tuningMaxRPM - tuningMinRPM); }
        final double flyMinP = checkedNamed("FLYWHEEL_MIN_P", FLYWHEEL_MIN_P, 0.000001, 1);
        final double turretMinP = checkedNamed("TURRET_MIN_P", TURRET_MIN_P, 0.000001, 1);
        final double flyPSeed = checked(FLYWHEEL_P_SEED, 0, 1);
        final double turretPSeed = checked(TURRET_P_SEED, 0, 1);
        final double hold = checked(HOLD_SECONDS, 2, 10);
        final double window = checked(STEADY_WINDOW_SECONDS, 0.5, hold - 0.25);
        final double coastTimeout = checked(COAST_TIMEOUT_SECONDS, 5, 60);
        final double flyTolerance = checked(FLYWHEEL_ACCEPTABLE_ERROR_RPM, 1, 50);
        final double preferredRPM = checked(FLYWHEEL_PREFERRED_ERROR_RPM, 1, flyTolerance);
        final double turretTolerance = checked(TURRET_ACCEPTABLE_ERROR_DEGREES, 0.05, 0.99);
        final double flyOvershoot = checked(FLYWHEEL_OVERSHOOT_ALLOWANCE_RPM, 0, 50);
        final double turretOvershoot = checked(TURRET_OVERSHOOT_ALLOWANCE_DEGREES, 0, 1);
        final double testRPM;
        final double testAngle;
        final double testSeconds;

        Options(Action command) {
            if (command != Action.TUNE_TURRET && command != Action.TEST && tuningMaxRPM >= maxRPM * 0.95)
                throw new IllegalArgumentException("TUNING_MAX_RPM must be below 95% of MAX_RPM");
            // Manual TEST settings must not prevent RUN_ALL or a tuning stage from starting.
            testRPM = command == Action.TEST
                    ? checkedNamed("TEST_RPM", TEST_RPM, 0, maxRPM * 0.85) : 0;
            testAngle = command == Action.TEST
                    ? checkedNamed("TEST_ANGLE_DEGREES", TEST_ANGLE_DEGREES, -3600, 3600) : 0;
            testSeconds = command == Action.TEST
                    ? checkedNamed("TEST_SECONDS", TEST_SECONDS, 1, 60) : 0;
        }

        private static double checkedNamed(String name, double value, double min, double max) {
            if (!Double.isFinite(value) || value < min || value > max) {
                throw new IllegalArgumentException(name + "=" + value + "; expected " + min + ".." + max);
            }
            return value;
        }

        private static double checked(double value, double min, double max) {
            if (!Double.isFinite(value) || value < min || value > max) {
                throw new IllegalArgumentException("Invalid test setting " + value + "; expected " + min + ".." + max);
            }
            return value;
        }
    }
}
