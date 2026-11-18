# Flywheel and turret automatic tuning

Select **Flywheel + Turret Auto Tune** in the **Test** TeleOp group. Keep the robot stationary and the shooter unloaded. This OpMode only operates the configured `flywheel` and `turretRot` motors. INIT resets the turret encoder at its current physical position; that becomes zero.

After Driver Station START, open FTC Dashboard configuration **FlywheelTurretAutoTuneConfig**. **REQUEST is a plain integer field**, using the same numeric editor as RPM settings; it does not use an enum dropdown.

**Direct start:** after Driver Station START, press and release **A on gamepad1** to run RUN_ALL. This bypasses Dashboard request editing entirely. **B** stops.

For Dashboard control:

1. Change REQUEST to the desired number below (for example **1** for RUN_ALL), then click Dashboard **Save**.
2. The command runs once on a value change. REQUEST **stays at the number you saved**; the OpMode never writes it back to zero. No EXECUTE toggle is used.
3. Check **AutoTune/Last request**, **AutoTune/Status** and **AutoTune/Phase** for acknowledgement. To repeat the same command, save **0**, then save its number again, or use A to repeat RUN_ALL.
4. Values already present at START are ignored. If REQUEST already shows 1 when you press START, save 0 then 1, or press A.

The status changes from Ready to Received/checking settings, then shows the running stage or a validation/stop reason. Received commands and final outcomes are also logged under the Robot Controller log tag FlywheelTurretAutoTune.

| REQUEST | Action |
| --- | --- |
| 0 | Idle / no new command |
| 1 | RUN_ALL |
| 2 | TUNE_TURRET |
| 3 | TUNE_FLYWHEEL |
| 4 | TUNE_COMPENSATION |
| 5 | VERIFY |
| 6 | TEST |
| 7 | APPLY |
| 8 | SAVE results on robot |
| 9 | LOAD saved results |
| 10 | STOP |

B on gamepad1, saving **REQUEST=10**, or Driver Station STOP aborts. REQUEST=0 does **not** stop an action already running. When REQUEST remains 10, it keeps the OpMode stopped; save 0 before using A again. Requests sent during INIT and non-stop request changes/A presses while another action runs are ignored; they do not queue motion. A held through START or action completion must be released and pressed again. Invalid numbers are rejected without starting an action. Motors turn off after every action, including failures. The flywheel coasts rather than electrically braking.

Dashboard's **Save** button sends configuration edits to the running app. To persist tuning on the robot, enter **REQUEST=8** and click that button. The command number legend also appears in telemetry.

## Commands

- **RUN_ALL**: turret PID search with the flywheel stopped, flywheel feedforward identification and PID search, torque compensation identification, then combined verification.
- **TUNE_TURRET**, **TUNE_FLYWHEEL**, **TUNE_COMPENSATION**: run one stage using the current RESULT as the starting settings. Compensation-only is available even if the PID searches cannot meet the requirements.
- **VERIFY**: test the RESULT at multiple turret angles and flywheel speeds.
- **TEST**: run RESULT at TEST_RPM and TEST_ANGLE_DEGREES for TEST_SECONDS. These settings are captured at command start. There is no automatic feeder; optional shot recovery testing requires manually feeding during TEST. It is an observation test, not automatic recovery tuning.
- **APPLY**: copy RESULT into FlywheelConfig and TurretPosConfig and enable compensation for subsequent use. Motors remain off. Other OpModes can use these in-memory settings.
- **SAVE**: persist the editable RESULT in robot-controller app preferences named `flywheel_turret_autotune`. SAVE does not APPLY.
- **LOAD**: restore the saved proposal into RESULT. LOAD does not APPLY or move the motors. After a robot app restart, run LOAD then VERIFY/APPLY to reuse the values. Clearing app data removes this save.

RESULT contains the proposed gains, signed torque model, filter, spin threshold, compensation cap and flywheel setpoint ramp. Dashboard allows manual edits before TEST/VERIFY. Settings are not written into Java source and are not automatically loaded by competition OpModes.

Stages publish RESULT only when that stage succeeds. A failed full run can retain the earlier successful stages; inspect AutoTune/Status and AutoTune/Verification before applying anything. A failed compensation fit keeps the previous compensation proposal. SAVE and APPLY deliberately permit manually edited or unverified values; they do not certify performance.

## Measurements and model

Flywheel PID uses **RPM**, matching the existing subsystem. Turret PID uses **degrees**. Torque compensation uses measured flywheel **motor encoder ticks/second** and filtered **ticks/second squared**, including coasting with the flywheel PID disabled:

`turret power = position PIDF + holdingPower + velocityGain * abs(motorVelocity) + accelerationGain * motorAcceleration`

Slowdown uses its separately fitted decelerationGain, retaining the acceleration's sign. Compensation switches off below spinThresholdTicksPerSecond and is bounded by maxCompensationPower. The estimator updates even when compensation is disabled, avoiding an enable-time derivative spike. The normal flywheel direction must produce positive encoder velocity.

Steady power is measured at 25%, 50% and 80% of MAX_RPM. A speed term is retained only if it explains at least 25% of the measured steady-power variance. Acceleration and deceleration residual power are fit separately at two ramp rates. Only nearly stationary, unsaturated turret samples during the interior of each ramp are used. Insufficient excitation or drifting/saturated feedback produces a failure rather than invented coefficients. This is empirical identification: bearing friction, backlash and delayed feedback can prevent a useful fit.

Both PID searches evaluate 18 P/PD/PI/PID candidates, testing both rising and falling setpoints. The turret's position kF is set to zero. The flywheel kF is estimated from stable open-loop power/speed samples. Search P centers can be set with FLYWHEEL_P_SEED and TURRET_P_SEED; zero uses measured flywheel kF and existing turret kP respectively. Factors are 0.5, 1, 2; derivative times 0, 0.04, 0.12 seconds; integral rates 0, 0.2 per second. This is a bounded search, not a guarantee of finding every possible acceptable controller.

The runtime subsystems use the same gains and compensation as the tuner. A saved ramp rate also applies to normal flywheel setpoints. Zero RPM requests cut power immediately. The PID integral contribution is limited to +/-0.15 power in both subsystems; otherwise SolversLib's default +/-1 raw error-integral bound would make small RPM-based I gains ineffective.

## Limits and interpretation

Defaults: 2500 RPM hard ceiling, 0.85 flywheel power, 0.40 turret power, +/-20 degree test offsets, 60 degree maximum instantaneous turret target error, 600 RPM/s ramp, 3 second plateaus, 1 second steady measurement windows. The error guard must exceed twice the configured turret step because a trial moves from +step to -step. Action settings are validated and frozen at command start. TEST_RPM, TEST_ANGLE_DEGREES and TEST_SECONDS are validated only for manual TEST, so unused manual values cannot prevent automatic tuning from starting.

Flywheel plateau acceptance uses the **worst sampled error**, at most 50 RPM; candidates reaching 20 RPM receive preference. Turret plateau error must be at most 0.9 degrees and combined spin-up/holding/slowdown drift must remain below 0.9 degrees. Current transition overshoot allowances are **20 RPM for the flywheel** and **0.2 degrees for the turret**. These are separate from steady error limits. Set an overshoot allowance to zero to reject any measured target crossing; encoder noise may then reject all candidates.

Verification covers flywheel speeds of 30%, 80%, 45% of MAX_RPM at the initial turret angle and +/-step. It also observes turret drift throughout full coast-down. It does not certify untested loads, speeds, battery voltages, or future shots, and cannot guarantee zero overshoot in all circumstances. Expect several minutes for RUN_ALL; an action stops after 20 minutes.

Stop guards include invalid encoder data, reversed flywheel velocity while positive flywheel power is applied, RPM ceiling in either direction (including when unpowered), turret target error, stalled flywheel, control-loop pauses over 250 ms, and coast-down timeout. Passive reverse rotation during turret movement or coast-down does not by itself indicate an encoder direction fault. MAX_RPM cannot be raised beyond 2500 in this OpMode. Per-instance power limits only affect the tuning OpMode; normal subsystem instances retain their normal full output range.

If RUN_ALL moves the turret twice and returns to Idle with the older message `Flywheel RPM limit / encoder direction`, the former unconditional `rpm < -30` guard could have fired during the negative turret step even with flywheel power zero. Mechanical back-drive or encoder cross-wiring can produce that reading; verify the cause on the robot. The updated `AutoTune/Last stop` preserves the interrupted phase, measured RPM/ticks per second, applied flywheel power and targets. A final CSV sample is also captured at the fault. An encoder direction stop **while powered** still requires checking motor/encoder direction and wiring before retrying.

Idle is the cleanup state after a stop, not a successful completion. Subsystem telemetry entries can retain their final control-loop values while idle because subsystem periodic methods no longer run; use the live `AutoTune/` angle, RPM and power fields. `AutoTune/Last trial` is only a completed candidate summary, so no completed trials means the stop occurred before a candidate finished its three moves.

## Results and logs

Plot measured RPM, motor ticks/s, turret angle, flywheel acceleration, motor powers and compensation in FTC Dashboard. AutoTune/Last trial reports measured plateau error and overshoot; AutoTune/Verification reports the combined result.

Each motion command writes the latest sampled CSV to the robot's FIRST/settings/**FlywheelTurretAutoTune-last.csv**, after turning motors off. It contains phase labels, targets, measurements and powers at roughly 10 Hz (control runs around 100 Hz). The next motion command overwrites this CSV; copy it off the robot if needed. SAVE/LOAD/APPLY do not overwrite the latest CSV.

Build and host tests validate the estimator, acceptance rules and configuration handling. Actual motor direction, physical performance and the chosen gains must be verified on the robot.

During the turret PID search (including the first stage of RUN_ALL), flywheel power is held at zero, compensation is disabled, and flywheel RPM guards and coast waits are skipped because turret motion mechanically rotates the flywheel. Flywheel guards resume for subsequent stages. Each turret candidate attempts to return to the original center with the seed gains, but residual setup error no longer aborts the turret search. Candidate acceptance still uses the original absolute targets and unchanged error/overshoot tolerances; turret feedback, error, operator-stop and timing guards remain active.
