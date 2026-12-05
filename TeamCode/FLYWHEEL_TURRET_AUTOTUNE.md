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
- **TEST**: run RESULT at TEST_RPM and TEST_ANGLE_DEGREES for TEST_SECONDS. These settings are captured at command start. There is no automatic feeder; optional shot recovery testing requires manually feeding during TEST. After a full window in tolerance, TEST detects dips below the RPM band. Verification reports the minimum RPM and time from the first below-band sample to sustained re-entry. A dip still recovering at timeout is reported as incomplete. These measurements include any disturbance that crosses the threshold.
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

Flywheel feedforward uses stable open-loop power and RPM samples. The flywheel and turret gain searches are described below.

The runtime subsystems use the same gains and compensation as the tuner. A saved ramp rate also applies to normal flywheel setpoints. Zero RPM requests cut power immediately. The PID integral contribution is limited to +/-0.15 power in both subsystems; otherwise SolversLib's default +/-1 raw error-integral bound would make small RPM-based I gains ineffective.

## Limits and interpretation

Defaults: 2500 RPM hard ceiling, 0.85 flywheel power, 0.40 turret power, +/-20 degree test offsets, 60 degree maximum instantaneous turret target error, 600 RPM/s ramp, 3 second plateaus, 1 second steady measurement windows. The error guard must exceed twice the configured turret step because a trial moves from +step to -step. Action settings are validated and frozen at command start. TEST_RPM, TEST_ANGLE_DEGREES and TEST_SECONDS are validated only for manual TEST, so unused manual values cannot prevent automatic tuning from starting.

Flywheel plateau acceptance uses the **worst sampled error**, at most 50 RPM by default. Turret plateau error must be at most 0.9 degrees and combined spin-up/holding/slowdown drift must remain below 0.9 degrees. Current transition overshoot allowances are **20 RPM for the flywheel** and **0.2 degrees for the turret**. These are separate from steady error limits. Set an overshoot allowance to zero to reject any measured target crossing; encoder noise may then reject all candidates.

Verification covers flywheel speeds of 30%, 80%, 45% of MAX_RPM at the initial turret angle and +/-step. It also observes turret drift throughout full coast-down. It does not certify untested loads, speeds, battery voltages, or future shots, and cannot guarantee zero overshoot in all circumstances. Expect several minutes for RUN_ALL; an action stops after 20 minutes.

Stop guards include invalid encoder data, reversed flywheel velocity while positive flywheel power is applied, RPM ceiling in either direction (including when unpowered), turret target error, stalled flywheel, control-loop pauses over 250 ms, and coast-down timeout. Passive reverse rotation during turret movement or coast-down does not by itself indicate an encoder direction fault. MAX_RPM cannot be raised beyond 2500 in this OpMode. Per-instance power limits only affect the tuning OpMode; normal subsystem instances retain their normal full output range.

If RUN_ALL moves the turret twice and returns to Idle with the older message `Flywheel RPM limit / encoder direction`, the former unconditional `rpm < -30` guard could have fired during the negative turret step even with flywheel power zero. Mechanical back-drive or encoder cross-wiring can produce that reading; verify the cause on the robot. The updated `AutoTune/Last stop` preserves the interrupted phase, measured RPM/ticks per second, applied flywheel power and targets. A final CSV sample is also captured at the fault. An encoder direction stop **while powered** still requires checking motor/encoder direction and wiring before retrying.

Idle is the cleanup state after a stop, not a successful completion. Subsystem telemetry entries can retain their final control-loop values while idle because subsystem periodic methods no longer run; use the live `AutoTune/` angle, RPM and power fields. `AutoTune/Last trial` is only a completed candidate summary, so no completed trials means the stop occurred before a candidate finished its three moves.

## Results and logs

Plot measured RPM, motor ticks/s, turret angle, flywheel acceleration, motor powers and compensation in FTC Dashboard. AutoTune/Last trial reports measured plateau error and overshoot; AutoTune/Verification reports the combined result.

Each motion command writes the latest sampled CSV to the robot's FIRST/settings/**FlywheelTurretAutoTune-last.csv**, after turning motors off. It contains phase labels, targets, measurements and powers at roughly 10 Hz (control runs around 100 Hz). The next motion command overwrites this CSV; copy it off the robot if needed. SAVE/LOAD/APPLY do not overwrite the latest CSV.

Build and host tests validate the estimator, acceptance rules and configuration handling. Actual motor direction, physical performance and the chosen gains must be verified on the robot.

During the turret PID search (including the first stage of RUN_ALL), flywheel power is held at zero, compensation is disabled, and flywheel RPM guards and coast waits are skipped because turret motion mechanically rotates the flywheel. Flywheel guards resume for subsequent stages. Each turret candidate attempts to return to the original center with the seed gains, but residual setup error no longer aborts the turret search. Candidate acceptance still uses the original absolute targets and unchanged error/overshoot tolerances; turret feedback, error, operator-stop and timing guards remain active.

## Adaptive PID search

The turret uses four rounds of measured coordinate search, tuning P, then D, then I. The next round uses the best measured score even when it has not yet passed. Search steps expand after an improvement and shrink otherwise. Scores include tracking error, steady error and overshoot. Only passing gains that also pass a different validation sequence are published. The selected result is shown in Last trial. Hardware behavior may still prevent any candidate passing.

Turret breakaway is measured in both directions (unless a P seed is supplied) to initialize the search; it is not a feedforward term. Turret kF is always zero in the controller. Turret targets use a 30 degree/s, 60 degree/s² profile and D uses filtered measured velocity. Profile settings are part of RESULT, APPLY and saved proposals; older proposals default to no profile. Integral power remains bounded. Flywheel tuning retains measured kF and its RPM ramp. Flywheel torque compensation remains a separate stage.

The default turret overshoot is two encoder ticks, 720 / TICKS_PER_REV degrees (approximately 0.446°), replacing the older 0.2° default above. Each adaptive search uses 24 trials plus independent validation. RUN_ALL can take considerably longer than the old search; the overall action timeout is now 60 minutes. Operator stop, power, feedback and turret-error guards remain active. Flywheel RPM checks remain disabled only in the turret identification stage.

Flywheel feedforward identification starts at 20% power and advances in 10% increments through 80%, then to the configured power limit. Duplicate capped levels are skipped. A plateau below 100 RPM or with fewer than ten stable samples is skipped rather than aborting the first low-power test. At least three usable power levels are required; the RPM/direction guards remain active. Phase reports power and usable-point count, and insufficient-data failures include the last mean RPM.

FLYWHEEL_MIN_P and TURRET_MIN_P are independent Dashboard search floors (0.000001 through 1). Defaults preserve the previous lower bound. Raise each floor to a value established by manual testing to avoid weak candidates. Seeds below the floor are raised to it; bounds are frozen at command start. Repeated gain combinations are skipped, so searches may use fewer than 24 trials. These floors do not restrict manual subsystem settings.

Flywheel identification checks a rolling steady window after one full window and again every quarter window, up to HOLD_SECONDS + 1 second per power level. It evaluates every sample in that window instead of gating individual samples by instantaneous acceleration. Each half needs at least five samples. The difference between half-window means must be at most max(40 RPM, 3% of mean speed), and whole-window standard deviation at most max(40 RPM, 5% of mean speed). Mean speed must remain at least 100 RPM. Skipped levels report sample count, mean, drift and deviation; three accepted levels are still required.

TUNING_MIN_RPM=1800 and TUNING_MAX_RPM=2250 now define the automatic flywheel target range, independent of MAX_RPM. The flywheel search keeps measured kF, sets I and D to zero, and starts P at its seed or measured kF, respecting FLYWHEEL_MIN_P. It settles at the quarter-range target and steps to the three-quarter target. Overshoot immediately rejects the step. Both targets require a continuous steady window within tolerance before HOLD_SECONDS expires after the profile reaches its target. Slow responses double P until an overshoot brackets the search, then the tuner bisects. Continuous under-speed at the power limit ends screening. Candidates run back-to-back at speed. A passing candidate coasts to rest and must pass five validation targets before publication. Use REQUEST=6 to measure recovery under a manually applied load. Compensation identification and combined verification use this same range. Startup, coast-down and open-loop feedforward identification can operate outside it. The high target must remain below 95% of MAX_RPM.
