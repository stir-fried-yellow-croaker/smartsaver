## 1. PID struct extension (pid.h)

- [ ] 1.1 Add `i_deadband`, `kb`, and `prev_measurement` fields to the PID struct
- [ ] 1.2 Update `PID_Init` signature to accept `i_deadband` and `kb`, or initialize them to safe defaults (i_deadband=0.0f, kb=1.0f, prev_measurement=0.0f)
- [ ] 1.3 Update all existing `PID_Init` call sites in motor.c and visual_track.c to pass appropriate defaults (motor: i_deadband=300.0f, kb=1.0f; visual: i_deadband=10.0f, kb=1.0f)

## 2. Anti-windup in PID_Calc (pid.c)

- [ ] 2.1 Compute raw output (`Pout + Iout + Dout`) before clamping, then back-calculate excess into Iout using `Kb`
- [ ] 2.2 Apply anti-windup in POSITION mode: clamp raw → back-calculate → clamp Iout → reassemble output
- [ ] 2.3 Apply anti-windup in DELTA mode: clamp accumulated `out` → back-calculate excess from Iout
- [ ] 2.4 Verify that setting `Kb = 0.0f` disables anti-windup (existing clamping-only behavior)

## 3. Derivative-on-measurement (pid.c)

- [ ] 3.1 Store `prev_measurement` each tick: save current `now` before overwriting
- [ ] 3.2 Change POSITION mode D term to `Kd * (prev_measurement - now)`
- [ ] 3.3 Change DELTA mode D term to `Kd * (prev_measurement - now)` instead of `Kd * (err[0] - 2*err[1] + err[2])`
- [ ] 3.4 On first call after init (prev_measurement == now), D term SHALL be zero

## 4. Configurable I-term deadband (pid.c)

- [ ] 4.1 Replace hardcoded `if (pid->err[0] < 300 && pid->err[0] > -300)` with `fabsf(pid->err[0]) >= pid->i_deadband`
- [ ] 4.2 Apply deadband in both POSITION and DELTA modes
- [ ] 4.3 Ensure `i_deadband == 0.0f` means the I term always accumulates (backward-compatible default for new PIDs)

## 5. Bumpless parameter transfer (pid.c + pid.h)

- [ ] 5.1 Add `PID_UpdateParams(PID *pid, float new_kp, float new_ki, float new_kd)` function
- [ ] 5.2 In positional mode: recalculate Iout from current output minus new P and D contributions, then clamp
- [ ] 5.3 In delta mode: preserve accumulated output; new gains take effect next tick
- [ ] 5.4 Reset `prev_measurement` to `now` on parameter change to avoid a spurious D spike

## 6. Serial protocol extensions (llm-pid-tuner.c / llm-pid-tuner.h)

- [ ] 6.1 Add `IDB <value>` command: updates I-term deadband for the current tuner target (motor A/B/C/D or visual V)
- [ ] 6.2 Add `IDBALL <value>` command: updates I-term deadband for all four motors
- [ ] 6.3 Add `KB <value>` command: updates anti-windup tracking gain for the current tuner target
- [ ] 6.4 Add `KBALL <value>` command: updates anti-windup tracking gain for all four motors
- [ ] 6.5 Update `STATUS` output to include `i_deadband` and `kb` values
- [ ] 6.6 Update `RESET` to restore default `i_deadband` and `kb` values
- [ ] 6.7 Update `apply_pid_to_motor` and visual PID update paths to call `PID_UpdateParams` for bumpless transfer

## 7. Integration and validation

- [ ] 7.1 Verify motor speed-loop initialization with new PID defaults at startup
- [ ] 7.2 Verify visual tracking PID initialization with new defaults at startup
- [ ] 7.3 Verify serial commands `IDB`, `IDBALL`, `KB`, `KBALL` parse and apply correctly
- [ ] 7.4 Verify RESET restores all new parameters to defaults
- [ ] 7.5 Verify CSV telemetry format is unchanged (no regression)
- [ ] 7.6 Build firmware and confirm no new warnings or errors
