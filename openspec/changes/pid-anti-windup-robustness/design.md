## Context

The SmartSaver project runs on an STM32F407 (168 MHz Cortex-M4, single-precision FPU) controlling up to 4 DC motors via PID speed loops, plus a visual-tracking outer PID loop. The current `pid.c` implementation is a textbook PID with two modes (positional and incremental/delta) but lacks anti-windup beyond simple output clamping. The hardcoded I-term deadband (±300) is tuned for motor RPM but makes no sense for the visual-tracking pixel-domain PID.

The serial tuner (`llm-pid-tuner.c`) streams CSV telemetry and accepts PID parameter commands via USART1. When parameters are changed at runtime, no state re-initialization occurs, which can cause output transients.

**Constraints:**
- Bare-metal C, no RTOS for the PID layer (TIM7 ISR calls PID_Calc in the motor ISR context)
- Float operations use hardware FPU but division is still relatively expensive
- PID_Calc is called once per motor per control tick (~10ms); 4 motors + 1 visual PID = 5 calls/tick
- RAM is limited (192 KB total, but the PID struct must be lean)
- Serial protocol must remain backward-compatible

## Goals / Non-Goals

**Goals:**
- Prevent integrator windup when PID output hits the PWM saturation limit (`max_out`)
- Eliminate derivative kick on setpoint changes by computing D from the process variable
- Ensure runtime PID parameter changes produce no output transient
- Make the I-term deadband configurable per PID instance, exposed through the serial tuner

**Non-Goals:**
- Full auto-tuning (Ziegler-Nichols, relay feedback) — that stays with the LLM host
- Gain scheduling or adaptive control
- Feedforward path addition
- Changing the CSV telemetry format
- Observer-based or model-predictive control

## Decisions

### D1: Anti-windup method — Back-calculation (tracking)

**Choice:** Back-calculation with a configurable tracking gain `Kb`.

When `|out_raw| > max_out`, the excess is fed back to the I term:
```
excess = out_raw - clamped_out
Iout -= Kb * excess
```

**Alternatives considered:**
- *Clamping only (current)*: Prevents output from exceeding limits but doesn't stop the I term from growing internally. Rejected — this is the problem we're solving.
- *Conditional integration*: Freeze I accumulation when saturated. Simpler but slower to unwind. Rejected — back-calculation unwinds the I term proportionally to the saturation depth, returning to linear operation faster.
- *Clamping + I-term clamping*: Clamp `Iout` to `max_iout`. Already present but insufficient alone.

**Rationale:** Back-calculation is the industry-standard approach (Åström/Hägglund). It smoothly transitions out of saturation and the tracking gain `Kb` can be tuned (default `Kb = 1/Ti = Ki/Kp` for a standard-form PID, or an independent constant).

### D2: Derivative-on-measurement

**Choice:** Change the D term from `Kd * (err[k] - err[k-1])` to `Kd * (measurement[k-1] - measurement[k])`.

**Rationale:** When the setpoint changes stepwise, `derr` has an impulse which produces a large D spike — exactly the "derivative kick" we want to avoid. Computing D on the measurement change eliminates this: `Dout = Kd * (prev_now - now)` which is mathematically equivalent in steady-state but ignores setpoint changes.

For the delta (incremental) mode, the existing formula `Kd * (err[0] - 2*err[1] + err[2])` already approximates derivative-on-measurement when the setpoint is constant. We standardize both modes to use explicit derivative-on-measurement.

**Note:** Setpoint-weighting (where users can choose the D-on-error vs D-on-measurement ratio) is out of scope — we always use D-on-measurement.

### D3: Bumpless transfer method

**Choice:** When PID parameters (Kp, Ki, Kd) change, recalculate `Iout` to preserve the current output contribution.

For positional mode:
```
new_Iout = old_out - new_Kp * err[0] - new_Kd * (prev_now - now)
new_Iout = clamp(new_Iout, max_iout)
```

For delta mode, the accumulated `out` is preserved; only the per-step increments change going forward. No backing-out needed.

**Trigger:** The serial tuner (`apply_pid_to_motor` / visual PID update path) calls `PID_UpdateParams()` after writing new Kp/Ki/Kd. The function recalculates Iout for bumpless transfer.

### D4: Configurable I-term deadband

**Choice:** Add `float i_deadband` to the PID struct. Replace the hardcoded `±300` check with `fabsf(err[0]) < pid->i_deadband`.

Default values: `300.0f` for motor speed PID, `10.0f` (pixels) for visual tracking PID. Exposed via new serial command `IDB <value>` (applied to current tuner_motor) and `IDBALL <value>` (all motors).

### D5: PID struct extension

**Choice:** Append new fields to the end of the PID struct to avoid breaking existing initialization patterns.

```c
typedef struct {
  // ... existing fields ...
  float i_deadband;   // NEW: configurable I-term deadband
  float kb;           // NEW: back-calculation tracking gain
  float prev_measurement; // NEW: previous process variable for D-on-measurement
} PID;
```

`PID_Init` sets defaults: `i_deadband = 0.0f` (no deadband), `kb = 1.0f`, `prev_measurement = 0.0f`.

## Risks / Trade-offs

- **[Risk] Higher per-tick compute cost** → The new logic adds ~6 float operations per PID_Calc call. At 168 MHz with FPU, this is negligible (~0.1 µs). The 4-motor + visual PID workload stays well within the 10ms tick budget.
- **[Risk] `prev_measurement` undefined on first call** → First-call D term is zeroed (`prev_measurement == now` after init to `now` on first tick), avoiding a spike on startup.
- **[Trade-off] D-on-measurement cannot be toggled** → Always active. If users need D-on-error behavior, they'd need to revert. This is intentional: D-on-error is almost never desired in motion control.
- **[Risk] Back-calculation interaction with delta mode** → In delta mode the output is accumulated rather than absolute. Anti-windup still applies: clamp `out`, then back-calculate excess out of `Iout`. The per-step contribution is treated the same way.

## Open Questions

- **Kb default value**: Use `Kb = Ki / Kp` (standard form tracking gain) or a fixed constant like `1.0f`? Decision deferred to implementation testing; start with `Kb = 1.0f`.
- **Deadband serial command name**: `IDB` vs `I_DB` vs `DEADBAND`? Use `IDB` for brevity (matches existing 3-4 char command style).
