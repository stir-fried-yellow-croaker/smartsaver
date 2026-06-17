## Why

The current PID controller lacks integral anti-windup and derivative kick protection, causing output saturation, overshoot, and instability when the motor encounters large setpoint changes or load disturbances. These issues degrade the LLM tuner's ability to converge on optimal parameters, because the CSV telemetry reflects actuator saturation artifacts rather than the true system dynamics. Addressing this now will make both manual and LLM-assisted tuning more reliable.

## What Changes

- Add **integral anti-windup** via back-calculation (tracking) method: when the PID output saturates, the I term is reduced proportionally to the excess, preventing integrator windup during prolonged error conditions.
- Add **derivative-on-measurement** (instead of derivative-on-error): the D term acts on the process variable (not the error), eliminating derivative kick when the setpoint changes abruptly.
- Add **bumpless parameter transfer**: when Kp/Ki/Kd are changed at runtime (via serial commands), the internal state (Iout, last error) is re-initialized so the transition produces no output spike.
- Add a **configurable deadband on the I term** (replacing the hardcoded ±300 threshold) with a tunable parameter exposed via the serial protocol (`SETPID_IWIND <value>` or similar).

## Capabilities

### New Capabilities
- `pid-anti-windup`: Integral back-calculation anti-windup to prevent integrator saturation during output clamping.
- `pid-derivative-on-measurement`: D term computed from the process variable change (not error change) to avoid derivative kick on setpoint steps.
- `pid-bumpless-transfer`: Safe runtime PID parameter updates that re-initialize internal state to prevent output transients.
- `pid-configurable-deadband`: Replace the hardcoded I-term deadband with a configurable parameter, exposed through the serial tuner protocol.

### Modified Capabilities
<!-- None: all changes introduce new PID behaviors; existing speed-loop and visual-track PID usage is implementation detail, not spec-level requirement changes. -->

## Impact

- Affected code: `UserDrivers/PID/pid.c`, `UserDrivers/PID/pid.h` (PID struct and calc logic), `UserDrivers/Tuner/llm-pid-tuner.c` (new serial commands for deadband, parameter validation for anti-windup coefficient)
- Serial protocol: backward-compatible; new optional commands for I-term deadband and anti-windup gain
- No breaking changes to existing CSV telemetry format or motor control interfaces
