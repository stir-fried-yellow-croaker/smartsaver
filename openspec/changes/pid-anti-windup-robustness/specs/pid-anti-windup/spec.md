## ADDED Requirements

### Requirement: Back-calculation anti-windup
The PID controller SHALL implement back-calculation anti-windup to prevent integrator saturation when the computed output exceeds `max_out`. When the raw output is clamped, the excess SHALL be subtracted from the integral term proportionally to a configurable tracking gain `Kb`.

#### Scenario: Output within limits — no anti-windup action
- **WHEN** the raw PID output (`Pout + Iout + Dout`) is within `[-max_out, max_out]`
- **THEN** anti-windup SHALL NOT modify the integral term

#### Scenario: Positive saturation — back-calculation reduces I term
- **WHEN** the raw PID output exceeds `+max_out` by an excess `E = out_raw - max_out`
- **THEN** the integral term SHALL be reduced by `Kb * E` before final clamping

#### Scenario: Negative saturation — back-calculation increases I term
- **WHEN** the raw PID output is below `-max_out` by an excess `E = out_raw - (-max_out)`
- **THEN** the integral term SHALL be increased by `Kb * |E|` (i.e., `Iout += Kb * |E|`) before final clamping

#### Scenario: Tracking gain Kb is configurable
- **WHEN** `Kb` is set to a value greater than 0
- **THEN** the back-calculation rate SHALL be proportional to that value
- **AND** setting `Kb = 0` SHALL disable anti-windup (clamping-only behavior)
