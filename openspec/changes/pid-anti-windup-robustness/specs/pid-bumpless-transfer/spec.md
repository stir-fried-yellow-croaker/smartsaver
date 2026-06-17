## ADDED Requirements

### Requirement: Bumpless PID parameter transfer
When PID gains (Kp, Ki, Kd) are changed at runtime, the PID controller SHALL re-initialize its internal state so that the output does not experience a discontinuous jump. The integral term SHALL be backed out and recalculated to preserve the current output contribution.

#### Scenario: Kp change — Iout recalculated
- **WHEN** Kp is changed from `old_Kp` to `new_Kp` via a runtime parameter update
- **THEN** the integral term SHALL be set to `current_out - new_Kp * err[0] - Dout`
- **AND** the output SHALL remain continuous at the next PID_Calc call

#### Scenario: Ki change — no immediate output discontinuity
- **WHEN** Ki is changed at runtime
- **THEN** the output SHALL remain continuous; only subsequent error accumulations SHALL use the new Ki

#### Scenario: Kd change — Iout recalculated
- **WHEN** Kd is changed from `old_Kd` to `new_Kd` via a runtime parameter update
- **THEN** the integral term SHALL be set to `current_out - Pout - new_Kd * D_contribution`
- **AND** the output SHALL remain continuous at the next PID_Calc call

#### Scenario: Multiple parameters changed simultaneously
- **WHEN** Kp, Ki, and Kd are all changed in a single update
- **THEN** the integral term SHALL be recalculated once using all new values
- **AND** the new output SHALL equal the previous output (no transient)

#### Scenario: Delta mode bumpless transfer
- **WHEN** the PID is in DELTA mode and parameters are changed
- **THEN** the accumulated output SHALL be preserved; only per-step increments going forward SHALL use the new gains
