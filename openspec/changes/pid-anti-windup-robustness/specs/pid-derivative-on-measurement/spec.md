## ADDED Requirements

### Requirement: Derivative acts on process variable
The PID controller SHALL compute the derivative (D) term from the change in the process variable (measurement), not from the change in error. This eliminates derivative kick when the setpoint changes abruptly.

#### Scenario: Setpoint step — no derivative kick
- **WHEN** the setpoint changes by a step of magnitude `ΔS` while the process variable remains constant
- **THEN** the derivative term SHALL remain unchanged (zero contribution from the setpoint step)

#### Scenario: Process variable change — normal derivative response
- **WHEN** the process variable changes by `ΔM` between consecutive samples
- **THEN** the derivative term SHALL equal `-Kd * ΔM` for positional mode

#### Scenario: Steady-state — D-on-measurement equals D-on-error
- **WHEN** both setpoint and process variable are constant
- **THEN** the derivative term computed from measurement change SHALL equal the value that would be computed from error change

#### Scenario: Delta mode derivative-on-measurement
- **WHEN** the PID is in DELTA mode
- **THEN** the incremental D contribution SHALL use `Kd * (prev_measurement - measurement)` instead of `Kd * (err[0] - 2*err[1] + err[2])`
