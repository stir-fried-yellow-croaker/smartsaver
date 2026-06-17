## ADDED Requirements

### Requirement: Configurable I-term deadband per PID instance
Each PID instance SHALL have a configurable `i_deadband` parameter that defines an error window within which the integral term does not accumulate. This replaces the hardcoded ±300 threshold in the current implementation.

#### Scenario: Error within deadband — I term frozen
- **WHEN** the absolute error `|err[0]|` is less than `i_deadband`
- **THEN** the integral term SHALL NOT accumulate (no change to Iout from this tick)

#### Scenario: Error outside deadband — I term accumulates normally
- **WHEN** the absolute error `|err[0]|` is greater than or equal to `i_deadband`
- **THEN** the integral term SHALL accumulate by `Ki * err[0]` as normal

#### Scenario: Default deadband values
- **WHEN** a PID instance is initialized without specifying `i_deadband`
- **THEN** the deadband SHALL default to `0.0f` (no deadband, I term always active)

#### Scenario: Serial command sets motor deadband
- **WHEN** the serial command `IDB <value>` is received and the current tuner target is a motor (A/B/C/D)
- **THEN** the I-term deadband for that motor's PID SHALL be updated to `<value>`

#### Scenario: Serial command sets visual tracking deadband
- **WHEN** the serial command `IDB <value>` is received and the current tuner target is 'V' (visual tracking)
- **THEN** the I-term deadband for the visual tracking PID SHALL be updated to `<value>`

#### Scenario: Serial command sets all motor deadbands
- **WHEN** the serial command `IDBALL <value>` is received
- **THEN** the I-term deadband for all four motors' PID instances SHALL be updated to `<value>`
