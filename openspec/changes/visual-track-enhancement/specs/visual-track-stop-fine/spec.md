## ADDED Requirements

### Requirement: Micro-adjustment during stop monitor
When in STOP_MONITOR state, the system SHALL perform small rotational corrections if the blob drifts off-center, without using PID integral accumulation.

#### Scenario: Blob drifts left of center during stop
- **WHEN** the blob center X is more than `STOP_DEADBAND_PX` (20 px) to the left of image center during STOP_MONITOR
- **THEN** a small clockwise correction of `STOP_TRIM_WZ` (10.0 rpm) is applied via `SpeedDistribution`

#### Scenario: Blob drifts right of center during stop
- **WHEN** the blob center X is more than `STOP_DEADBAND_PX` (20 px) to the right of image center during STOP_MONITOR
- **THEN** a small counter-clockwise correction of `STOP_TRIM_WZ` (10.0 rpm) is applied via `SpeedDistribution`

#### Scenario: Blob is centered within deadband
- **WHEN** the blob center X is within 20 pixels of image center during STOP_MONITOR
- **THEN** all motor speed setpoints are set to zero (full stop)

#### Scenario: Blob is lost during stop monitor
- **WHEN** no valid blob is detected during STOP_MONITOR
- **THEN** no corrective action is taken; motors remain stopped and the state machine handles timeout transition to SPIN_SEARCH

### Requirement: No integral windup during stop
The STOP_MONITOR micro-adjustment SHALL NOT use PID integral accumulation, preventing integrator windup during prolonged stopped periods.

#### Scenario: Extended stop with persistent offset
- **WHEN** the blob remains slightly off-center (within deadband) for many consecutive cycles during STOP_MONITOR
- **THEN** the correction output does not accumulate over time (no integral term growth)
