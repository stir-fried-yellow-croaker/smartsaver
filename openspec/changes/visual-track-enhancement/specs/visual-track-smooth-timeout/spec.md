## ADDED Requirements

### Requirement: Smooth deceleration on blob timeout
When the visual tracking blob has been absent for longer than `BLOB_TIMEOUT_MS`, the system SHALL ramp down both `output_wz` and `output_vx` to zero via `SpeedDistribution()` rather than directly calling `Motor_Driver()`.

#### Scenario: Blob timeout triggers ramp-down
- **WHEN** the time since last valid blob exceeds `BLOB_TIMEOUT_MS` (1000 ms) during `VisualTrack_Update()`
- **THEN** `output_wz` and `output_vx` are ramped toward zero at 5.0 units per cycle via `SpeedDistribution()`

#### Scenario: Ramp-down completes
- **WHEN** both `output_wz` and `output_vx` have reached zero (absolute value < 1.0)
- **THEN** the `timed_out` flag is set on the visual tracking state, and the PID integral term is zeroed

### Requirement: No direct Motor_Driver calls in tracking loop
The visual tracking module SHALL NOT call `Motor_Driver()` directly. All motor output SHALL flow through `MotorX.speed_set` → TIM7 ISR → `Motor_Driver()`.

#### Scenario: Motor output during normal tracking
- **WHEN** `VisualTrack_Update()` or `VisualTrack_StopMonitor()` sets motor speeds
- **THEN** speeds are written to `MotorX.speed_set` variables only, never directly to `Motor_Driver()`

#### Scenario: Motor output during timeout
- **WHEN** blob timeout triggers ramp-down
- **THEN** the ramp-down writes to `MotorX.speed_set` via `SpeedDistribution()`, not via direct `Motor_Driver()` calls

### Requirement: Clean codebase without dead debug code
The visual tracking source files SHALL NOT contain commented-out debug code blocks that duplicate motor control logic.

#### Scenario: Reading visual_track.c
- **WHEN** a developer opens `visual_track.c`
- **THEN** no commented-out `Motor_Driver()` if/else chains or hardcoded speed-set blocks are present in the `VisualTrack_Update()` function body
