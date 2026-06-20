## ADDED Requirements

### Requirement: SpeedDistribution call in tracking loop
The visual tracking update function SHALL call `SpeedDistribution(output_wz, output_vx)` at the end of each cycle to apply PID output to motor speed setpoints.

#### Scenario: Tracking with valid blob
- **WHEN** `VisualTrack_Update()` is called and a valid blob is detected
- **THEN** `SpeedDistribution()` is called with the PID-computed `output_wz` and the area-mapped `output_vx`

#### Scenario: Tracking with stale blob (not yet timed out)
- **WHEN** `VisualTrack_Update()` is called and the blob is invalid but within the freshness window
- **THEN** `SpeedDistribution()` is called with the previous cycle's `output_wz` and `output_vx`

### Requirement: Forward velocity from blob area
The system SHALL derive forward velocity (`output_vx`) from blob area using a three-segment linear mapping: maximum velocity when far, linear deceleration in mid-range, and zero velocity when the blob area reaches the stop threshold.

#### Scenario: Target is far away (small blob)
- **WHEN** blob area is less than `AREA_NEAR` (2000 px²)
- **THEN** `output_vx` equals `VX_MAX` (60.0 rpm)

#### Scenario: Target is approaching (medium blob)
- **WHEN** blob area is between `AREA_NEAR` (2000 px²) and `AREA_STOP` (5000 px²)
- **THEN** `output_vx` linearly decreases from `VX_MAX` to `VX_MIN` as area increases

#### Scenario: Target is close (large blob)
- **WHEN** blob area is at or above `AREA_STOP` (5000 px²)
- **THEN** `output_vx` equals 0 (no forward motion, only rotational alignment)

### Requirement: Auxiliary Y-axis alignment
The system SHALL apply a small rotational correction based on the blob's vertical (Y) offset from image center, independent of the primary X-axis PID.

#### Scenario: Blob is above center
- **WHEN** blob center Y is above image center by more than 40 pixels
- **THEN** a Y-correction term is added to `output_wz` with magnitude proportional to the Y offset and capped at `VISUAL_Y_MAX` (5.0 rpm)

#### Scenario: Blob is below center
- **WHEN** blob center Y is below image center by more than 40 pixels
- **THEN** a Y-correction term is added to `output_wz` with opposite sign, capped at `VISUAL_Y_MAX`

#### Scenario: Blob is vertically centered
- **WHEN** blob center Y is within 40 pixels of image center
- **THEN** no Y-correction is applied
