## ADDED Requirements

### Requirement: Gaussian preprocessing before blob detection
The K230 image processing pipeline SHALL apply a Gaussian blur filter to the snapshot before `find_blobs()` to reduce pixel-boundary flicker that causes frame-to-frame jitter at long distances.

#### Scenario: Gaussian enabled (kernel > 1)
- **WHEN** `GAUSSIAN_KERNEL` is set to a value greater than 1 (default: 2)
- **THEN** `img.gaussian(GAUSSIAN_KERNEL)` is called on the CHN_ID_1 snapshot before `find_blobs()`

#### Scenario: Gaussian disabled (kernel = 1)
- **WHEN** `GAUSSIAN_KERNEL` is set to 1
- **THEN** no Gaussian blur is applied (passthrough for debugging / comparison)

### Requirement: EMA temporal smoothing of blob coordinates
The system SHALL apply Exponential Moving Average (EMA) filtering to the largest blob's center coordinates (cx, cy) and dimensions (w, h) across consecutive frames to reduce temporal jitter.

#### Scenario: First blob after reset or reacquisition
- **WHEN** EMA state is not initialized (first frame after startup or after `ema_reset()`)
- **THEN** EMA state is seeded with the raw blob coordinates (cx, cy, w, h) and the initialized flag is set

#### Scenario: Subsequent frames with blob present
- **WHEN** EMA is initialized and a valid blob is detected
- **THEN** smoothed cx, cy, w, h are computed as `α·raw + (1-α)·smoothed_prev` with `α = EMA_ALPHA` (default 0.35)

#### Scenario: Smoothed values override raw coordinates for downstream consumers
- **WHEN** EMA smoothing has produced filtered cx, cy, w, h
- **THEN** the smoothed values replace the raw values for all downstream steps: rectangle drawing, crosshair drawing, coordinate scaling, and yb_protocol packet transmission to STM32

### Requirement: EMA reset on blob loss
The system SHALL reset EMA state when blob detection transitions from present to absent, so that reacquisition starts fresh without stale history.

#### Scenario: Blob was detected in previous frame, now lost
- **WHEN** `blob_was_detected` is True and `find_blobs()` returns empty
- **THEN** `ema_reset()` is called, clearing all EMA accumulators and the initialized flag

### Requirement: Configurable filter parameters
The EMA smoothing factor and Gaussian kernel size SHALL be defined as module-level constants for easy tuning without code changes.

#### Scenario: Adjust smoothing strength
- **WHEN** `EMA_ALPHA` is changed
- **THEN** filter responsiveness changes: higher values = faster response but less smoothing; lower values = smoother but more lag
- **AND** the default value is 0.35 (moderate smoothing, suitable for ~30-50Hz blob updates)

#### Scenario: Adjust Gaussian kernel
- **WHEN** `GAUSSIAN_KERNEL` is changed
- **THEN** kernel sizes 1 (off), 2 (light), 3 (stronger) are supported
- **AND** the default value is 2 (light blur, balances denoising vs detail preservation)
