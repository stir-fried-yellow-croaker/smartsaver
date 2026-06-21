## MODIFIED Requirements

<!-- 本次为纯 bug fix，修正 encoder 溢出补偿常量。无新增 capability。 -->

### Requirement: Encoder overflow compensation matches ARR=65535 timer period
The encoder deltaCount overflow compensation SHALL use ±65536 compensation value with ±32768 detection threshold, matching the 16-bit counter period (ARR=65535) of TIM1/3/4/8 encoder timers.

#### Scenario: Counter overflows from near-max to near-zero (forward rotation)
- **WHEN** `currentCount` is near 0 and `lastCount` is near 65535 due to forward rotation counter overflow
- **THEN** `deltaCount` SHALL be compensated by subtracting 65536, yielding a small positive value proportional to actual forward speed

#### Scenario: Counter underflows from near-zero to near-max (reverse rotation)
- **WHEN** `currentCount` is near 65535 and `lastCount` is near 0 due to reverse rotation counter underflow
- **THEN** `deltaCount` SHALL be compensated by adding 65536, yielding a small negative value proportional to actual reverse speed

#### Scenario: Normal operation within one sampling interval
- **WHEN** the absolute deltaCount is less than 32768 in a 10ms sampling interval
- **THEN** no overflow compensation SHALL be applied, and the raw deltaCount SHALL be used directly

#### Scenario: Motor speed no longer exhibits false spikes
- **WHEN** the motor is running at constant speed and the encoder counter experiences a hardware wrap-around
- **THEN** the calculated motor speed SHALL remain continuous and close to the actual speed, without transient spikes exceeding ±10% of the setpoint
