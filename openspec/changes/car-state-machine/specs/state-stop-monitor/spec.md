## ADDED Requirements

### Requirement: Stop on area threshold
当色块面积（`blob_w * blob_h`）超过 `STOP_AREA_THRESHOLD` 时，系统 SHALL 从 TRACK 切换为 STOP_MONITOR，停止所有电机。

#### Scenario: 色块面积达标触发停车
- **WHEN** 状态为 TRACK
- **AND** `blog.data[2] * blog.data[3] >= STOP_AREA_THRESHOLD`
- **THEN** 状态 SHALL 切换为 STOP_MONITOR
- **AND** 所有电机的 `speed_set` SHALL 设为 0

### Requirement: Monitor and detect blob loss
STOP_MONITOR 状态下 SHALL 持续检查色块数据的新鲜度。当 `VisualTrack_BlobIsFresh()` 返回 0（超过 `BLOB_TIMEOUT_MS` 未收到有效色块），SHALL 切换回 SPIN_SEARCH 重新寻找。

#### Scenario: 色块持续存在则保持停车
- **WHEN** 状态为 STOP_MONITOR
- **AND** 色块数据在超时窗口内（`VisualTrack_BlobIsFresh() == 1`）
- **THEN** 状态 SHALL 保持 STOP_MONITOR
- **AND** 电机 SHALL 保持停止

#### Scenario: 色块丢失超时返回搜索
- **WHEN** 状态为 STOP_MONITOR
- **AND** 色块数据丢失超过 `BLOB_TIMEOUT_MS`（1 秒）
- **THEN** 状态 SHALL 切换为 SPIN_SEARCH

### Requirement: Resume tracking if blob recedes
STOP_MONITOR 状态下，若色块仍然有效但面积降到阈值以下（目标走远），系统 SHALL 重新进入 TRACK 状态继续追踪。

#### Scenario: 目标走远重新追踪
- **WHEN** 状态为 STOP_MONITOR
- **AND** 色块有效（`blob_w > 0 && blob_h > 0`）
- **AND** 色块面积 `< STOP_AREA_THRESHOLD`
- **THEN** 状态 SHALL 切换为 TRACK
