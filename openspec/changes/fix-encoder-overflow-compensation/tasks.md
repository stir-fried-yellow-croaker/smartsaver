## 1. 修正溢出补偿常量 (motor.c)

- [x] 1.1 将 `deltaCount > 10000` 改为 `deltaCount > 32768`（阈值匹配半周期）
- [x] 1.2 将 `deltaCount -= 20000` 改为 `deltaCount -= 65536`（补偿值匹配完整周期）
- [x] 1.3 将 `deltaCount < -10000` 改为 `deltaCount < -32768`
- [x] 1.4 将 `deltaCount += 20000` 改为 `deltaCount += 65536`
- [x] 1.5 更新注释：`// 16 位溢出/下溢补偿` → 反映 ARR=65535 的正确参数

## 2. 验证

- [x] 2.1 编译验证：Keil MDK 编译 0 Error （5 预存 Warning，非本次引入）
- [x] 2.2 逻辑验证：diff 确认四个常量 + 注释均正确
- [ ] 2.3 功能验证：烧录后匀速运行，确认不再出现偶发急加速
