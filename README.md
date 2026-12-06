# RoboMaster 电机测试项目（C 板）

## 与 master 分支的差异

| master（喵板 H723） | 本分支（C 板 F407） |
| --- | --- |
| `stm32h7xx_hal.h` / `FDCAN_HandleTypeDef` | `stm32f4xx_hal.h` / `CAN_HandleTypeDef` |
| `FDCAN_SendStdMsg()` | `dji_can_send_std()`（`HAL_CAN_AddTxMessage`） |
| FDCAN 全局过滤器 | bxCAN `FilterBank`（`dji_can_start()`） |
| `HAL_FDCAN_GetRxMessage` | `HAL_CAN_GetRxMessage` + `HAL_CAN_RxFifo0MsgPendingCallback` |
| TIM4 1 ms 时基 | `time_base_poll()` 同步 `HAL_GetTick()` |
| `&hfdcan1` | `&hcan1` |
| 减速比 268/17 | M3508 实际减速比 3591/187 ≈ 19.2 |
