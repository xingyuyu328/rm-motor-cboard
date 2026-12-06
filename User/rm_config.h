//
// C 板版本（STM32F407 · bxCAN）—— 由 master（喵板 H723）移植
//
#ifndef RM_CONFIG_H
#define RM_CONFIG_H

#include "can.h"

/* ------------- 双环 PID 参数（M3508：减速比 3591/187 ≈ 19.2） ------------- */
/* 外环：角度环（位置误差° -> 速度给定°/s） */
#define PID_ANGLE_KP              0.0f
#define PID_ANGLE_KI              0.0f
#define PID_ANGLE_KD              0.0f
#define PID_ANGLE_MAX_OUT         0.0f   /* 速度给定限幅 °/s */
#define PID_ANGLE_DEAD_BAND       0.5f
#define PID_ANGLE_INTEGRAL_LIMIT  0.0f

/* 内环：速度环（速度误差°/s -> 电流值） */
#define PID_SPEED_KP              1.0f
#define PID_SPEED_KI              0.0f
#define PID_SPEED_KD              0.0f
#define PID_SPEED_MAX_OUT         3000.0f   /* 电流限幅（约 2.4 A） */
#define PID_SPEED_DEAD_BAND       5.0f
#define PID_SPEED_INTEGRAL_LIMIT  3000.0f

/* ------------------------- 任务配置 ------------------------- */
#define MOTOR_TASK_PERIOD_MS 4U      /* 250 Hz */

/* ---------- 开环测试开关 ----------
 * 1 = 不用 PID，直接把 motor_open_loop_current 当电流发出去（默认 0，不转）
 * 0 = 走双环 PID（此时上面的 PID 参数必须非 0）
 */
#define MOTOR_OPEN_LOOP 0   /* 0=闭环PID调参；1=直接发报文 */

/* 1 = 只调速度环（跳过角度环）；0 = 双环 */
#define MOTOR_SINGLE_LOOP 1

/* ===== 验收模式：电流三角波 500~1000，1s 上升，正反交替 ===== */
#define MOTOR_TRIANGLE_TEST 1

/* ------------------------- 电机注册配置 ------------------------- */
#define MOTOR_NUM 1

#define MOTOR0_CAN     (&hcan1)      /* C 板：CAN1（PD0/PD1，2-pin 口） */
#define MOTOR0_TYPE    M3508
#define MOTOR0_RX_ID   0x201U        /* 电调 ID = 1 */
#define MOTOR0_CONTROL motor_control_callback

#endif /* RM_CONFIG_H */
