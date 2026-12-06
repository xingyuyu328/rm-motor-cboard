//
// Created by 星燕雪球 on 2026/11/28.
//

#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#include <stdint.h>
#include "PID.h"
#include "rm_config.h"

/* 电机控制器:存放一组双环 PID */
typedef struct
{
    pid_obj_t *pid_angle; // 外环:角度环
    pid_obj_t *pid_speed; // 内环:速度环
} motor_controller_t;

/* 电机控制器实例表:通过数组下标预留实例位点 */
extern motor_controller_t motor_controller[MOTOR_NUM];

/* 电调测试报文数据,可在外部修改 */
extern uint8_t dji_test_data[8];

/* 电机转速设定值,单位:度/秒,可外部修改 */
extern volatile float motor_speed_ref;

/* LinkScope 观测变量 */
extern volatile float   dbg_ref;

/* 在线调参（LinkScope 可写） */
extern volatile float tune_speed_kp;
extern volatile float tune_speed_ki;
extern volatile float tune_speed_kd;
extern volatile float tune_speed_max;

/* 三角波参数（LinkScope 可写） */
extern volatile int16_t  tri_low;
extern volatile int16_t  tri_high;
extern volatile uint32_t tri_rise_ms;
extern volatile float tune_speed_ilimit;
extern volatile float   dbg_meas;
extern volatile int16_t dbg_cur;


/**
 * @brief 电机控制任务,250Hz 周期执行,需在主循环中持续调用
 */
void motor_task(void);

/**
 * @brief 发送一帧电调测试报文(TX FIFO 有空位时)
 */
void motor_SendTastFrame(void);

/**
 * @brief 注册电机实例(一次性调用)
 */
void Motor_Init(void);

#endif //MOTOR_TASK_H
