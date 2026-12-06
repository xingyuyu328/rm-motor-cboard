//
// Created by 星燕雪球 on 2026/11/28.
//

#include "motor_task.h"
#include "main.h"
#include "dji_motor.h"
#include "can.h"
#include "PID.h"
#include "rm_config.h"
#include "time_base.h"



/* 电机转速设定值,单位:度/秒(转子),可外部修改
 * 目标:输出轴 60 rpm,总减速比 268/17
 * 转子转速 = 60 × 268/17 ≈ 945.9 rpm = 5675.3 °/s
 * (1 rpm = 6 °/s) */
volatile float motor_speed_ref = -500.0f;

/* ===== 在线调参变量：LinkScope 里直接改这些，下一周期生效 ===== */
volatile float tune_speed_kp  = PID_SPEED_KP;
volatile float tune_speed_ki  = PID_SPEED_KI;
volatile float tune_speed_kd  = PID_SPEED_KD;
volatile float tune_speed_max = PID_SPEED_MAX_OUT;
/* ===== 三角波参数（LinkScope 可在线改） ===== */
volatile int16_t  tri_low     = 500;    /* 谷值 */
volatile int16_t  tri_high    = 1000;   /* 峰值 */
volatile uint32_t tri_rise_ms = 1000;   /* 上升时间 ms */

volatile float tune_speed_ilimit = PID_SPEED_INTEGRAL_LIMIT;   /* 积分限幅 */   /* 调参先用 500°/s；输出轴 60rpm 请改成 -(60*3591/187*6) */


/* 电机控制器实例表:通过数组下标预留实例位点,每个控制器存放一组双环 PID */
motor_controller_t motor_controller[MOTOR_NUM] = {0};

/* 电机控制回调:返回对应电机实例本周期写入的电流给定 */
static int16_t motor_control_callback(dji_motor_object_t *motor);

/* 电机配置表:通过数组下标预留实例位点,具体内容由 rm_config.h 中的宏填写 */
static dji_motor_object_t motor_config_table[MOTOR_NUM] =
{
    [0] =
    {
        .can = MOTOR0_CAN,
        .motor_type = MOTOR0_TYPE,
        .rx_id = MOTOR0_RX_ID,
        .controller = &motor_controller[0],
        .control = MOTOR0_CONTROL,
    },
};

/* 电机实例指针表 */
static dji_motor_object_t *motor_obj_table[MOTOR_NUM] = {NULL};

/**
 * @brief 注册一组双环 PID(一次性调用)
 * @param controller 存放双环 PID 的电机控制器
 */
static void motor_pid_init(motor_controller_t *controller)
{
    pid_config_t angle_config =
    {
        .Kp = PID_ANGLE_KP,
        .Ki = PID_ANGLE_KI,
        .Kd = PID_ANGLE_KD,
        .MaxOut = PID_ANGLE_MAX_OUT,
        .DeadBand = PID_ANGLE_DEAD_BAND,
        .Improve = PID_IMPROVE_NONE,
        .IntegralLimit = PID_ANGLE_INTEGRAL_LIMIT,
        .CoefA = 0.0f,
        .CoefB = 0.0f,
        .Output_LPF_RC = 0.0f,
        .Derivative_LPF_RC = 0.0f,
    };

    pid_config_t speed_config =
    {
        .Kp = PID_SPEED_KP,
        .Ki = PID_SPEED_KI,
        .Kd = PID_SPEED_KD,
        .MaxOut = PID_SPEED_MAX_OUT,
        .DeadBand = PID_SPEED_DEAD_BAND,
        .Improve = PID_Integral_Limit, // 启用积分限幅
        .IntegralLimit = PID_SPEED_INTEGRAL_LIMIT,
        .CoefA = 0.0f,
        .CoefB = 0.0f,
        .Output_LPF_RC = 0.0f,
        .Derivative_LPF_RC = 0.0f,
    };

    controller->pid_angle = pid_register(&angle_config);
    controller->pid_speed = pid_register(&speed_config);

    if (controller->pid_angle == NULL || controller->pid_speed == NULL)
    {
        Error_Handler();
    }
}

/* 电调测试报文数据,可在外部修改后由 motor_SendTastFrame 发送 */
/* 原版方式：直接改这 8 个字节。0x0B 0xB8 = 3000（正转），改成 0 就停 */
/* ===== LinkScope 观测变量 ===== */
__attribute__((used)) volatile float   dbg_ref  = 0.0f;   /* 目标速度 °/s */
__attribute__((used)) volatile float   dbg_meas = 0.0f;   /* 实测速度 °/s（转子） */
volatile int16_t dbg_cur  = 0;      /* PID 输出电流 */
volatile uint32_t task_count_motor = 0;

uint8_t dji_test_data[8] = {0x0B, 0xB8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
/**
 * @brief 发送一帧电调测试报文(TX FIFO 有空位时)
 * @note  报文: ID = 0x200(適配m3508電機), DATA = dji_test_data
 */
void motor_SendTastFrame(void)
{
    dji_can_send_std(&hcan1, 0x200U, dji_test_data);
}

/**
 * @brief 注册双环 PID 与电机实例(一次性调用)
 * @note  数量与各实例配置由 rm_config.h 中的宏决定
 */
void Motor_Init(void)
{
    uint8_t i;

    /* 逐个注册电机控制器(每个控制器一组双环 PID) */
    for (i = 0; i < MOTOR_NUM; i++)
    {
        motor_pid_init(&motor_controller[i]);
    }

    /* 注册电机实例 */
    for (i = 0; i < MOTOR_NUM; i++)
    {
        motor_obj_table[i] = dji_motor_register(&motor_config_table[i]);
        if (motor_obj_table[i] == NULL)
        {
            Error_Handler();
        }
    }
}

/**
 * @brief 电机控制回调:返回对应电机实例本周期写入的电流给定
 * @param motor dji_motor_control() 传入的电机实例
 * @note  由 dji_motor_control() 调用,负责把输出值打包进 CAN 报文
 */
static int16_t motor_control_callback(dji_motor_object_t *motor)
{
    return motor->set_current;
}

/**
 * @brief 电机控制任务:250Hz(4ms)周期执行
 * @note  位置环 ref 由转速设定按任务周期积分得到(位置增量式),实现速控;
 *        速度环输出电流给定,交由 dji_motor_control() 发送
 */
/**
 * @brief 电流三角波：0~1s 500->1000，1~2s 1000->500，
 *        2~3s -500->-1000，3~4s -1000->-500（周期 4s）
 */
static int16_t motor_triangle_current(uint32_t ms)
{
    int32_t  lo   = tri_low;
    int32_t  hi   = tri_high;
    int32_t  span = hi - lo;
    uint32_t half = (tri_rise_ms == 0u) ? 1u : tri_rise_ms;
    uint32_t t    = ms % (4u * half);

    if (t < half)             return (int16_t)(lo + span * (int32_t)t / (int32_t)half);
    else if (t < 2u * half)   return (int16_t)(hi - span * (int32_t)(t - half) / (int32_t)half);
    else if (t < 3u * half)   return (int16_t)(-lo - span * (int32_t)(t - 2u * half) / (int32_t)half);
    else                      return (int16_t)(-hi + span * (int32_t)(t - 3u * half) / (int32_t)half);
}

void motor_task(void)
{
    static uint32_t last_tick = 0;
    static uint8_t initialized = 0;
    static float position_ref[MOTOR_NUM] = {0};
    dji_motor_measure_t measure;
    motor_controller_t *controller;
    uint32_t now;
    uint32_t primask;
    float dt;
    float speed_ref;
    float current;
    uint8_t i;

    now = time_base_tick;

    /* 首次调用只记录基准时刻 */
    if (!initialized)
    {
        last_tick = now;
        initialized = 1;
        return;
    }

    /* 未到 4ms,直接返回 */
    if ((uint32_t)(now - last_tick) < MOTOR_TASK_PERIOD_MS)
    {
        return;
    }

    dt = (float)(now - last_tick) / 1000.0f;
    last_tick = now;

#if MOTOR_OPEN_LOOP
    /* 原版方式：4ms 发一帧 0x200，内容就是 dji_test_data，不经过 PID */
    motor_SendTastFrame();
    return;
#endif

#if MOTOR_TRIANGLE_TEST
    {
        int16_t tri = motor_triangle_current(time_base_tick);
        for (i = 0; i < MOTOR_NUM; i++)
        {
            motor_obj_table[i]->set_current = tri;
        }
        dji_motor_control();      /* 走库：填帧 + 发 0x200 */

        dbg_cur  = tri;
        dbg_ref  = (float)tri;
        dbg_meas = (float)motor_obj_table[0]->measure.speed_aps;
    }
    return;
#endif

    for (i = 0; i < MOTOR_NUM; i++)
    {
        /* 快照本周期反馈:关中断复制,避免 CAN 接收中断在计算期间更新 measure */
        primask = __get_PRIMASK();
        __disable_irq();
        measure = motor_obj_table[i]->measure;
        __set_PRIMASK(primask);

        controller = (motor_controller_t *)motor_obj_table[i]->controller;

        /* 把 LinkScope 里改的值同步到 PID 对象 */
        controller->pid_speed->Kp     = tune_speed_kp;
        controller->pid_speed->Ki     = tune_speed_ki;
        controller->pid_speed->Kd     = tune_speed_kd;
        controller->pid_speed->MaxOut = tune_speed_max;
        controller->pid_speed->IntegralLimit = tune_speed_ilimit;

#if MOTOR_SINGLE_LOOP
        /* 单速度环：目标直接给速度 */
        speed_ref = motor_speed_ref;
#else
        /* 双环：位置积分 -> 角度环 -> 速度给定 */
        position_ref[i] += motor_speed_ref * dt;
        speed_ref = pid_calculate(controller->pid_angle, measure.total_angle, position_ref[i]);
#endif
        /* 内环:速度环,输出电流给定 */
        current = pid_calculate(controller->pid_speed, measure.speed_aps, speed_ref);

        // 傳遞參數
        motor_obj_table[i]->set_current = (int16_t)current;

        /* 给 LinkScope 看 */
        dbg_cur  = (int16_t)current;
        dbg_ref  = speed_ref;
        dbg_meas = measure.speed_aps;
    }

    /* 打包并发送电流控制报文 */
    dji_motor_control();
    // motor_SendTastFrame();
    task_count_motor++;
}
