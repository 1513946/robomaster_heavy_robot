#include "debug_task.h"
#include "can_user.h"
#include "shoot_task.h"
#include "task.h"
#include <math.h>

#define VOFA_PERIOD_MS 12U
#define ROTOR_TO_DIAL_SPEED_RATIO (1.0f / (TRIGGER_P19_REDUCTION_RATIO * TRIGGER_DIAL_REDUCTION_RATIO))

extern hero_shoot_t hero_shoot;

/* 可在 Keil Watch 中检查发送成功与丢帧次数。 */
volatile uint32_t vofa_send_ok = 0;
volatile uint32_t vofa_send_fail = 0;

void Crg_test_Task(void const *argument)
{
    TickType_t wake_tick = xTaskGetTickCount();
    const trigger_motor_t *trigger = &hero_shoot.trigger_motor;
    const motor_measure_t *trigger_measure = get_motor_gimbal_trigger_measure_point();
    const motor_measure_t *left_friction_measure = get_motor_gimbal_fire_left_measure_point();
    const motor_measure_t *right_friction_measure = get_motor_gimbal_fire_right_measure_point();

    (void)argument;

    for (;;)
    {
        /* 在同一个临界区读取本帧数据。 */
        taskENTER_CRITICAL();
        /* 一行对应一路，添加或注释即可。VOFA 通道按启用行的顺序从 I0 排列。 */
        const fp32 channels[] =
        {
            (fp32)trigger->tigger_bolck.block_fault,       /* 拨弹堵转故障标志，1 为故障 */
            trigger->give_current,                       /* 拨弹电流指令，CAN 原始值 */
            fabsf((fp32)trigger_measure->given_current),  /* 拨弹反馈电流幅值，CAN 原始值 */
            fabsf((fp32)trigger_measure->speed_rpm),      /* 拨弹反馈转速幅值，rpm */
            (fp32)(trigger->tigger_bolck.block_fault && trigger->give_current != 0.0f), /* 故障锁存且电流指令非零时为 1 */
            fabsf((fp32)trigger_measure->speed_rpm) * ((fp32)MOTOR_RPM_TO_SPEED * ROTOR_TO_DIAL_SPEED_RATIO), /* 拨弹盘实际角速度幅值，rad/s */
            trigger->trigger_motor_speed_set * ROTOR_TO_DIAL_SPEED_RATIO, /* 拨弹盘停机角速度给定，rad/s */
            fabsf((fp32)trigger_measure->given_current) * MOTOR_A, /* 拨弹电机实际转矩电流幅值，A */
            trigger->give_current * MOTOR_A, /* 拨弹电机给定转矩电流，A */

            hero_shoot.shoot_motor_left.pid_shoot_speed.set, /* 左摩擦轮速度环给定，rpm */
            (fp32)left_friction_measure->speed_rpm,         /* 左摩擦轮实际转速，rpm */
            left_friction_measure->given_current * MOTOR_A, /* 左摩擦轮反馈转矩电流，A */
            hero_shoot.shoot_motor_right.pid_shoot_speed.set, /* 右摩擦轮速度环给定，rpm */
            (fp32)right_friction_measure->speed_rpm,        /* 右摩擦轮实际转速，rpm */
            right_friction_measure->given_current * MOTOR_A, /* 右摩擦轮反馈转矩电流，A */
            0.0f,                                        /* JustFloat 帧尾占位，请保留 */
        };
        taskEXIT_CRITICAL();

        /* DMA 异步发送，缓冲区须在本次循环结束后继续有效。 */
        static uint8_t tx_frame[sizeof(channels)];
        if (sizeof(channels) > sizeof(channels[0]))
        {
            if (debug_to_vofa(channels, tx_frame, sizeof(tx_frame)))
            {
                vofa_send_ok++;
            }
            else
            {
                vofa_send_fail++;
            }
        }

        vTaskDelayUntil(&wake_tick, pdMS_TO_TICKS(VOFA_PERIOD_MS));
    }
}
