#include "debug_task.h"
#include "gimbal_task.h"
#include "ins_task.h"
#include "can_user.h"
#include "usb_task.h"
#include "task.h"

#define VOFA_PERIOD_MS 10U
#define RAD_TO_DEG 57.295779513f
#define DEGREES_PER_SECOND_PER_RPM 6.0f

extern gimbal_c_send_data_t gimbal_send_chassis_data;

/* 可在 Keil Watch 中检查发送成功与丢帧次数。 */
volatile uint32_t vofa_send_ok = 0;
volatile uint32_t vofa_send_fail = 0;

void Crg_test_Task(void const *argument)
{
    static fp32 channels[CH_COUNT];
    const gimbal_control_t *gimbal = get_gimbal_control_point();
    const motor_measure_t *yaw_motor = get_motor_gimbal_yaw_measure_point();
    const motor_measure_t *pitch_motor = get_motor_gimbal_pitch_measure_point();
    const fp32 *ins_angle = get_INS_angle_point();
    const fp32 *ins_gyro = get_gyro_data_point();
    const fp32 *ins_accel = get_accel_data_point();
    const autom_pc *vision = get_crg_pc_point();
    TickType_t wake_tick = xTaskGetTickCount();
    TickType_t previous_sample_tick = 0;
    fp32 previous_yaw_rate = 0.0f;
    fp32 previous_pitch_rate = 0.0f;
    uint8_t have_previous_sample = 0U;

    (void)argument;

    for (;;)
    {
        TickType_t sample_tick;
        TickType_t elapsed_ticks;

        /* 在一次读取中取齐传感器量和同一帧的视觉字段。 */
        taskENTER_CRITICAL();
        sample_tick = xTaskGetTickCount();

        channels[0] = (fp32)yaw_motor->ecd;                               /* Yaw 实际编码器计数 */
        channels[1] = (fp32)pitch_motor->ecd;                             /* Pitch 实际编码器计数 */
        channels[2] = ins_angle[INS_YAW_ADDRESS_OFFSET] * RAD_TO_DEG;      /* Yaw IMU 实际角度，° */
        channels[3] = ins_angle[INS_PITCH_ADDRESS_OFFSET] * RAD_TO_DEG;    /* Pitch IMU 实际角度，° */
        channels[4] = ins_angle[INS_ROLL_ADDRESS_OFFSET] * RAD_TO_DEG;     /* Roll IMU 实际角度，° */
        channels[5] = (fp32)pitch_motor->speed_rpm;                       /* Pitch 电机实际转速，rpm */
        channels[6] = ins_gyro[INS_GYRO_Y_ADDRESS_OFFSET] * RAD_TO_DEG;    /* Pitch IMU 角速度，°/s */
        channels[7] = get_pitch_speed_filt() * RAD_TO_DEG;                /* 由电机转速折算的 Pitch 云台角速度，°/s */
        /* 云台控制器实际使用的 Yaw、Pitch 绝对角目标，单位 °。 */
        channels[8] = gimbal->yaw_gimbal_motor.absolute_angle_set * RAD_TO_DEG;
        channels[9] = gimbal->pitch_gimbal_motor.absolute_angle_set * RAD_TO_DEG;
        get_pitch_speed_loop_debug(&channels[10], &channels[11]);         /* Pitch 目标 rpm、丝杆换算系数 (rad/s)/rpm */
        channels[12] = (fp32)gimbal_send_chassis_data.top_mode;
        /* Yaw 的速度环目标和 IMU 角速度反馈，单位 °/s。 */
        channels[13] = gimbal->yaw_gimbal_motor.absolute_gyro_set * RAD_TO_DEG;
        channels[14] = ins_gyro[INS_GYRO_Z_ADDRESS_OFFSET] * RAD_TO_DEG;
        /* 9025 CAN 反馈的原始单位是 °/s，按 rpm 显示。 */
        channels[15] = (fp32)yaw_motor->speed_rpm / DEGREES_PER_SECOND_PER_RPM;

        /* 最近一次收到的视觉角度、角速度和角加速度，统一以度为角度单位。 */
        channels[16] = vision->pc_yaw * RAD_TO_DEG;
        channels[17] = vision->pc_pitch * RAD_TO_DEG;
        channels[18] = vision->pc_yaw_vel * RAD_TO_DEG;
        channels[19] = vision->pc_pitch_vel * RAD_TO_DEG;
        channels[20] = vision->pc_yaw_acc * RAD_TO_DEG;
        channels[21] = vision->pc_pitch_acc * RAD_TO_DEG;
        channels[24] = ins_accel[INS_ACCEL_Z_ADDRESS_OFFSET];            /* 板体 Z 轴加速度计读数，m/s^2 */
        taskEXIT_CRITICAL();

        /* 按两次采样的实际间隔差分，首帧置 0，避免起始尖峰。 */
        elapsed_ticks = sample_tick - previous_sample_tick;
        channels[22] = 0.0f;
        channels[23] = 0.0f;
        if (have_previous_sample && elapsed_ticks != 0U)
        {
            const fp32 samples_per_second = (fp32)configTICK_RATE_HZ / (fp32)elapsed_ticks;

            channels[22] = (channels[14] - previous_yaw_rate) * samples_per_second;
            channels[23] = (channels[6] - previous_pitch_rate) * samples_per_second;
        }
        previous_sample_tick = sample_tick;
        previous_yaw_rate = channels[14];
        previous_pitch_rate = channels[6];
        have_previous_sample = 1U;

        if (debug_to_vofa(channels, CH_COUNT))
        {
            vofa_send_ok++;
        }
        else
        {
            vofa_send_fail++;
        }
        vTaskDelayUntil(&wake_tick, pdMS_TO_TICKS(VOFA_PERIOD_MS));
    }
}
