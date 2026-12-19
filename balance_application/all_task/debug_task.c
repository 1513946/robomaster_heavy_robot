#include "debug_task.h"
#include "gimbal_task.h"
#include "ins_task.h"
#include "can_user.h"
#include "shoot_task.h"
#include "usb_task.h"
#include "task.h"

#define VOFA_PERIOD_MS 12U  /* 115200 波特率下，当前帧发送约需 9.7 ms，留出调度余量。 */
#define RAD_TO_DEG 57.295779513f
#define DEGREES_PER_SECOND_PER_RPM 6.0f

extern gimbal_c_send_data_t gimbal_send_chassis_data;
extern hero_shoot_t hero_shoot;

/* 可在 Keil Watch 中检查发送成功与丢帧次数。 */
volatile uint32_t vofa_send_ok = 0;
volatile uint32_t vofa_send_fail = 0;

void Crg_test_Task(void const *argument)
{
    TickType_t wake_tick = xTaskGetTickCount();
    TickType_t previous_sample_tick = 0;
    fp32 previous_yaw_rate = 0.0f;
    fp32 previous_pitch_rate = 0.0f;
    uint8_t have_previous_sample = 0U;

    (void)argument;

    for (;;)
    {
        fp32 pitch_target_rpm;
        fp32 pitch_speed_scale;
        fp32 yaw_acceleration = 0.0f;
        fp32 pitch_acceleration = 0.0f;

        /* 在同一个临界区读取本帧数据。 */
        taskENTER_CRITICAL();
        const TickType_t sample_tick = xTaskGetTickCount();
        const TickType_t elapsed_ticks = sample_tick - previous_sample_tick;
        const fp32 *ins_gyro = get_gyro_data_point();
        const fp32 yaw_rate = ins_gyro[INS_GYRO_Z_ADDRESS_OFFSET] * RAD_TO_DEG;
        const fp32 pitch_rate = ins_gyro[INS_GYRO_Y_ADDRESS_OFFSET] * RAD_TO_DEG;
        get_pitch_speed_loop_debug(&pitch_target_rpm, &pitch_speed_scale);
        const motor_measure_t *shoot_left_motor = get_motor_gimbal_fire_left_measure_point();
        const motor_measure_t *shoot_right_motor = get_motor_gimbal_fire_right_measure_point();

        /* 按实际采样间隔差分，首帧角加速度为 0。 */
        if (have_previous_sample && elapsed_ticks != 0U)
        {
            const fp32 samples_per_second = (fp32)configTICK_RATE_HZ / (fp32)elapsed_ticks;
            yaw_acceleration = (yaw_rate - previous_yaw_rate) * samples_per_second;
            pitch_acceleration = (pitch_rate - previous_pitch_rate) * samples_per_second;
        }

        /* 一行对应一路，添加或注释即可。VOFA 通道按启用行的顺序从 I0 排列。 */
        const fp32 channels[] =
        {
            (fp32)get_motor_gimbal_yaw_measure_point()->ecd,                        /* Yaw 编码器计数 */
            // (fp32)get_motor_gimbal_pitch_measure_point()->ecd,                      /* Pitch 编码器计数 */
           
            
            // get_INS_angle_point()[INS_ROLL_ADDRESS_OFFSET] * RAD_TO_DEG,        /* Roll 角度，° */
            (fp32)get_motor_gimbal_pitch_measure_point()->speed_rpm,                /* Pitch 电机转速，rpm */
            pitch_target_rpm,                                                      /* Pitch 电机目标转速，rpm */
            pitch_speed_scale,                                                     /* 丝杆换算系数，(rad/s)/rpm */
            pitch_rate,                                                            /* Pitch IMU 角速度，°/s */
            // get_pitch_speed_filt() * RAD_TO_DEG,                                    /* 电机转速折算的 Pitch 角速度，°/s */
            get_INS_angle_point()[INS_YAW_ADDRESS_OFFSET]* RAD_TO_DEG ,         /* Yaw 角度，° */
            get_gimbal_control_point()->yaw_gimbal_motor.absolute_angle_set * RAD_TO_DEG,   /* Yaw 角度目标，° */
            get_INS_angle_point()[INS_PITCH_ADDRESS_OFFSET]* RAD_TO_DEG ,       /* Pitch 角度，° */
            get_gimbal_control_point()->pitch_gimbal_motor.absolute_angle_set * RAD_TO_DEG, /* Pitch 角度目标，° */
           
            //(fp32)gimbal_send_chassis_data.top_mode,                                /* 小陀螺模式 */
             yaw_rate,                                                              /* Yaw IMU 角速度，°/s */
            get_gimbal_control_point()->yaw_gimbal_motor.absolute_gyro_set * RAD_TO_DEG,    /* Yaw 角速度目标，°/s */
           
            (fp32)get_motor_gimbal_yaw_measure_point()->speed_rpm / DEGREES_PER_SECOND_PER_RPM, /* Yaw 电机转速，rpm */
            // get_crg_pc_point()->pc_yaw * RAD_TO_DEG,                                 /* 视觉 Yaw 角度，° */
            // get_crg_pc_point()->pc_pitch * RAD_TO_DEG,                               /* 视觉 Pitch 角度，° */
            // get_crg_pc_point()->pc_yaw_vel * RAD_TO_DEG,                             /* 视觉 Yaw 角速度，°/s */
            // get_crg_pc_point()->pc_pitch_vel * RAD_TO_DEG,                           /* 视觉 Pitch 角速度，°/s */
            // get_crg_pc_point()->pc_yaw_acc * RAD_TO_DEG,                             /* 视觉 Yaw 角加速度，°/s^2 */
            // get_crg_pc_point()->pc_pitch_acc * RAD_TO_DEG,                           /* 视觉 Pitch 角加速度，°/s^2 */
            yaw_acceleration,                                                      /* Yaw IMU 角加速度，°/s^2 */
            pitch_acceleration,                                                    /* Pitch IMU 角加速度，°/s^2 */
            get_accel_data_point()[INS_ACCEL_Z_ADDRESS_OFFSET],                      /* 板体 Z 轴加速度，m/s^2 */
            (fp32)shoot_left_motor->speed_rpm,                        /* I21 左摩擦轮实际转速（rpm） */
            (fp32)(int16_t)hero_shoot.shoot_motor_left.give_current,  /* I22 左摩擦轮目标电流（CAN 原始值） */
            (fp32)shoot_left_motor->given_current,                    /* I23 左摩擦轮反馈电流（CAN 原始值） */
            (fp32)shoot_right_motor->speed_rpm,                       /* I24 右摩擦轮实际转速（rpm） */
            (fp32)(int16_t)hero_shoot.shoot_motor_right.give_current, /* I25 右摩擦轮目标电流（CAN 原始值） */
            (fp32)shoot_right_motor->given_current,                   /* I26 右摩擦轮反馈电流（CAN 原始值） */
            hero_shoot.trigger_motor.give_current,                       /* 拨弹盘输出电流指令（CAN 原始值） */
            0.0f,                                                                  /* JustFloat 帧尾占位，请保留 */
        };
        taskEXIT_CRITICAL();

        previous_sample_tick = sample_tick;
        previous_yaw_rate = yaw_rate;
        previous_pitch_rate = pitch_rate;
        have_previous_sample = 1U;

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
