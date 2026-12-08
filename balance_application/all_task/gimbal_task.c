/**
 * @file gimbal_task.c
 * @brief 云台控制任务
 * @note 此文件实现了云台系统的完整控制逻辑，包括初始化、模式切换、反馈更新、控制计算等功能
 *       支持多种控制模式：无力模式、编码器模式、陀螺仪模式、自动瞄准模式
 */

#include "gimbal_task.h"
#include "shoot_task.h"
#include "string.h"
#include <math.h>

/* ============ AUTO aim (vision) parameters ============ */
/* 自瞄目标按这个速率滑向视觉值，避免目标跳变直接砸进 PID。
 * pitch 不要给太大：丝杆的实际最大角速度远小于 yaw，给太大只会让设定值
 * 一直跑在前面、位置环长期饱和，看起来“追得慢还抖”。先按实测最大角速度给。 */
#define AUTO_YAW_SET_RATE          1.5f      /* rad/s, vision target slew limit */
#define AUTO_PITCH_SET_RATE        1.0f      /* rad/s, tune to measured max pitch rate */
#define GIMBAL_DT                  0.001f    /* 1 kHz control period, s */

/* ===== DEBUG switch: 1 = lock yaw for pitch-only test, 0 = normal ===== */
#define AIM_TEST_LOCK_YAW         0

// 遥控器死区控制宏
#define Remote_Deadband_Limit(mag_input,msg_output,dead_control) \
{                                                                \
    if(mag_input>dead_control||mag_input<-dead_control)          \
    {                                                            \
        msg_output=mag_input;                                    \
    }                                                            \
    else                                                         \
    {                                                            \
        msg_output=0;                                            \
    }                                                            \
}

// 静态函数声明
static void Gimbal_Init(gimbal_control_t *hero_gimbal_init);          // 云台初始化
static void Gimbal_Set_Mode(gimbal_control_t *hero_gimbal_set_mode);  // 遥控器设置模式
static void Gimbal_Mode_Change_Feedback_Change(gimbal_control_t *hero_gimbal_mode_change_feedback_change);  // 模式切换反馈
static void Gimbal_Feedback_Updata(gimbal_control_t *hero_gimbal_feedback_updata);    // 反馈更新
static void Gimbal_Mode_Set_Control(gimbal_control_t *hero_gimbal_mode_set_control);  // 模式切换控制
static void Gimbal_Control_Cacl(gimbal_control_t *hero_gimbal_control_cacl);          // 控制计算

// 子函数声明
static fp32 Motor_Ecd_To_Angle_yaw(uint16_t ecd,uint16_t ecd_zero_angle_set);  // YAW轴编码器转角度
static fp32 Motor_Ecd_To_Angle_pitch(uint16_t ecd,uint16_t ecd_zero_angle_set);  // PITCH轴编码器转角度
static void Gimbal_Zero_Force_Control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);  // 无力控制
static void Gimbal_Relative_Angle_Control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);  // 相对角度控制
static void Gimbal_Absolute_Angle_Control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);  // 绝对角度控制
static void Gimbal_Auto_Control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);  // 自动控制
static void Gimbal_ApplyPitchTravelLimit(gimbal_control_t *g);  /* pitch travel limit, all modes */
static void Gimbal_ApplyPitchOutputGate(gimbal_control_t *g);   /* pitch final output gate: no force / stale feedback */
static fp32 Gimbal_Pitch_Clamp(fp32 angle);                     /* clamp pitch setpoint inside travel */
static fp32 Gimbal_Pitch_Ramp(fp32 target_rpm);                 /* slew-rate limit for pitch rpm command */
static fp32 Gimbal_Pitch_Geometry_Scale(const gimbal_control_t *g);           /* 丝杆运动学：转子 rpm -> 云台 rad/s 换算系数 */
static fp32 Gimbal_Pitch_JointRate_To_RotorRpm(fp32 joint_rate, fp32 scale);  /* 云台角速度 -> 电机目标转速 */
static fp32 Gimbal_Pitch_RotorRpm_To_JointRate(fp32 rotor_rpm, fp32 scale);   /* 电机实际转速 -> 云台角速度 */
static fp32 Gimbal_Pitch_Remote_JointRate(const gimbal_control_t *g);         /* 遥控器俯仰杆 -> 目标角速度 */
static void Gimbal_Pitch_Limit_Setpoint_Lead(gimbal_control_t *g);            /* 限制摇杆设定值的超前量 */
static fp32 Gimbal_Pitch_Acceleration_Feedforward(fp32 joint_acc, fp32 joint_rate); /* 视觉角加速度前馈 -> 电流 */
static fp32 Gimbal_Pitch_Speed_Loop(gimbal_control_t *g, fp32 joint_rate_target, pid_type_def *pid); /* 转速环：角速度目标 -> 电流 */
static void Gimbal_Setpoint_Rate_Update(gimbal_control_t *g);   /* setpoint velocity feedforward */
/* ==================== YAW 轴角度限制 ==================== */
static fp32    Yaw_Joint_Angle(uint16_t ecd);
static void    Gimbal_Yaw_Limit_Setpoint(gimbal_control_t *g);

/* 自瞄/限位共用的内部状态 */
static fp32    auto_yaw_rate_ff   = 0.0f;   /* 本周期目标 yaw 角速度，rad/s */
static uint8_t auto_target_active = 0;      /* 本周期视觉目标是否有效 */
static fp32    pitch_rpm_filt     = 0.0f;   /* pitch 转速反馈低通状态，rpm（电机转子） */
 fp32    pitch_scale_last   = 0.0f;   /* 最近一次有效的丝杆换算系数，rad/s per rpm（调试用） */
 uint32_t pitch_geom_err_cnt = 0U;    /* 丝杆几何/数值无效累计计数（调试用，Keil Watch 观察） */
static uint8_t  pitch_scale_valid_prev = 0U;/* 上一周期换算系数是否有效，用于恢复时重新播种滤波器 */
static fp32    pitch_rpm_cmd      = 0.0f;   /* pitch 转速目标斜坡状态，rpm */
static fp32    yaw_set_prev       = 0.0f;   /* 上一周期 yaw 设定值，用于算前馈 */
static uint8_t pitch_auto_hard_stop = 0;    /* 自瞄 pitch 到硬限位后的锁存：只切电流，不主动回推 */

volatile uint32_t yaw_ecd_update_tick = 0;   // 0x141 收到时刻，can_user.c 中更新
volatile uint32_t pitch_feedback_tick = 0;   // 0x301 收到时刻，can_user.c 中更新
volatile uint8_t  pitch_feedback_seen = 0U;  // 是否已经收到过至少一帧 0x301 反馈

// 全局变量定义
extern gimbal_control_t mini_gimbal;  // 云台控制结构体实例
extern hero_shoot_t hero_shoot;  // 射击任务外部变量
uint8_t auto_mode_flag_qian = 0;  // 自动模式前一个标志
uint8_t auto_mode_flag = 0;  // 自动模式标志

/**
 * @brief 云台控制任务主函数
 * @param argument FreeRTOS任务参数
 * @note 此函数是云台控制的主要循环，周期性执行云台控制的所有步骤
 */
void Gimbal_Task(void const * argument)
{
    vTaskDelay(HERO_GIMBAL_INIT_TIME);  // 延时等待系统初始化完成
    
    Gimbal_Init(&mini_gimbal);  // 云台初始化

    /* 固定 1 kHz 周期：vTaskDelay(1) 的实际周期是 1~2 ms 且随任务调度抖动，
     * 速度环 kp 一高就会把这种抖动放大成高频振荡。vTaskDelayUntil 锁住平均周期。 */
    TickType_t last_wake = xTaskGetTickCount();

    while(1)
    {
        // 云台控制主循环
        Gimbal_Set_Mode(&mini_gimbal);  // 设置云台控制模式
        Gimbal_Mode_Change_Feedback_Change(&mini_gimbal);  // 模式切换反馈处理
        Gimbal_Feedback_Updata(&mini_gimbal);  // 更新反馈数据
        Gimbal_Mode_Set_Control(&mini_gimbal);  // 根据模式设置控制量

        Gimbal_Yaw_Limit_Setpoint(&mini_gimbal);  // yaw 角度方向限制
        Gimbal_Setpoint_Rate_Update(&mini_gimbal);   // 由最终设定值算速度前馈
        Gimbal_Control_Cacl(&mini_gimbal);  // 控制计算

        //Gimbal_ApplyPitchTravelLimit(&mini_gimbal);  // pitch 行程限位（全模式）
        Gimbal_ApplyPitchOutputGate(&mini_gimbal);   // pitch 最终电流门控：无力 / 反馈超时

        // 发送控制指令到电机
        CAN_cmd_gimbal_yaw((int16_t)mini_gimbal.yaw_gimbal_motor.give_current);
        CAN_motor_send_data_pitch((int16_t)mini_gimbal.pitch_gimbal_motor.give_current);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(GIMBAL_LOOP_TIME));  // 固定 1 kHz 周期
    }
}

/**
 * @brief 云台初始化函数
 * @param hero_gimbal_init 云台控制结构体指针
 * @note 初始化云台的所有参数、PID控制器、获取传感器数据指针等
 */
static void Gimbal_Init(gimbal_control_t *hero_gimbal_init)
{
    // 获取电机测量数据指针
	hero_gimbal_init->yaw_gimbal_motor.gimbal_motor_measure = get_motor_gimbal_yaw_measure_point();
	hero_gimbal_init->pitch_gimbal_motor.gimbal_motor_measure = get_motor_gimbal_pitch_measure_point();
    
    // 获取IMU数据指针
	hero_gimbal_init->gimbal_INS_angle_point = get_INS_angle_point();
	hero_gimbal_init->gimbal_INS_gyro_point = get_gyro_data_point();
    
    // 获取遥控器数据指针
	hero_gimbal_init->gimbal_dt7_remote_control = get_dt7_remote_control_point();
    
    // 初始化云台模式
	hero_gimbal_init->gimbal_mode = GIMBAL_ZERO_FORCE;  // 默认无力模式
    hero_gimbal_init->gimbal_mode_last = GIMBAL_ZERO_FORCE;
    hero_gimbal_init->yaw_gimbal_motor.gimbal_motor_mode = MOTOR_ZERO_FORCE;
    hero_gimbal_init->yaw_gimbal_motor.gimbal_motor_mode_last = MOTOR_ZERO_FORCE;
    hero_gimbal_init->pitch_gimbal_motor.gimbal_motor_mode = MOTOR_ZERO_FORCE;
    hero_gimbal_init->pitch_gimbal_motor.gimbal_motor_mode_last = MOTOR_ZERO_FORCE;
    
    // 初始化云台方向状态
	hero_gimbal_init->gimbal_angle_change.gimbal_change = GIMABL_NOMAL_FORWARD;  // 默认前向
	hero_gimbal_init->gimbal_angle_change.gimbal_change_last = GIMABL_NOMAL_FORWARD;
    
    // 初始化Yaw轴零位
	hero_gimbal_init->yaw_gimbal_motor.relative_ecd_aero = YAW_ZERO_ANGLE_SET;
    
    // 获取PC数据指针
	hero_gimbal_init->hero_pc = get_crg_pc_point();
    
    // 初始化角度计算相关变量
	hero_gimbal_init->yaw_gimbal_motor.feed_angle_cacl.in = 0;
	hero_gimbal_init->yaw_gimbal_motor.feed_angle_cacl.last_in = 0;
    
    // 初始化YAW轴相对编码器PID控制器
	fp32 yaw_speed_relative[3] = {YAW_ANGLE_KP_RELATIVE, YAW_ANGLE_KI_RELATIVE, YAW_ANGLE_KD_RELATIVE};
    fp32 yaw_angle_relative[3] = {YAW_SPEED_KP_RELATIVE, YAW_SPEED_KI_RELATIVE, YAW_SPEED_KD_RELATIVE};
	pid_init(&hero_gimbal_init->yaw_gimbal_motor.pid_gimbal_angle_relative, PID_POSITION, yaw_angle_relative, YAW_ANGLE_MAX_RELATIVE, YAW_ANGLE_I_MAX_RELATIVE);
	pid_init(&hero_gimbal_init->yaw_gimbal_motor.pid_gimbal_speed_relative, PID_POSITION, yaw_speed_relative, YAW_SPEED_MAX_RELATIVE, YAW_SPEED_I_MAX_RELATIVE);
    
    // 初始化YAW轴陀螺仪PID控制器
	fp32 yaw_speed[3] = {YAW_SPEED_KP, YAW_SPEED_KI, YAW_SPEED_KD};
    fp32 yaw_angle[3] = {YAW_ANGLE_KP, YAW_ANGLE_KI, YAW_ANGLE_KD};
	pid_init(&hero_gimbal_init->yaw_gimbal_motor.pid_gimbal_angle, PID_POSITION, yaw_angle, YAW_ANGLE_MAX, YAW_ANGLE_I_MAX);
	pid_init(&hero_gimbal_init->yaw_gimbal_motor.pid_gimbal_speed, PID_POSITION, yaw_speed, YAW_SPEED_MAX, YAW_SPEED_I_MAX);
    
    // 初始化YAW轴自瞄PID控制器
    fp32 yaw_speed_ac[3] = {YAW_SPEED_KP_AC, YAW_SPEED_KI_AC, YAW_SPEED_KD_AC};
    fp32 yaw_angle_ac[3] = {YAW_ANGLE_KP_AC, YAW_ANGLE_KI_AC, YAW_ANGLE_KD_AC};
    pid_init(&hero_gimbal_init->yaw_gimbal_motor.pid_gimbal_angle_ac, PID_POSITION, yaw_angle_ac, YAW_ANGLE_AC_MAX, YAW_ANGLE_I_AC_MAX);
	pid_init(&hero_gimbal_init->yaw_gimbal_motor.pid_gimbal_speed_ac, PID_POSITION, yaw_speed_ac, YAW_SPEED_AC_MAX, YAW_SPEED_I_AC_MAX);
    
    /* 初始化PITCH轴LQR控制器：唯一调用点是 Gimbal_Control_Cacl() 的 MOTOR_ENCONDE 分支里的 lqr_cal()。
     * Gimbal_Set_Mode() 不会给出 GIMBAL_ENCONDE，这条分支实际进不去，这一组参数当前不生效。 */
    fp32 pitch_speed[4] = {PITCH_SPEED_KP, PITCH_SPEED_KI, PITCH_SPEED_I_MAX, PITCH_SPEED_MAX};
    fp32 pitch_angle[4] = {PITCH_ANGLE_KP, PITCH_ANGLE_KI, PITCH_ANGLE_I_MAX, PITCH_ANGLE_MAX};
    fp32 pitch_current[4] = {PITCH_CURRENT_KP, 0, 0, PITCH_CURRENT_MAX};
    lqr_init(&hero_gimbal_init->pitch_gimbal_motor.lqr, pitch_speed, pitch_angle, pitch_current, 30000);

    /* 自瞄LQR：lqr_ac 没有任何 lqr_cal() 调用点，整组参数不生效，注释掉。 */
    // fp32 pitch_speed_ac[4] = {PITCH_SPEED_KP_AC, PITCH_SPEED_KI_AC, PITCH_SPEED_I_MAX, PITCH_SPEED_MAX};
    // fp32 pitch_angle_ac[4] = {PITCH_ANGLE_KP_AC, PITCH_ANGLE_KI_AC, PITCH_ANGLE_I_MAX, PITCH_ANGLE_MAX};
    // fp32 pitch_current_ac[4] = {PITCH_CURRENT_KP_AC, 0, 0, PITCH_CURRENT_MAX};
    // lqr_init(&hero_gimbal_init->pitch_gimbal_motor.lqr_ac, pitch_speed_ac, pitch_angle_ac, pitch_current_ac, 30000);

    /* 初始化PITCH轴角度环（遥控器模式）
     * 调用点：Gimbal_Control_Cacl() 的 GIMBAL_GYRO 分支，pid_calc(&pid_gimbal_angle, ...) */
	static const fp32 Pitch_joint_angle_pid[3] = {PITCH_JOINT_ANGLE_LOOP_KP, PITCH_JOINT_ANGLE_LOOP_KI, PITCH_JOINT_ANGLE_LOOP_KD};
	pid_init(&hero_gimbal_init->pitch_gimbal_motor.pid_gimbal_angle, PID_POSITION, Pitch_joint_angle_pid, PITCH_JOINT_RATE_LIMIT_RAD, PITCH_JOINT_ANGLE_LOOP_MAX_IOUT);

    /* 初始化PITCH轴转速环（遥控器模式）
     * 调用点：Gimbal_Pitch_Speed_Loop() 里的 pid_calc(pid, ...)，传入 &pid_gimbal_screw_speed */
	static const fp32 Pitch_SCREW_speed_pid[3] = {PITCH_SCREW_SPEED_PID_KP, PITCH_SCREW_SPEED_PID_KI, PITCH_SCREW_SPEED_PID_KD};
	pid_init(&hero_gimbal_init->pitch_gimbal_motor.pid_gimbal_screw_speed, PID_POSITION, Pitch_SCREW_speed_pid, PITCH_SCREW_SPEED_MAX_OUT, PITCH_SCREW_SPEED_MAX_IOUT);

    /* 绝对速度环PID：pid_gimbal_speed 只初始化、没有任何 pid_calc 调用点，参数不生效，注释掉。 */
    // static const fp32 Pitch_ABSOLUTE_speed_pid[3] = {PITCH_ABSOLUTE_SPEED_PID_KP, PITCH_ABSOLUTE_SPEED_PID_KI, PITCH_ABSOLUTE_SPEED_PID_KD};
    // pid_init(&hero_gimbal_init->pitch_gimbal_motor.pid_gimbal_speed, PID_POSITION, Pitch_ABSOLUTE_speed_pid, PITCH_ABSOLUTE_SPEED_PID_MAX_OUT, PITCH_ABSOLUTE_SPEED_PID_MAX_IOUT);

    /* 初始化PITCH轴角度环（自瞄）
     * 调用点：Gimbal_Control_Cacl() 的 GIMBAL_AUTO 分支，pid_calc(&pid_gimbal_angle_ac, ...) */
	static const fp32 Pitch_joint_angle_pid_ac[3] = {PITCH_AUTO_ANGLE_LOOP_KP, PITCH_JOINT_ANGLE_LOOP_KI, PITCH_JOINT_ANGLE_LOOP_KD};
	pid_init(&hero_gimbal_init->pitch_gimbal_motor.pid_gimbal_angle_ac, PID_POSITION, Pitch_joint_angle_pid_ac, PITCH_AUTO_RATE_LIMIT_RAD, PITCH_JOINT_ANGLE_LOOP_MAX_IOUT);

    /* 初始化PITCH轴转速环（自瞄）
     * 调用点：Gimbal_Pitch_Speed_Loop() 里的 pid_calc(pid, ...)，传入 &pid_gimbal_screw_speed_ac */
	static const fp32 Pitch_SCREW_speed_pid_ac[3] = {PITCH_SCREW_SPEED_PID_KP_AC, PITCH_SCREW_SPEED_PID_KI_AC, PITCH_SCREW_SPEED_PID_KD_AC};
	pid_init(&hero_gimbal_init->pitch_gimbal_motor.pid_gimbal_screw_speed_ac, PID_POSITION, Pitch_SCREW_speed_pid_ac, PITCH_SCREW_SPEED_MAX_OUT_AC, PITCH_SCREW_SPEED_MAX_IOUT_AC);

    /* 自瞄绝对速度环PID：pid_gimbal_speed_ac 同样没有 pid_calc 调用点，注释掉。 */
    // static const fp32 Pitch_ABSOLUTE_speed_pid_ac[3] = {PITCH_ABSOLUTE_SPEED_PID_KP_AC, PITCH_ABSOLUTE_SPEED_PID_KI_AC, PITCH_ABSOLUTE_SPEED_PID_KD_AC};
    // pid_init(&hero_gimbal_init->pitch_gimbal_motor.pid_gimbal_speed_ac, PID_POSITION, Pitch_ABSOLUTE_speed_pid_ac, PITCH_ABSOLUTE_SPEED_PID_MAX_OUT_AC, PITCH_ABSOLUTE_SPEED_PID_MAX_IOUT_AC);

    // 初始化内部状态
    auto_yaw_rate_ff = 0.0f;
    auto_target_active = 0;
    pitch_rpm_filt = 0.0f;
    pitch_scale_last = 0.0f;
    pitch_scale_valid_prev = 0U;
    pitch_geom_err_cnt = 0U;
    pitch_rpm_cmd = 0.0f;
    yaw_set_prev = 0.0f;
    pitch_auto_hard_stop = 0;
    
    // 初始化角度设定值
	hero_gimbal_init->pitch_gimbal_motor.absolute_angle_set = hero_gimbal_init->pitch_gimbal_motor.relative_angle_set = 0;
	hero_gimbal_init->yaw_gimbal_motor.absolute_angle_set = hero_gimbal_init->yaw_gimbal_motor.relative_angle_set = 0;
    
    // 初始化云台方向变化相关参数
	hero_gimbal_init->gimbal_angle_change.gimbal_change_flag = 0;
	hero_gimbal_init->gimbal_angle_change.gimbal_change_time = 0;
	hero_gimbal_init->gimbal_angle_change.gimbal_change_chassis_time = 0;
	hero_gimbal_init->gimbal_angle_change.gimbal_chnamge_chassis_flag = 0;
    
    // 更新反馈数据
    Gimbal_Feedback_Updata(hero_gimbal_init);
}

/**
 * @brief 设置云台控制模式
 * @param hero_gimbal_set_mode 云台控制结构体指针
 * @note 根据遥控器开关状态设置云台的控制模式
 */
static void Gimbal_Set_Mode(gimbal_control_t *hero_gimbal_set_mode)
{
    if(hero_gimbal_set_mode == NULL)
    {
        return;
    }
    
    // 右拨杆向上：比赛模式
	if(switch_is_up(hero_gimbal_set_mode->gimbal_dt7_remote_control->rc.s[RIGHT]))
	{
		hero_gimbal_set_mode->gimbal_mode = GIMBAL_GYRO;  // 默认陀螺仪模式
		
        // 鼠标右键按下：自动瞄准模式
		if(hero_gimbal_set_mode->gimbal_dt7_remote_control->mouse.press_r == 1)
		{
			hero_gimbal_set_mode->gimbal_mode = GIMBAL_AUTO;
		}
/* ===== ONE-KEY TURN-AROUND DISABLED (kept for rollback) =====
		else  // 开启自瞄的时候不允许掉头
		{
            // 保存上一次的云台方向
			hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_last = hero_gimbal_set_mode->gimbal_angle_change.gimbal_change;
            
            // 处理云台掉头控制逻辑
            // 条件：通道4 >= 300 或 按下E键，且掉头标志为 0、掉头等待时间满足
			if((hero_gimbal_set_mode->gimbal_dt7_remote_control->rc.ch[4] >= 300 || 
                hero_gimbal_set_mode->gimbal_dt7_remote_control->key.v & KEY_PRESSED_OFFSET_E) &&
                hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_flag == 0 &&
                hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_time >= YAW_CHANGE_WAIT_TIME/2)
		    {
                // 设置新的零位角度，切换为前向
				hero_gimbal_set_mode->yaw_gimbal_motor.relative_ecd_aero = YAW_CHANGE_ANGLE_SET;
				hero_gimbal_set_mode->gimbal_angle_change.gimbal_change = GIMABL_CHANGE_FORWARD;
				hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_flag = 1;
				hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_time = 0;
		    }
            // 条件：通道4 >= 300 或 按下E键，且掉头标志为 1、掉头等待时间满足
			else if((hero_gimbal_set_mode->gimbal_dt7_remote_control->rc.ch[4] >= 300 || 
                     hero_gimbal_set_mode->gimbal_dt7_remote_control->key.v & KEY_PRESSED_OFFSET_E) &&
                    hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_flag == 1 &&
                    hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_time >= YAW_CHANGE_WAIT_TIME/2)
			{
                // 恢复原始零位角度，切换为正常前向
				hero_gimbal_set_mode->yaw_gimbal_motor.relative_ecd_aero = YAW_ZERO_ANGLE_SET;
				hero_gimbal_set_mode->gimbal_angle_change.gimbal_change = GIMABL_NOMAL_FORWARD;
				hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_flag = 0;
				hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_time = 0;
			}
            
            // 更新掉头时间计数器，防止溢出
			if(hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_time <= YAW_CHANGE_WAIT_TIME)
			{
				hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_time++;
			}
			else
			{
				hero_gimbal_set_mode->gimbal_angle_change.gimbal_change_time = YAW_CHANGE_WAIT_TIME;
			}
		}

*/
	}
	else  // 调试模式
	{
        // 根据右拨杆位置设置模式
		if(switch_is_down(hero_gimbal_set_mode->gimbal_dt7_remote_control->rc.s[RIGHT]))
		{
			hero_gimbal_set_mode->gimbal_mode = GIMBAL_GYRO;
		}
		else if(switch_is_mid(hero_gimbal_set_mode->gimbal_dt7_remote_control->rc.s[RIGHT]))
		{
			hero_gimbal_set_mode->gimbal_mode = GIMBAL_GYRO;
		}
        
        // 调试模式下的自瞄控制
		if(hero_gimbal_set_mode->gimbal_mode == GIMBAL_GYRO)
		{
			if(switch_is_down(hero_gimbal_set_mode->gimbal_dt7_remote_control->rc.s[LEFT]) || 
               switch_is_mid(hero_gimbal_set_mode->gimbal_dt7_remote_control->rc.s[LEFT]))
			{
				hero_gimbal_set_mode->gimbal_mode = GIMBAL_GYRO;
			}
			else
			{
				hero_gimbal_set_mode->gimbal_mode = GIMBAL_AUTO;
			}
		}
	}
    
    // 根据云台模式设置电机模式
    if(hero_gimbal_set_mode->gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        hero_gimbal_set_mode->yaw_gimbal_motor.gimbal_motor_mode = MOTOR_ZERO_FORCE;
        hero_gimbal_set_mode->pitch_gimbal_motor.gimbal_motor_mode = MOTOR_ZERO_FORCE;
    }
    else if(hero_gimbal_set_mode->gimbal_mode == GIMBAL_ENCONDE)
    {
        hero_gimbal_set_mode->yaw_gimbal_motor.gimbal_motor_mode = MOTOR_ENCONDE;
        hero_gimbal_set_mode->pitch_gimbal_motor.gimbal_motor_mode = MOTOR_ENCONDE;
    }
    else if(hero_gimbal_set_mode->gimbal_mode == GIMBAL_GYRO || hero_gimbal_set_mode->gimbal_mode == GIMBAL_AUTO)
    {
        hero_gimbal_set_mode->yaw_gimbal_motor.gimbal_motor_mode = MOTOR_GYRO;
        hero_gimbal_set_mode->pitch_gimbal_motor.gimbal_motor_mode = MOTOR_GYRO;
    }
}

/**
 * @brief 模式切换反馈处理
 * @param hero_gimbal_mode_change_feedback_change 云台控制结构体指针
 * @note 处理模式切换时的初始值设置，避免突变
 */
static void Gimbal_Mode_Change_Feedback_Change(gimbal_control_t *hero_gimbal_mode_change_feedback_change)
{
    if(hero_gimbal_mode_change_feedback_change == NULL)
    {
        return;
    }

    /* GIMBAL_GYRO 和 GIMBAL_AUTO 的电机模式都是 MOTOR_GYRO，下面的
     * motor_mode_last 分支抓不到这两种模式之间的切换。这里按“云台模式”
     * 再做一次无扰切换：设定值对齐当前角度、清 PID、清速度指令斜坡。 */
    if(hero_gimbal_mode_change_feedback_change->gimbal_mode !=
       hero_gimbal_mode_change_feedback_change->gimbal_mode_last)
    {
        hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.absolute_angle_set =
            hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.absolute_angle;
        hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.absolute_angle_set =
            hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.absolute_angle;
        hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.absolute_gyro_set = 0.0f;
        hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.relative_omega_set = 0.0f;

        pid_clear(&hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.pid_gimbal_angle);
        pid_clear(&hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.pid_gimbal_speed);
        pid_clear(&hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.pid_gimbal_angle_ac);
        pid_clear(&hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.pid_gimbal_speed_ac);
        pid_clear(&hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.pid_gimbal_angle);
        pid_clear(&hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.pid_gimbal_angle_ac);
        pid_clear(&hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.pid_gimbal_screw_speed);
        pid_clear(&hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.pid_gimbal_screw_speed_ac);

        pitch_rpm_filt   = 0.0f;
        pitch_scale_valid_prev = 0U;
        pitch_rpm_cmd    = 0.0f;
        auto_yaw_rate_ff = 0.0f;
        auto_target_active = 0;
        yaw_set_prev   = hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.absolute_angle_set;
        pitch_auto_hard_stop = 0;

        hero_gimbal_mode_change_feedback_change->gimbal_mode_last =
            hero_gimbal_mode_change_feedback_change->gimbal_mode;
    }
    
    // YAW轴模式切换处理
    if(hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.gimbal_motor_mode == MOTOR_ZERO_FORCE && 
       hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.gimbal_motor_mode_last != MOTOR_ZERO_FORCE)
    {
        // 无力模式切换处理
    }
    else if(hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.gimbal_motor_mode == MOTOR_ENCONDE && 
            hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.gimbal_motor_mode_last != MOTOR_ENCONDE)
    {
        // 编码器模式：设置相对角度设定值为当前相对角度
    	hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.relative_angle_set = 
            hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.relative_angle;
    }
    else if(hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.gimbal_motor_mode == MOTOR_GYRO && 
            hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.gimbal_motor_mode_last != MOTOR_GYRO)
    {
        // 陀螺仪模式：设置绝对角度设定值为当前绝对角度
        hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.absolute_angle_set = 
            hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.absolute_angle;
        hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.absolute_angle_set = 
            hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.absolute_angle;
    }
    
    // PITCH轴模式切换处理
    if(hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.gimbal_motor_mode == MOTOR_ZERO_FORCE && 
       hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.gimbal_motor_mode_last != MOTOR_ZERO_FORCE)
    {
        // 无力模式切换处理
    }
    else if(hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.gimbal_motor_mode == MOTOR_ENCONDE && 
            hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.gimbal_motor_mode_last != MOTOR_ENCONDE)
    {
        // 编码器模式：设置相对角度设定值为当前相对角度
        hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.relative_angle_set = 
            hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.relative_angle;
    }
    else if(hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.gimbal_motor_mode == MOTOR_GYRO && 
            hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.gimbal_motor_mode_last != MOTOR_GYRO)
    {
        // 陀螺仪模式：设置绝对角度设定值为当前绝对角度
        hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.absolute_angle_set = 
            hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.absolute_angle;
        pid_clear(&hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.pid_gimbal_screw_speed);
    }
    
    // 保存当前模式为上一次模式
	hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.gimbal_motor_mode_last = 
        hero_gimbal_mode_change_feedback_change->pitch_gimbal_motor.gimbal_motor_mode;
	hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.gimbal_motor_mode_last = 
        hero_gimbal_mode_change_feedback_change->yaw_gimbal_motor.gimbal_motor_mode;
}

/**
 * @brief 更新反馈数据
 * @param hero_gimbal_feedback_updata 云台控制结构体指针
 * @note 从传感器读取并更新云台的角度、角速度等反馈数据
 */
static void Gimbal_Feedback_Updata(gimbal_control_t *hero_gimbal_feedback_updata)
{
    if(hero_gimbal_feedback_updata == NULL)
    {
        return;
    }
    
    // 更新PITCH轴反馈数据
    hero_gimbal_feedback_updata->pitch_gimbal_motor.relative_angle = 
        Motor_Ecd_To_Angle_pitch(hero_gimbal_feedback_updata->pitch_gimbal_motor.gimbal_motor_measure->ecd, PITCH_ZERO_ANGLE_SET);
    
    hero_gimbal_feedback_updata->pitch_gimbal_motor.absolute_angle = 
        *(hero_gimbal_feedback_updata->gimbal_INS_angle_point + INS_PITCH_ADDRESS_OFFSET);
    
	hero_gimbal_feedback_updata->pitch_gimbal_motor.absolute_gyro = 
        *(hero_gimbal_feedback_updata->gimbal_INS_gyro_point + INS_GYRO_Y_ADDRESS_OFFSET);
    
	hero_gimbal_feedback_updata->pitch_gimbal_motor.relative_omega =     //注意：这里是电机转子 rad/s，未含丝杆传动；只被编码器模式 LQR 消费（电机域）。要改成云台域必须同步重标定 LQR 增益，当前不要动
        (hero_gimbal_feedback_updata->pitch_gimbal_motor.gimbal_motor_measure->speed_rpm * MOTOR_RPM_RADS);
    
    // 更新YAW轴反馈数据      
    hero_gimbal_feedback_updata->yaw_gimbal_motor.relative_angle = 
        Motor_Ecd_To_Angle_yaw(hero_gimbal_feedback_updata->yaw_gimbal_motor.gimbal_motor_measure->ecd, 
                              hero_gimbal_feedback_updata->yaw_gimbal_motor.relative_ecd_aero);
    
	hero_gimbal_feedback_updata->yaw_gimbal_motor.relative_omega = 
        hero_gimbal_feedback_updata->yaw_gimbal_motor.gimbal_motor_measure->speed_rpm * MOTOR_RPM_RADS;
    
    hero_gimbal_feedback_updata->yaw_gimbal_motor.absolute_angle = 
        *(hero_gimbal_feedback_updata->gimbal_INS_angle_point + INS_YAW_ADDRESS_OFFSET);
    
	hero_gimbal_feedback_updata->yaw_gimbal_motor.absolute_gyro = 
        *(hero_gimbal_feedback_updata->gimbal_INS_gyro_point + INS_GYRO_Z_ADDRESS_OFFSET);

    /* 把 yaw 关节绝对编码器送给 IMU 任务：6 轴的 yaw 没有绝对观测，
       用编码器角速度当独立参考来在线修正陀螺零偏 */
       //
    INS_yaw_ecd_update(hero_gimbal_feedback_updata->yaw_gimbal_motor.gimbal_motor_measure->ecd,
                       (HAL_GetTick() - yaw_ecd_update_tick) < 20);
}

/* ==================== AUTO aim helpers ==================== */
/**
 * @brief PC vision target validity check
 * @note 只检查链路/数值是否可信，不再因为 pitch 超出机械限位就丢掉整帧目标。
 *       超出限位的目标会在后面被 Gimbal_Pitch_Clamp() 钳到限位内侧，
 *       云台走到限位就停，目标回来时再继续跟。
 */
static uint8_t Gimbal_Auto_Target_Valid(const autom_pc *pc)
{
    if (pc == NULL)
    {
        return 0;
    }
    if (pc->pc_enable_flag <= 0)
    {
        return 0;
    }
    if (pc->pc_fire_mode != 1 && pc->pc_fire_mode != 2)
    {
        return 0;
    }
    if (!(pc->pc_yaw > -PI && pc->pc_yaw < PI))
    {
        return 0;
    }
    /* NaN 会自然比较失败；视觉下行本身只允许 ±1.6 rad，这里保持一致。
     * 超出机械限位（-0.2 ~ 0.7）但仍在 ±1.6 内的目标会被接受，
     * 再由 Gimbal_Pitch_Clamp() 钳到限位内侧，不会因为超限丢整帧。 */
    if (!(pc->pc_pitch > -1.6f && pc->pc_pitch < 1.6f))
    {
        return 0;
    }
    return 1;
}

/**
 * @brief Normalize angle to [-PI, PI]
 */
static fp32 Gimbal_WrapPi(fp32 angle)
{
    while (angle > PI)
    {
        angle -= 2.0f * PI;
    }
    while (angle < -PI)
    {
        angle += 2.0f * PI;
    }
    return angle;
}

/**
 * @brief Linear slew limit for the pitch target
 */
static fp32 Gimbal_SlewLimit(fp32 current, fp32 target, fp32 max_step)
{
    fp32 diff = target - current;

    if (diff > max_step)
    {
        diff = max_step;
    }
    else if (diff < -max_step)
    {
        diff = -max_step;
    }
    return current + diff;
}

/**
 * @brief Shortest-path slew limit for the yaw target
 */
static fp32 Gimbal_SlewLimitAngle(fp32 current, fp32 target, fp32 max_step)
{
    fp32 diff = Gimbal_WrapPi(target - current);

    if (diff > max_step)
    {
        diff = max_step;
    }
    else if (diff < -max_step)
    {
        diff = -max_step;
    }
    return Gimbal_WrapPi(current + diff);
}

/**
 * @brief 把 pitch 设定值钳到行程内侧
 * @note 设定值最多到 MAX-MARGIN / MIN+MARGIN，给预测刹车留出距离。
 *       目标在限位外时不再丢帧，而是停在这里等目标回来。
 */
static fp32 Gimbal_Pitch_Clamp(fp32 angle)
{
    fp32 hi = (fp32)PITCH_TRAVEL_MAX_RAD - (fp32)PITCH_TRAVEL_MARGIN_RAD;
    fp32 lo = (fp32)PITCH_TRAVEL_MIN_RAD + (fp32)PITCH_TRAVEL_MARGIN_RAD;

    if (angle > hi)
    {
        angle = hi;
    }
    else if (angle < lo)
    {
        angle = lo;
    }
    return angle;
}

/**
 * @brief pitch 速度指令斜坡
 * @note 摇杆/位置环给出阶跃指令时，按 PITCH_SCREW_ACCEL_RPM_S 逐步逼近，
 *       避免速度环一上来就饱和、激励丝杆和减速箱的机械共振。
 */
static fp32 Gimbal_Pitch_Ramp(fp32 target_rpm)
{
    fp32 step = (fp32)PITCH_SCREW_ACCEL_RPM_S * GIMBAL_DT;

    if (target_rpm > pitch_rpm_cmd + step)
    {
        pitch_rpm_cmd += step;
    }
    else if (target_rpm < pitch_rpm_cmd - step)
    {
        pitch_rpm_cmd -= step;
    }
    else
    {
        pitch_rpm_cmd = target_rpm;
    }
    return pitch_rpm_cmd;
}

/* ==================== PITCH 丝杆运动学：电机转速 <-> 云台角速度 ====================
 * 机构参数（gimbal_configuration.h）：a=164.80 mm，b=157.56 mm，导程 2 mm，
 * 减速比 19:1（3508 内置减速箱）。
 * 余弦定理：L^2 = a^2 + b^2 - 2ab*cos(gamma + delta)
 * 丝杆线速度 V = (n/GR)*p/60 [mm/s]，且 V = (dL/dgamma) * (dgamma/dt)，于是
 *   k = p*L / (30*GR*sqrt((L^2-(a-b)^2)*((a+b)^2-L^2)))   [rad/s per 转子 rpm]
 * k 恒为正，方向统一由 PITCH_TRAVEL_DIR 给出：
 *   云台角速度 = PITCH_TRAVEL_DIR * k * 电机转速
 *   电机转速   = PITCH_TRAVEL_DIR * 云台角速度 / k
 * k 随俯仰角变化（水平位置最小、行程两端更大），所以每次用到都要按当前角度现算。
 * gamma 取 IMU absolute_angle：底盘 pitch 和安装偏置目前都按 0 处理。
 */
#define PITCH_SCREW_GEAR_RATIO    19.2f    /* 电机转子:丝杆，3508 内置减速箱；19:1 已确认，19.2 按旧注释 */
#define PITCH_SCREW_DELTA_RAD     1.033494f /* beta+theta = 59.215 deg */
#define PITCH_SCREW_AB2_MM2       51931.776f /* 2ab */
#define PITCH_SCREW_A2B2_MM2      51984.1936f /* a^2+b^2 */
#define PITCH_SCREW_LMIN_MM       0//121.49f  /* 行程内丝杆长度范围，机构几何推导 */
#define PITCH_SCREW_LMAX_MM       300  // 254.43f
#define PITCH_SCREW_K_MIN         5.0e-8f  /* k 合理范围（导程2mm+减速19.2 时为 1.18e-5~1.67e-5），拦配置错误 */
#define PITCH_SCREW_K_MAX         4.0e-5f

/* 转子 rpm -> 云台 pitch 角速度 (rad/s) 的换算系数，依赖当前俯仰角 gamma */
int err_num_scale = 0;
float L_tem=0;
static fp32 Gimbal_Pitch_Geometry_Scale(const gimbal_control_t *g)
{
    fp32 gamma;
    fp32 L;
    fp32 d1;
    fp32 d2;
    fp32 k;

    if (g == NULL)
    {
        return 0.0f;
    }

    gamma = g->pitch_gimbal_motor.absolute_angle;   /* IMU 机构相对角，rad（底盘关系数按 0） */

    /* 数值保护：IMU 未就绪或数据异常（NaN 比较自然失败）时返回 0 */
    if (!(gamma > -1.0f && gamma < 1.0f))
    {
        err_num_scale=1;
        pitch_geom_err_cnt++;
        return 0.0f;
    }

    L = sqrtf(PITCH_SCREW_A2B2_MM2 - PITCH_SCREW_AB2_MM2 * cosf(gamma + PITCH_SCREW_DELTA_RAD));

    L_tem=L;
    if (!(L > PITCH_SCREW_LMIN_MM && L < PITCH_SCREW_LMAX_MM))
    {err_num_scale=2;
        pitch_geom_err_cnt++;
        return 0.0f;
    }

    d1 = L * L - 7.24f * 7.24f;          /* L^2-(a-b)^2 */
    d2 = 322.36f * 322.36f - L * L;      /* (a+b)^2-L^2 */
    if (!(d1 > 0.0f && d2 > 0.0f))
    {
        err_num_scale=3;
        pitch_geom_err_cnt++;
        return 0.0f;
    }

    k = 2.0f * L / (30.0f * PITCH_SCREW_GEAR_RATIO * sqrtf(d1 * d2));  /* 导程 p=2 mm */

    /* k 合理范围：能拦住 NaN/Inf 和导程、减速比等配置错误 */
    if (!(k > PITCH_SCREW_K_MIN && k < PITCH_SCREW_K_MAX))
    {
        err_num_scale=4;
        pitch_geom_err_cnt++;
        return 0.0f;
    }
    return k;
}

/**
 * @brief 云台角速度目标换算成电机目标转速
 * @param joint_rate 云台 pitch 角速度目标，rad/s，抬头为正
 * @param scale 丝杆换算系数 k，rad/s per rpm
 * @return 电机转子目标转速，rpm
 */
static fp32 Gimbal_Pitch_JointRate_To_RotorRpm(fp32 joint_rate, fp32 scale)
{
    if (!(scale > 0.0f))
    {
        return 0.0f;
    }
    return (fp32)PITCH_TRAVEL_DIR * joint_rate / scale;
}

/**
 * @brief 电机实际转速换算成云台实际角速度
 * @param rotor_rpm 电机转子实际转速，rpm
 * @param scale 丝杆换算系数 k，rad/s per rpm
 * @return 云台 pitch 角速度，rad/s，抬头为正
 */
static fp32 Gimbal_Pitch_RotorRpm_To_JointRate(fp32 rotor_rpm, fp32 scale)
{
    return (fp32)PITCH_TRAVEL_DIR * scale * rotor_rpm;
}

/**
 * @brief 遥控器俯仰杆 -> 云台 pitch 目标角速度
 * @note 摇杆范围 -660~660，死区 20 计数，过死区后线性映射：满杆 0.5 rad/s。
 *       推杆方向由 PITCH_RC_STICK_DIR 统一定义：当前推杆向上是低头（负角速度），
 *       与原来“上推低头”的手感一致。
 */
static fp32 Gimbal_Pitch_Remote_JointRate(const gimbal_control_t *g)
{
    int16_t stick = 0;

    if (g == NULL || g->gimbal_dt7_remote_control == NULL)
    {
        return 0.0f;
    }

    Remote_Deadband_Limit(g->gimbal_dt7_remote_control->rc.ch[PITCH_CHANNEL], stick, PITCH_RC_DEADBAND);

    return (fp32)stick * (fp32)PITCH_JOINT_RATE_PER_STICK * (fp32)PITCH_RC_STICK_DIR;
}

/**
 * @brief 限制摇杆积分的设定值超前量
 * @note 丝杆能给的角速度只有 0.1 rad/s 量级，满杆 0.5 rad/s 的设定值会比实际角度
 *       越跑越远，松杆后云台还得追回来。这里把设定值拉回实际角度附近，
 *       只允许它领先 PITCH_SETPOINT_LEAD_LIMIT_RAD。
 *       视觉目标不走这个限制：它是绝对角度，走滑移限速。
 */
static void Gimbal_Pitch_Limit_Setpoint_Lead(gimbal_control_t *g)
{
    fp32 measured;
    fp32 lead_up;
    fp32 lead_down;

    if (g == NULL)
    {
        return;
    }

    measured  = g->pitch_gimbal_motor.absolute_angle;
    lead_up   = measured + (fp32)PITCH_SETPOINT_LEAD_LIMIT_RAD;
    lead_down = measured - (fp32)PITCH_SETPOINT_LEAD_LIMIT_RAD;

    if (g->pitch_gimbal_motor.absolute_angle_set > lead_up)
    {
        g->pitch_gimbal_motor.absolute_angle_set = lead_up;
    }
    else if (g->pitch_gimbal_motor.absolute_angle_set < lead_down)
    {
        g->pitch_gimbal_motor.absolute_angle_set = lead_down;
    }
}

/**
 * @brief 视觉角加速度/角速度前馈换算成电流
 * @note tau = J*alpha_r + b*omega_r [N*m]，按 tau/Kt 换成安培，再换成 C620 电流指令刻度。
 *       输出是电机坐标系（正电流让 pitch 减小），所以最后乘 PITCH_TRAVEL_DIR。
 *       增益 PITCH_AUTO_ACCEL_FF_GAIN 默认 0，台架标定后再打开。
 */
static fp32 Gimbal_Pitch_Acceleration_Feedforward(fp32 joint_acc, fp32 joint_rate)
{
    fp32 torque;
    fp32 current;

    torque = (fp32)PITCH_AUTO_INERTIA * joint_acc + (fp32)PITCH_AUTO_VISCOUS * joint_rate;
    current = torque / (fp32)PITCH_MOTOR_TORQUE_CONSTANT * (fp32)PITCH_CURRENT_COUNT_PER_AMPERE;

    return (fp32)PITCH_TRAVEL_DIR * (fp32)PITCH_AUTO_ACCEL_FF_GAIN * current;
}

/**
 * @brief pitch 转速环：角速度目标 -> 电机目标转速 -> 电流
 * @param pid 遥控模式传 &pid_gimbal_screw_speed，自瞄传 &pid_gimbal_screw_speed_ac
 * @note 目标先经丝杆运动学换算成电机转速，再和实测转速做 PID；
 *       增益是电机坐标系（A/rpm），与机构几何无关，换丝杆不用重标。
 *       反馈每拍都进一阶低通：必须逐拍更新，不能只在恢复有效时播种一次，
 *       否则 PID 会一直用第一次的采样值。
 */
float filter_a=0.7;
static fp32 Gimbal_Pitch_Speed_Loop(gimbal_control_t *g, fp32 joint_rate_target, pid_type_def *pid)
{
    fp32 scale;
    fp32 rotor_rpm_target;
    fp32 rotor_rpm_feedback;
    fp32 out;

    if (g == NULL || pid == NULL)
    {
        return 0.0f;
    }

    scale = Gimbal_Pitch_Geometry_Scale(g);
    if (!(scale > 0.0f))
    {
        /* 几何/数据无效：冻结滤波器，本周期不出力，避免脏数据进 PID */
        pitch_scale_valid_prev = 0U;
        return 0.0f;
    }
    scale=filter_a*scale+(1-filter_a)*pitch_scale_last;  // 滤波，避免几何计算抖动
    pitch_scale_last = scale;


    rotor_rpm_target = Gimbal_Pitch_JointRate_To_RotorRpm(joint_rate_target, scale);

    /* 目标转速不能超过电机能力，否则 PID 会一直看着一个追不上的目标；
     * 限幅放在斜坡之前，斜坡状态本身也就不会跑到电机能力之外。 */
    if (rotor_rpm_target > (fp32)PITCH_ROTOR_RPM_LIMIT)
    {
        rotor_rpm_target = (fp32)PITCH_ROTOR_RPM_LIMIT;
    }
    else if (rotor_rpm_target < -(fp32)PITCH_ROTOR_RPM_LIMIT)
    {
        rotor_rpm_target = -(fp32)PITCH_ROTOR_RPM_LIMIT;
    }

    /* 再做斜坡，防止阶跃激励丝杆和减速箱的机械共振 */
   // rotor_rpm_target = Gimbal_Pitch_Ramp(rotor_rpm_target);

    rotor_rpm_feedback = (fp32)g->pitch_gimbal_motor.gimbal_motor_measure->speed_rpm;

    /* 无效->有效（或刚进模式）：用当前实测重新播种滤波器，并清 PID 历史，
     * 否则冻结的旧值会被当成反馈，恢复第一拍可能直接顶到电流限幅。 */
    if (!pitch_scale_valid_prev)
    {
        pitch_rpm_filt = rotor_rpm_feedback;
        pitch_scale_valid_prev = 1U;
        pid_clear(pid);
    }
    else if ((fp32)PITCH_SCREW_SPEED_LPF_ALPHA >= 1.0f)
    {
        pitch_rpm_filt = rotor_rpm_feedback;
    }
    else
    {
        pitch_rpm_filt += (fp32)PITCH_SCREW_SPEED_LPF_ALPHA * (rotor_rpm_feedback - pitch_rpm_filt);
    }

    //out = pid_calc(pid, pitch_rpm_filt, rotor_rpm_target);
    out = pid_calc(pid, rotor_rpm_feedback, rotor_rpm_target);
    
    //out += (fp32)PITCH_SCREW_SPEED_KFF * rotor_rpm_target;

    if (out > pid->max_out)
    {
        out = pid->max_out;
    }
    else if (out < -pid->max_out)
    {
        out = -pid->max_out;
    }
    return out;
}

/**
 * @brief 根据模式设置控制输入
 * @param hero_gimbal_mode_set_control 云台控制结构体指针
 * @note 根据不同的控制模式计算控制增量，并更新设定值
 */
static void Gimbal_Mode_Set_Control(gimbal_control_t *hero_gimbal_mode_set_control)
{
    if(hero_gimbal_mode_set_control == NULL)
    {
        return;
    }
    
    fp32 add_yaw_angle = 0.0f;    // YAW轴角度增量
    fp32 add_pitch_angle = 0.0f;   // PITCH轴角度增量
    fp32 pitch_joint_rate = 0.0f;  // PITCH 目标角速度，rad/s

    /* 这两个前馈量每周期重新计算，只有自瞄有效目标时才非零 */
    auto_yaw_rate_ff   = 0.0f;
    auto_target_active = 0;
    
    // 根据不同模式调用对应的控制函数
    if(hero_gimbal_mode_set_control->gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        Gimbal_Zero_Force_Control(&add_yaw_angle, &add_pitch_angle, hero_gimbal_mode_set_control);
    }
    else if(hero_gimbal_mode_set_control->gimbal_mode == GIMBAL_ENCONDE)
    {
        // 编码器模式：相对角度控制
        Gimbal_Relative_Angle_Control(&add_yaw_angle, &add_pitch_angle, hero_gimbal_mode_set_control);
        
        // 更新相对角度设定值
        hero_gimbal_mode_set_control->pitch_gimbal_motor.relative_angle_set += add_pitch_angle;
        hero_gimbal_mode_set_control->yaw_gimbal_motor.relative_angle_set += add_yaw_angle;
        
        // YAW轴角度限幅 [-π, π]
        if(hero_gimbal_mode_set_control->yaw_gimbal_motor.relative_angle_set > PI)
            hero_gimbal_mode_set_control->yaw_gimbal_motor.relative_angle_set -= 2 * PI;
        else if(hero_gimbal_mode_set_control->yaw_gimbal_motor.relative_angle_set < -PI)
            hero_gimbal_mode_set_control->yaw_gimbal_motor.relative_angle_set += 2 * PI;
        
        // PITCH轴角度限幅
        if(hero_gimbal_mode_set_control->pitch_gimbal_motor.relative_angle_set > GIMBAL_PITCH_RELATIVE_MAX_ANGLE)
            hero_gimbal_mode_set_control->pitch_gimbal_motor.relative_angle_set = GIMBAL_PITCH_RELATIVE_MAX_ANGLE;
        else if(hero_gimbal_mode_set_control->pitch_gimbal_motor.relative_angle_set < GIMBAL_PITCH_RELATIVE_MIN_ANGLE)
            hero_gimbal_mode_set_control->pitch_gimbal_motor.relative_angle_set = GIMBAL_PITCH_RELATIVE_MIN_ANGLE;
    }
    else if(hero_gimbal_mode_set_control->gimbal_mode == GIMBAL_GYRO)
    {
        // 陀螺仪模式：绝对角度控制
        Gimbal_Absolute_Angle_Control(&add_yaw_angle, &add_pitch_angle, hero_gimbal_mode_set_control);
        
        // 更新绝对角度设定值
        hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set += add_yaw_angle;

        /* PITCH：摇杆先给出目标角速度，按控制周期积分成目标角度。
         * 角度环只负责跟踪这个设定值，最终电流由丝杆转速环算。 */
        pitch_joint_rate = Gimbal_Pitch_Remote_JointRate(hero_gimbal_mode_set_control);
        hero_gimbal_mode_set_control->pitch_gimbal_motor.absolute_angle_set += pitch_joint_rate * GIMBAL_DT;
        Gimbal_Pitch_Limit_Setpoint_Lead(hero_gimbal_mode_set_control);
        
/* ===== TURN-AROUND +/-PI COMPENSATION DISABLED (kept for rollback) =====
        // 处理云台掉头逻辑
		if(hero_gimbal_mode_set_control->gimbal_angle_change.gimbal_change != 
           hero_gimbal_mode_set_control->gimbal_angle_change.gimbal_change_last)
		{
			if(hero_gimbal_mode_set_control->gimbal_angle_change.gimbal_change == GIMABL_NOMAL_FORWARD)
			{
                // 从掉头状态恢复：加π 
				hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set = 
                    hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set + PI;
			}
			else if(hero_gimbal_mode_set_control->gimbal_angle_change.gimbal_change == GIMABL_CHANGE_FORWARD)
			{
                // 进入掉头状态：减π
				hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set = 
                    hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set - PI;
			}
		}

*/
        
        // YAW轴角度限幅 [-π, π]
        if(hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set > PI)
            hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set -= 2 * PI;
        else if(hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set < -PI)
            hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set += 2 * PI;
        
    }
    else if(hero_gimbal_mode_set_control->gimbal_mode == GIMBAL_AUTO)
    {
        /* AUTO 使用独立的一套 yaw / pitch 控制器（见 Gimbal_Control_Cacl）：
         * - yaw：自瞄角度环 + 自瞄速度环；
         * - pitch：自瞄角度环 + 自瞄丝杆转速环，叠加视觉角速度/角加速度前馈。
         * 这里只负责生成设定值：视觉目标 -> 滑移限速 -> 限位钳位。 */
        if(Gimbal_Auto_Target_Valid(hero_gimbal_mode_set_control->hero_pc))
        {
            fp32 yaw_target;
            fp32 pitch_target;
            fp32 yaw_old;
            fp32 pitch_old;
            fp32 yaw_new;
            fp32 pitch_new;

            auto_target_active = 1;

            Gimbal_Auto_Control(&add_yaw_angle, &add_pitch_angle, hero_gimbal_mode_set_control);
            yaw_target   = Gimbal_WrapPi(add_yaw_angle);
            /* 关键：不再因为目标超限就丢帧，而是钳到限位内侧；云台到限位就停 */
            pitch_target = Gimbal_Pitch_Clamp(add_pitch_angle);

            yaw_old   = hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set;
            pitch_old = hero_gimbal_mode_set_control->pitch_gimbal_motor.absolute_angle_set;

            yaw_new = Gimbal_SlewLimitAngle(yaw_old, yaw_target, AUTO_YAW_SET_RATE * GIMBAL_DT);
            pitch_new = Gimbal_SlewLimit(pitch_old, pitch_target, AUTO_PITCH_SET_RATE * GIMBAL_DT);
            pitch_new = Gimbal_Pitch_Clamp(pitch_new);

            hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set   = yaw_new;
            hero_gimbal_mode_set_control->pitch_gimbal_motor.absolute_angle_set = pitch_new;
        }
        else
        {
            /* 视觉丢目标：遥控器接管。yaw 用摇杆/鼠标积分设定值；
             * pitch 和普通模式一样，用摇杆角速度积分目标角度，
             * 重新捕获目标时从当前位置继续，设定值不会跳变。 */
            Gimbal_Absolute_Angle_Control(&add_yaw_angle, &add_pitch_angle, hero_gimbal_mode_set_control);
            hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set += add_yaw_angle;

            pitch_joint_rate = Gimbal_Pitch_Remote_JointRate(hero_gimbal_mode_set_control);
            hero_gimbal_mode_set_control->pitch_gimbal_motor.absolute_angle_set += pitch_joint_rate * GIMBAL_DT;
            Gimbal_Pitch_Limit_Setpoint_Lead(hero_gimbal_mode_set_control);
        }

        hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set =
            Gimbal_WrapPi(hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set);
        hero_gimbal_mode_set_control->pitch_gimbal_motor.absolute_angle_set =
            Gimbal_Pitch_Clamp(hero_gimbal_mode_set_control->pitch_gimbal_motor.absolute_angle_set);
    }

    /* 所有模式统一再钳一次，防止任何分支把 pitch 设定值写出限位 */
    hero_gimbal_mode_set_control->pitch_gimbal_motor.absolute_angle_set =
        Gimbal_Pitch_Clamp(hero_gimbal_mode_set_control->pitch_gimbal_motor.absolute_angle_set);
    hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set =
        Gimbal_WrapPi(hero_gimbal_mode_set_control->yaw_gimbal_motor.absolute_angle_set);
}

/**
 * @brief 由“最终设定值”的变化率计算速度前馈
 * @note 必须在 yaw 限位钳位之后调用，这样目标进禁止区时前馈也会跟着被钳住，
 *       不会出现“设定值已经停在限位、前馈还在往里推”的情况。
 */
static void Gimbal_Setpoint_Rate_Update(gimbal_control_t *g)
{
    fp32 yaw_now;

    if (g == NULL)
    {
        return;
    }

    yaw_now = g->yaw_gimbal_motor.absolute_angle_set;

    auto_yaw_rate_ff = Gimbal_WrapPi(yaw_now - yaw_set_prev) / GIMBAL_DT;

    yaw_set_prev = yaw_now;
}

/**
 * @brief 控制计算
 * @param hero_gimbal_control_cacl 云台控制结构体指针
 * @note 根据电机模式和控制模式计算最终的控制电流
 */
static void Gimbal_Control_Cacl(gimbal_control_t *hero_gimbal_control_cacl)
{
    // 无力模式
    if(hero_gimbal_control_cacl->yaw_gimbal_motor.gimbal_motor_mode == MOTOR_ZERO_FORCE)
    {
        hero_gimbal_control_cacl->yaw_gimbal_motor.give_current = 0;
        hero_gimbal_control_cacl->pitch_gimbal_motor.give_current = 0;
    }
    // 编码器模式
    else if(hero_gimbal_control_cacl->yaw_gimbal_motor.gimbal_motor_mode == MOTOR_ENCONDE)
    {
        // YAW轴：相对角度PID控制
		hero_gimbal_control_cacl->yaw_gimbal_motor.relative_omega_set = 
            pid_calc_gimbal(&hero_gimbal_control_cacl->yaw_gimbal_motor.pid_gimbal_angle_relative,
                           hero_gimbal_control_cacl->yaw_gimbal_motor.relative_angle,
                           hero_gimbal_control_cacl->yaw_gimbal_motor.relative_angle_set);
        
		hero_gimbal_control_cacl->yaw_gimbal_motor.give_current = 
            pid_calc(&hero_gimbal_control_cacl->yaw_gimbal_motor.pid_gimbal_speed_relative,
                    hero_gimbal_control_cacl->yaw_gimbal_motor.relative_omega,
                    hero_gimbal_control_cacl->yaw_gimbal_motor.relative_omega_set);
        
        // PITCH轴：LQR控制
		fp32 pitch_feedback_enconde[3] = {
            (fp32) hero_gimbal_control_cacl->pitch_gimbal_motor.relative_omega,
            (fp32) hero_gimbal_control_cacl->pitch_gimbal_motor.relative_angle,
            (fp32) hero_gimbal_control_cacl->pitch_gimbal_motor.gimbal_motor_measure->given_current
        };
        
		fp32 pitch_set_enconde[3] = {
            0,
            (fp32) hero_gimbal_control_cacl->pitch_gimbal_motor.relative_angle_set,
            0
        };
        
		hero_gimbal_control_cacl->pitch_gimbal_motor.give_current = 
            lqr_cal(&hero_gimbal_control_cacl->pitch_gimbal_motor.lqr,
                   pitch_feedback_enconde,
                   pitch_set_enconde);
    }
    // 陀螺仪模式
    else if(hero_gimbal_control_cacl->yaw_gimbal_motor.gimbal_motor_mode == MOTOR_GYRO)
    {
        // 普通陀螺仪模式
        if(hero_gimbal_control_cacl->gimbal_mode == GIMBAL_GYRO)
        {
            // YAW轴：普通模式串级PID（和自瞄完全分开）
			hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_gyro_set = 
                pid_calc_gimbal(&hero_gimbal_control_cacl->yaw_gimbal_motor.pid_gimbal_angle,
                               hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_angle,
                               hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_angle_set);
            
			hero_gimbal_control_cacl->yaw_gimbal_motor.give_current = 
                pid_calc(&hero_gimbal_control_cacl->yaw_gimbal_motor.pid_gimbal_speed,
                        hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_gyro,
                        hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_gyro_set);
            
            /* PITCH：角度环 -> 丝杆转速环（3508 + C620 + 丝杆）。
             * 摇杆已经在 Gimbal_Mode_Set_Control 里积分成目标角度，
             * 这里把角度误差算成角速度目标，再叠加摇杆角速度前馈。 */
            {
                fp32 joint_rate_target;

                joint_rate_target = pid_calc(&hero_gimbal_control_cacl->pitch_gimbal_motor.pid_gimbal_angle,
                                             hero_gimbal_control_cacl->pitch_gimbal_motor.absolute_angle,
                                             hero_gimbal_control_cacl->pitch_gimbal_motor.absolute_angle_set);

                /* 前馈：摇杆给出的角速度直接叠上去，角度环只补剩余误差 */
                joint_rate_target += Gimbal_Pitch_Remote_JointRate(hero_gimbal_control_cacl);

                if (joint_rate_target > (fp32)PITCH_JOINT_RATE_LIMIT_RAD)
                {
                    joint_rate_target = (fp32)PITCH_JOINT_RATE_LIMIT_RAD;
                }
                else if (joint_rate_target < -(fp32)PITCH_JOINT_RATE_LIMIT_RAD)
                {
                    joint_rate_target = -(fp32)PITCH_JOINT_RATE_LIMIT_RAD;
                }

                hero_gimbal_control_cacl->pitch_gimbal_motor.give_current =
                    Gimbal_Pitch_Speed_Loop(hero_gimbal_control_cacl,
                                            joint_rate_target,
                                            &hero_gimbal_control_cacl->pitch_gimbal_motor.pid_gimbal_screw_speed);
            }
        }
        // 自动瞄准模式：使用独立的 yaw / pitch PID
        else if(hero_gimbal_control_cacl->gimbal_mode == GIMBAL_AUTO)
        {
            fp32 yaw_rate;

            /* ---------- YAW：自瞄角度环 -> 自瞄速度环 ---------- */
            yaw_rate = pid_calc_gimbal(&hero_gimbal_control_cacl->yaw_gimbal_motor.pid_gimbal_angle_ac,
                                       hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_angle,
                                       hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_angle_set);
            //yaw_rate += (fp32)YAW_AUTO_RATE_FF * auto_yaw_rate_ff;

            if (yaw_rate > (fp32)YAW_ANGLE_AC_MAX)
            {
                yaw_rate = (fp32)YAW_ANGLE_AC_MAX;
            }
            else if (yaw_rate < -(fp32)YAW_ANGLE_AC_MAX)
            {
                yaw_rate = -(fp32)YAW_ANGLE_AC_MAX;
            }

            hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_gyro_set = yaw_rate;
            hero_gimbal_control_cacl->yaw_gimbal_motor.give_current =
                pid_calc(&hero_gimbal_control_cacl->yaw_gimbal_motor.pid_gimbal_speed_ac,
                         hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_gyro,
                         hero_gimbal_control_cacl->yaw_gimbal_motor.absolute_gyro_set);

            /* ---------- PITCH：角度环 -> 丝杆转速环，叠加视觉前馈 ----------
             * 轨迹前馈 J*alpha_r + b*omega_r 拆成两部分：
             *   角速度部分直接加到角速度目标（本来就知道该以多快转过去）；
             *   力矩部分按 tau/Kt 换成电流，补在转速环输出上。
             * 视觉丢目标时遥控器接管，摇杆角速度当作前馈。 */
            {
                fp32 joint_rate_target;

                joint_rate_target = pid_calc(&hero_gimbal_control_cacl->pitch_gimbal_motor.pid_gimbal_angle_ac,
                                             hero_gimbal_control_cacl->pitch_gimbal_motor.absolute_angle,
                                             hero_gimbal_control_cacl->pitch_gimbal_motor.absolute_angle_set);

                if (auto_target_active)
                {
                    joint_rate_target += (fp32)PITCH_AUTO_RATE_FF_GAIN
                                       * hero_gimbal_control_cacl->hero_pc->pc_pitch_vel;
                }
                else
                {
                    joint_rate_target += Gimbal_Pitch_Remote_JointRate(hero_gimbal_control_cacl);
                }

                if (joint_rate_target > (fp32)PITCH_AUTO_RATE_LIMIT_RAD)
                {
                    joint_rate_target = (fp32)PITCH_AUTO_RATE_LIMIT_RAD;
                }
                else if (joint_rate_target < -(fp32)PITCH_AUTO_RATE_LIMIT_RAD)
                {
                    joint_rate_target = -(fp32)PITCH_AUTO_RATE_LIMIT_RAD;
                }

                hero_gimbal_control_cacl->pitch_gimbal_motor.give_current =
                    Gimbal_Pitch_Speed_Loop(hero_gimbal_control_cacl,
                                            joint_rate_target,
                                            &hero_gimbal_control_cacl->pitch_gimbal_motor.pid_gimbal_screw_speed_ac);

                if (auto_target_active)
                {
                    hero_gimbal_control_cacl->pitch_gimbal_motor.give_current +=
                        Gimbal_Pitch_Acceleration_Feedforward(hero_gimbal_control_cacl->hero_pc->pc_pitch_acc,
                                                              hero_gimbal_control_cacl->hero_pc->pc_pitch_vel);
                }
            }
        }
    }
}

/**
 * @brief YAW轴编码器值转换为角度
 * @param ecd 编码器原始值
 * @param ecd_zero_angle_set 编码器零位
 * @return 计算得到的角度值（弧度）
 * @note 处理编码器溢出，将编码器值转换为弧度
 */
static fp32 Motor_Ecd_To_Angle_yaw(uint16_t ecd, uint16_t ecd_zero_angle_set)
{
    int32_t relative_ecd = ecd - ecd_zero_angle_set;
    
    // 处理编码器溢出
    if(relative_ecd > HALF_ECD_RANGE)
    {
        relative_ecd -= ECD_RANGE;
    }
    else if(relative_ecd < -HALF_ECD_RANGE)
    {
        relative_ecd += ECD_RANGE;
    }
    
    return relative_ecd * ECD_TO_RAD;  // 转换为弧度
}

/**
 * @brief PITCH轴编码器值转换为角度
 * @param ecd 编码器原始值
 * @param ecd_zero_angle_set 编码器零位
 * @return 计算得到的角度值（弧度）
 * @note 处理编码器溢出，将编码器值转换为弧度
 */
static fp32 Motor_Ecd_To_Angle_pitch(uint16_t ecd, uint16_t ecd_zero_angle_set)
{
    int32_t relative_ecd = ecd - ecd_zero_angle_set;
    
    // 处理编码器溢出
    if(relative_ecd > HALF_ECD_RANGE)
    {
        relative_ecd -= ECD_RANGE;
    }
    else if(relative_ecd < -HALF_ECD_RANGE)
    {
        relative_ecd += ECD_RANGE;
    }
    
    return relative_ecd * MOTOR_ECD_TO_RAD;  // 转换为弧度
}

/**
 * @brief 获取云台控制结构体指针
 * @return 计算得到的角度值（弧度）
 * @note 处理编码器溢出，将编码器值转换为弧度
 */
extern gimbal_control_t *get_gimbal_control_point(void)
{
    return &mini_gimbal;
}

/**
 * @brief 获取 pitch 速度环滤波后的实际云台角速度
 * @return 云台 pitch 角速度（rad/s，丝杆运动学换算后）
 * @note 供调试通道读取，验证换算系数的台架测试用
 */
fp32 get_pitch_speed_filt(void)
{
    return Gimbal_Pitch_RotorRpm_To_JointRate(pitch_rpm_filt, pitch_scale_last);
}

/**
 * @brief 无力控制函数
 * @param yaw YAW轴角度增量输出
 * @param pitch PITCH轴角度增量输出
 * @param gimbal_control_set 云台控制结构体指针
 * @note 在无力模式下，输出为零
 */
static void Gimbal_Zero_Force_Control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
	if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
    {
        return;
    }
    *yaw = 0.0f;
    *pitch = 0.0f;
}

/**
 * @brief 相对角度控制函数
 * @param yaw YAW轴角度增量输出
 * @param pitch PITCH轴角度增量输出
 * @param gimbal_control_set 云台控制结构体指针
 * @note 根据遥控器通道和鼠标输入计算角度增量
 */
static void Gimbal_Relative_Angle_Control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
    if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
    {
        return;
    }

    static int16_t yaw_channel = 0, pitch_channel = 0;
    
    // 遥控器通道死区处理
    Remote_Deadband_Limit(gimbal_control_set->gimbal_dt7_remote_control->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
    Remote_Deadband_Limit(gimbal_control_set->gimbal_dt7_remote_control->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);
    
    // 计算角度增量：遥控器通道 + 鼠标输入
    *yaw = yaw_channel * YAW_RC_SEN - gimbal_control_set->gimbal_dt7_remote_control->mouse.x * YAW_MOUSE_SEN;
    *pitch = -pitch_channel * PITCH_RC_SEN + gimbal_control_set->gimbal_dt7_remote_control->mouse.y * PITCH_MOUSE_SEN;
}

/**
 * @brief 绝对角度控制函数
 * @param yaw YAW轴角度增量输出
 * @param pitch PITCH轴角度增量输出
 * @param gimbal_control_set 云台控制结构体指针
 * @note 根据遥控器通道和鼠标输入计算角度增量
 */
static void Gimbal_Absolute_Angle_Control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
    if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
    {
        return;
    }

    static int16_t yaw_channel = 0, pitch_channel = 0;
    
    // 遥控器通道死区处理
    Remote_Deadband_Limit(gimbal_control_set->gimbal_dt7_remote_control->rc.ch[YAW_CHANNEL], yaw_channel, RC_DEADBAND);
    Remote_Deadband_Limit(gimbal_control_set->gimbal_dt7_remote_control->rc.ch[PITCH_CHANNEL], pitch_channel, RC_DEADBAND);
    
    // 计算角度增量：遥控器通道 + 鼠标输入
    *yaw = yaw_channel * YAW_RC_SEN - gimbal_control_set->gimbal_dt7_remote_control->mouse.x * YAW_MOUSE_SEN;
    *pitch = -pitch_channel * -PITCH_RC_SEN + gimbal_control_set->gimbal_dt7_remote_control->mouse.y * PITCH_MOUSE_SEN;
}

/**
 * @brief PITCH 行程限位（作用在最终电流，对所有模式生效）
 * @param g 云台控制结构体指针
 * @note 三层保护：
 *       1) 软区按距离线性削减朝外电流；
 *       2) 用角速度预测 LOOKAHEAD 后的位置，提前切掉朝外电流；
 *       3) 到限位/冲出限位时，朝外电流归零；仍在朝外运动则反向刹车。
 *       角度空间用 u = current * PITCH_TRAVEL_DIR 表示，最后再换回电机电流。
 */
static void Gimbal_ApplyPitchTravelLimit(gimbal_control_t *g)
{
#if PITCH_TRAVEL_ENABLE
    fp32 measured;
    fp32 rate;
    fp32 predicted;
    fp32 u;
    fp32 scale;
    fp32 brake;
    fp32 hi;
    fp32 lo;
    fp32 soft;

    if (g == NULL)
    {
        return;
    }

    measured = g->pitch_gimbal_motor.absolute_angle;
    rate     = g->pitch_gimbal_motor.absolute_gyro;

    /* IMU 数据异常（NaN/跳变）时绝不允许继续给 pitch 电流 */
    if (!(measured > -1.5f && measured < 1.5f) ||
        !(rate > -20.0f && rate < 20.0f))
    {
        g->pitch_gimbal_motor.give_current = 0.0f;
        return;
    }

    hi   = (fp32)PITCH_TRAVEL_MAX_RAD;
    lo   = (fp32)PITCH_TRAVEL_MIN_RAD;
    soft = (fp32)PITCH_TRAVEL_SOFT_RAD;

    /* 自瞄专用硬锁：在真正限位前 0.5*MARGIN 就切掉 pitch 电流并锁存。
     * 这一层不依赖电流方向判断，即使 PITCH_TRAVEL_DIR 标反，也不会继续给电流。
     * 锁存后要回到限位内侧 MARGIN 才解除；最稳妥的恢复方式是切回普通模式，
     * 用摇杆把 pitch 拉回量程内，再重新进自瞄。 */
    if (g->gimbal_mode == GIMBAL_AUTO)
    {
        if ((measured >= hi - 0.5f * (fp32)PITCH_TRAVEL_MARGIN_RAD) ||
            (measured <= lo + 0.5f * (fp32)PITCH_TRAVEL_MARGIN_RAD))
        {
            pitch_auto_hard_stop = 1;
        }

        if (pitch_auto_hard_stop)
        {
            if ((measured < hi - (fp32)PITCH_TRAVEL_MARGIN_RAD) &&
                (measured > lo + (fp32)PITCH_TRAVEL_MARGIN_RAD))
            {
                pitch_auto_hard_stop = 0;
            }
            else
            {
                g->pitch_gimbal_motor.give_current = 0.0f;
                return;
            }
        }
    }
    else
    {
        pitch_auto_hard_stop = 0;
    }

    /* 角度空间的电流：>0 表示把 pitch 往大的方向推 */
    u = g->pitch_gimbal_motor.give_current * (fp32)PITCH_TRAVEL_DIR;
    if (!(u > -30000.0f && u < 30000.0f))       /* NaN / 异常值保护 */
    {
        u = 0.0f;
    }

    predicted = measured + rate * (fp32)PITCH_TRAVEL_LOOKAHEAD_S;

    /* 1) 软区：越靠近限位，朝外电流越小 */
    if (u > 0.0f && measured > hi - soft)
    {
        scale = (hi - measured) / soft;
        if (scale < 0.0f) scale = 0.0f;
        if (scale > 1.0f) scale = 1.0f;
        u *= scale;
    }
    else if (u < 0.0f && measured < lo + soft)
    {
        scale = (measured - lo) / soft;
        if (scale < 0.0f) scale = 0.0f;
        if (scale > 1.0f) scale = 1.0f;
        u *= scale;
    }

    /* 2) 预测刹车：按当前角速度，LOOKAHEAD 之后会冲出限位就先切掉朝外电流 */
    if ((u > 0.0f) &&
        ((measured >= hi - (fp32)PITCH_TRAVEL_MARGIN_RAD) || (predicted >= hi)))
    {
        u = 0.0f;
    }
    if ((u < 0.0f) &&
        ((measured <= lo + (fp32)PITCH_TRAVEL_MARGIN_RAD) || (predicted <= lo)))
    {
        u = 0.0f;
    }

    /* 2b) 预测虚拟墙：不是等撞到限位才刹车，而是按“预测会冲出去多少”提前给反向电流 */
    if (predicted > hi)
    {
        brake = -(fp32)PITCH_TRAVEL_WALL_KP * (predicted - hi)
                -(fp32)PITCH_TRAVEL_WALL_KD * rate;
        if (brake < -(fp32)PITCH_TRAVEL_BRAKE_CURRENT)
        {
            brake = -(fp32)PITCH_TRAVEL_BRAKE_CURRENT;
        }
        if (brake > 0.0f)
        {
            brake = 0.0f;
        }
        if (u > brake)
        {
            u = brake;
        }
    }
    else if (predicted < lo)
    {
        brake = (fp32)PITCH_TRAVEL_WALL_KP * (lo - predicted)
                -(fp32)PITCH_TRAVEL_WALL_KD * rate;
        if (brake > (fp32)PITCH_TRAVEL_BRAKE_CURRENT)
        {
            brake = (fp32)PITCH_TRAVEL_BRAKE_CURRENT;
        }
        if (brake < 0.0f)
        {
            brake = 0.0f;
        }
        if (u < brake)
        {
            u = brake;
        }
    }

    /* 3) 虚拟墙/反向刹车：已经在限位内侧裕量里，或者已经冲出限位 */
    if (measured > hi - (fp32)PITCH_TRAVEL_MARGIN_RAD)
    {
        brake = -(fp32)PITCH_TRAVEL_WALL_KP * (measured - (hi - (fp32)PITCH_TRAVEL_MARGIN_RAD))
                -(fp32)PITCH_TRAVEL_WALL_KD * rate;
        if (brake < -(fp32)PITCH_TRAVEL_BRAKE_CURRENT)
        {
            brake = -(fp32)PITCH_TRAVEL_BRAKE_CURRENT;
        }
        if (brake > 0.0f)
        {
            brake = 0.0f;
        }

        if ((measured >= hi) ||
            (rate > (fp32)PITCH_TRAVEL_RATE_EPS) ||
            (measured > hi - 0.5f * (fp32)PITCH_TRAVEL_MARGIN_RAD))
        {
            if (u > brake)
            {
                u = brake;
            }
        }
    }
    else if (measured < lo + (fp32)PITCH_TRAVEL_MARGIN_RAD)
    {
        brake = (fp32)PITCH_TRAVEL_WALL_KP * ((lo + (fp32)PITCH_TRAVEL_MARGIN_RAD) - measured)
                -(fp32)PITCH_TRAVEL_WALL_KD * rate;
        if (brake > (fp32)PITCH_TRAVEL_BRAKE_CURRENT)
        {
            brake = (fp32)PITCH_TRAVEL_BRAKE_CURRENT;
        }
        if (brake < 0.0f)
        {
            brake = 0.0f;
        }

        if ((measured <= lo) ||
            (rate < -(fp32)PITCH_TRAVEL_RATE_EPS) ||
            (measured < lo + 0.5f * (fp32)PITCH_TRAVEL_MARGIN_RAD))
        {
            if (u < brake)
            {
                u = brake;
            }
        }
    }

    /* 已经越过真实限位：只允许往回走；仍在朝外运动则满刹车 */
    if (measured >= hi)
    {
        if (u > 0.0f)
        {
            u = 0.0f;
        }
        if (rate > (fp32)PITCH_TRAVEL_RATE_EPS)
        {
            u = -(fp32)PITCH_TRAVEL_BRAKE_CURRENT;
        }
    }
    else if (measured <= lo)
    {
        if (u < 0.0f)
        {
            u = 0.0f;
        }
        if (rate < -(fp32)PITCH_TRAVEL_RATE_EPS)
        {
            u = (fp32)PITCH_TRAVEL_BRAKE_CURRENT;
        }
    }

    g->pitch_gimbal_motor.give_current = u * (fp32)PITCH_TRAVEL_DIR;

    /* 最后一道量程保护：任何路径都不允许 pitch 电流超过设定上限 */
    if (g->pitch_gimbal_motor.give_current > (fp32)PITCH_SCREW_SPEED_MAX_OUT)
    {
        g->pitch_gimbal_motor.give_current = (fp32)PITCH_SCREW_SPEED_MAX_OUT;
    }
    else if (g->pitch_gimbal_motor.give_current < -(fp32)PITCH_SCREW_SPEED_MAX_OUT)
    {
        g->pitch_gimbal_motor.give_current = -(fp32)PITCH_SCREW_SPEED_MAX_OUT;
    }
#endif
}

/**
 * @brief pitch 最终电流门控
 * @note 放在所有会改写电流的逻辑之后：无力模式、还没收到过电机反馈、
 *       反馈超时，最终电流一律为零，避免拿着旧数据或没有反馈时继续出力。
 */
static void Gimbal_ApplyPitchOutputGate(gimbal_control_t *g)
{
    if (g == NULL)
    {
        return;
    }

    if (g->gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        g->pitch_gimbal_motor.give_current = 0.0f;
        return;
    }

    if ((pitch_feedback_seen == 0U) ||
        ((uint32_t)(HAL_GetTick() - pitch_feedback_tick) > (uint32_t)PITCH_FEEDBACK_TIMEOUT_MS))
    {
        g->pitch_gimbal_motor.give_current = 0.0f;
    }
}

/**
 * @brief 自动控制函数
 * @param yaw YAW轴角度增量输出
 * @param pitch PITCH轴角度增量输出
 * @param gimbal_control_set 云台控制结构体指针
 * @note 从PC接收的目标信息中获取角度设定值
 */
static void Gimbal_Auto_Control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
{
#if AIM_TEST_LOCK_YAW
    /* DEBUG: lock yaw at the current angle, pitch-only test */
    *yaw = *(get_INS_angle_point() + INS_YAW_ADDRESS_OFFSET);
#else
    *yaw = gimbal_control_set->hero_pc->pc_yaw;
#endif
    *pitch = gimbal_control_set->hero_pc->pc_pitch;
}

/* ==================== YAW 轴角度限制（实现） ==================== */

/**
 * @brief 编码器值换算成关节角
 * @param ecd 原始编码器值
 * @return 关节角，弧度，范围 (-pi, pi]
 * @note 16 位编码器，行程内会跨过 0 点：先减零位，再把整圈映射到 -pi~pi。
 */
static fp32 Yaw_Joint_Angle(uint16_t ecd)
{
    fp32 angle;

    angle = (fp32)(((int32_t)ecd - (int32_t)YAW_ENCODER_ZERO_COUNT + 65536) % 65536) * ECD_TO_RAD;
    if (angle > PI)
    {
        angle -= 2.0f * PI;
    }
    return angle;
}

/**
 * @brief YAW 目标角度方向限制
 * @param g 云台控制结构体指针
 * @note 按实际关节角所在的区间决定目标角能往哪个方向走：
 *       a~b 只允许增大，b~c 双向，c~d 只允许减小。
 *       目标要往不允许的方向走时，直接把目标压到实际角度，这一拍就不出力。
 *       遥控器和自瞄共用这一层，因为两者最后都只改 absolute_angle_set。
 */
fp32 joint_angle;
static void Gimbal_Yaw_Limit_Setpoint(gimbal_control_t *g)
{
    
    fp32 delta;
    uint8_t allow_increase;
    uint8_t allow_decrease;

    if (g == NULL)
    {
        return;
    }

    joint_angle = Yaw_Joint_Angle(g->yaw_gimbal_motor.gimbal_motor_measure->ecd);

    allow_increase = (joint_angle >= (fp32)YAW_LIMIT_ANGLE_A) && (joint_angle <= (fp32)YAW_LIMIT_ANGLE_C);
    allow_decrease = (joint_angle >= (fp32)YAW_LIMIT_ANGLE_B) && (joint_angle <= (fp32)YAW_LIMIT_ANGLE_D);

    /* 目标相对实际的增量，换算成关节角方向 */
    delta = Gimbal_WrapPi(g->yaw_gimbal_motor.absolute_angle_set - g->yaw_gimbal_motor.absolute_angle)
          * (fp32)YAW_IMU_TO_JOINT_SIGN;

    if (((delta > 0.0f) && (allow_increase == 0U)) ||
        ((delta < 0.0f) && (allow_decrease == 0U)))
    {
        g->yaw_gimbal_motor.absolute_angle_set = g->yaw_gimbal_motor.absolute_angle;
    }
}
