#include "shoot_task.h"
#include "stdlib.h"
#include "user_lib.h"


// 射击系统LQR控制器参数
fp32 shoot_lqr[5]= {0.0f,1500.0f,0.0f,1000.0f,0.0f};

// 静态函数声明
static void Shoot_Init(hero_shoot_t *shoot_init);                     // 射击系统初始化
static void Shoot_Mode_Set(hero_shoot_t *shoot_mode);                 // 射击模式设置
static void Shoot_Feedback_Updata(hero_shoot_t *shoot_feedback_updata); // 反馈数据更新
static void Shoot_Control_Set(hero_shoot_t *shoot_control_set);       // 控制量设置

static fp32 Motor_Ecd_To_Angle(uint16_t ecd,uint16_t ecd_zero_angle_set); // 电机编码值转角度
static void shoot_speed_set(hero_shoot_t *shoot_speed_set);            // 射击速度控制
static void shoot_power_set(hero_shoot_t *shoot_speed_set);            // 枪口热量控制
static void shoot_bullet_control(hero_shoot_t *shooot_bullet_control); // 射击频率控制
static void trigger_motor_turn_back(hero_shoot_t *shoot_block);        // 射击堵转控制

// 全局射击系统结构体
hero_shoot_t hero_shoot;
gimbal_control_t mini_gimbal;

int cnt_shoot = 0;
float tem_shoot_current=0.0f;
int feedforward_current=300;

/**
  * @brief 射击系统任务
  * @param argument: 任务参数
  */
void Shoot_Task(void const * argument)
{
    // 初始化射击系统
    Shoot_Init(&hero_shoot);
    vTaskDelay(SHOOT_INIT_TIM);
      Shoot_Feedback_Updata(&hero_shoot);
    while(1)
    {
        // 更新反馈数据
        Shoot_Feedback_Updata(&hero_shoot);
        // 设置射击模式
        Shoot_Mode_Set(&hero_shoot);
        // 设置控制量
        Shoot_Control_Set(&hero_shoot);
         
        // 注释掉的实际CAN通信代码
       
       CAN_cmd_shoot_two_fire(hero_shoot.shoot_motor_right.give_current,hero_shoot.shoot_motor_left.give_current);
       //tem_shoot_current = hero_shoot.trigger_motor.give_current=1000.0f;
       abs_limit(&hero_shoot.trigger_motor.give_current, 10000.0f);
	    CAN_cmd_trigger(hero_shoot.trigger_motor.give_current, mini_gimbal.yaw_gimbal_motor.gimbal_motor_measure->ecd);

        
       cnt_shoot++;
        vTaskDelay(SHOOT_LOOP_TIME);
    }
}

/**
  * @brief 射击系统初始化
  * @param shoot_init: 射击系统结构体指针
  */
static void Shoot_Init(hero_shoot_t *shoot_init)
{
    // 获取遥控器数据指针
    shoot_init->shoot_dt7_remote_control = get_dt7_remote_control_point();
    // 获取射击电机测量数据指针
    shoot_init->shoot_motor_right.shoot_motor_measure = get_motor_gimbal_fire_right_measure_point();
    shoot_init->shoot_motor_left.shoot_motor_measure = get_motor_gimbal_fire_left_measure_point();
    //shoot_init->shoot_motor_3.shoot_motor_measure = get_motor_gimbal_fire_down_measure_point();
    // 获取拨弹电机测量数据指针
    shoot_init->trigger_motor.trigger_motor_measure = get_motor_gimbal_trigger_measure_point();
    // 获取云台控制指针
    shoot_init->gimbal = get_gimbal_control_point();
    
    // 初始化状态
    shoot_init->shoot_mode = SHOOT_STOP;
    shoot_init->trigger_motor.trigger_mode = TRIGGER_STOP;
    shoot_init->trigger_motor.single_fire_flag = 0;
    shoot_init->fire_flag_change = 0;
    shoot_init->fire_flag_time = 0;
    
     // 拨弹盘速度PID初始化
    static const fp32 trigger_speed_pid[3] = {TRIGGER_SPEED_PID_KP, TRIGGER_SPEED_PID_KI, TRIGGER_SPEED_PID_KD};
    pid_init(&shoot_init->trigger_motor.speed_pid, PID_POSITION, trigger_speed_pid, 
             TRIGGER_SPEED_PID_MAX_OUT, TRIGGER_SPEED_PID_MAX_IOUT);
    
    // 拨弹盘LQR控制器初始化
    static fp32 triggle_speed_factor[4] = {TRIGGLE_SPEED_KP, TRIGGLE_SPEED_KI, TRIGGLE_SPEED_I_MAX, TRIGGLE_SPEED_OUT_MAX};
    static fp32 triggle_angle_factor[4] = {TRIGGLE_ANGLE_KP, TRIGGLE_ANGLE_KI, TRIGGLE_ANGLE_I_MAX, TRIGGLE_ANGLE_OUT_MAX};
    static fp32 triggle_current_factor[4] = {TRIGGLE_CURRENT_KP, TRIGGLE_CURRENT_KI, TRIGGLE_CURRENT_I_MAX, TRIGGLE_CURRENT_OUT_MAX};
    lqr_init(&shoot_init->trigger_motor.lqr, triggle_speed_factor, triggle_angle_factor, 
             triggle_current_factor, TRIGGLE_CURRENT_OUT_MAX);
    
    // 摩擦轮电机PID初始化
    static const fp32 fire1_speed_pid[3] = {FIRE1_SPEED_PID_KP, FIRE1_SPEED_PID_KI, FIRE1_SPEED_PID_KD};
    static const fp32 fire2_speed_pid[3] = {FIRE2_SPEED_PID_KP, FIRE2_SPEED_PID_KI, FIRE2_SPEED_PID_KD};
    //static const fp32 fire3_speed_pid[3] = {FIRE3_SPEED_PID_KP, FIRE3_SPEED_PID_KI, FIRE3_SPEED_PID_KD};
    
    pid_init_shoot(&shoot_init->shoot_motor_right.pid_shoot_speed, PID_DELTA, fire1_speed_pid, 
             FIRE_FIRE_PID_MAX_OUT, FIRE_FIRE_PID_MAX_POUT);
    pid_init_shoot(&shoot_init->shoot_motor_left.pid_shoot_speed, PID_DELTA, fire2_speed_pid, 
             FIRE_FIRE_PID_MAX_OUT, FIRE_FIRE_PID_MAX_POUT);
    // pid_init(&shoot_init->shoot_motor_3.pid_shoot_speed, PID_DELTA, fire3_speed_pid, 
    //          FIRE_FIRE_PID_MAX_OUT, FIRE_FIRE_PID_MAX_IOUT);
		
}

/**
  * @brief 射击模式设置
  * @param shoot_mode: 射击系统结构体指针
  */
static void Shoot_Mode_Set(hero_shoot_t *shoot_mode)
{
    const RC_ctrl_t *remote = shoot_mode->shoot_dt7_remote_control;
    const uint8_t left_switch = remote->rc.s[LEFT];
    const uint8_t right_switch = remote->rc.s[RIGHT];
    const uint8_t right_is_up = switch_is_up(right_switch);
    const uint8_t left_is_up = switch_is_up(left_switch);
    trigger_motor_t *trigger = &shoot_mode->trigger_motor;
    trigger_mode_e trigger_mode = TRIGGER_STOP;

    // 右下左上拨轮下拉单发，其余正向连发；右中左上退弹，右上保留比赛档。
    if (left_is_up && (switch_is_down(right_switch) || right_is_up))
    {
        trigger_mode = (switch_is_down(right_switch) && remote->rc.ch[4] < -300) ?
                       TRIGGER_SINGLE : TRIGGER_READY;
    }
    else if ((left_is_up && switch_is_mid(right_switch)) ||
             (right_is_up && switch_is_down(left_switch)))
    {
        trigger_mode = TRIGGER_REVERSE;
    }

    if (right_is_up)
    {
        // 按键触发射击模式切换（有防抖延时）
        if(remote->key.v & FIRE_ON &&
           shoot_mode->fire_flag_change == 0 &&
           shoot_mode->fire_flag_time >= 500)
        {
            shoot_mode->fire_flag_change = 1;
            shoot_mode->shoot_mode = SHOOT_START;  // 启动射击
            shoot_mode->fire_flag_time = 0;
        }
        else if(remote->key.v & FIRE_ON &&
                shoot_mode->fire_flag_change == 1 &&
                shoot_mode->fire_flag_time >= 500)
        {
            shoot_mode->fire_flag_change = 0;
            shoot_mode->fire_flag_time = 0;
            shoot_mode->shoot_mode = SHOOT_STOP;  // 停止射击
        }

        // 防抖计时器更新（防止溢出）
        if(shoot_mode->fire_flag_time < 1000)
        {
            shoot_mode->fire_flag_time++;
        }
        else
        {
            shoot_mode->fire_flag_time = 1000;
        }
    }
    else
    {
        // 手动档切换时从实际角度重新计步，清掉上一档的堵转计时。
        if (trigger_mode != trigger->trigger_mode)
        {
            trigger->trigger_motor_angle_set = trigger->add_angle;
            trigger->tigger_bolck.block_time = 0;
            trigger->tigger_bolck.reverse_time = 0;
            trigger->single_fire_flag = 0;
        }
        shoot_mode->shoot_mode = trigger_mode == TRIGGER_STOP ? SHOOT_STOP : SHOOT_START;
    }

    trigger->trigger_mode = shoot_mode->shoot_mode == SHOOT_START ? trigger_mode : TRIGGER_STOP;
}

/**
  * @brief 反馈数据更新
  * @param shoot_feedback_updata: 射击系统结构体指针
  */
static void Shoot_Feedback_Updata(hero_shoot_t *shoot_feedback_updata)
{
    // 拨弹电机反馈数据
    shoot_feedback_updata->trigger_motor.feedback_current = 
        shoot_feedback_updata->trigger_motor.trigger_motor_measure->given_current * MOTOR_A;
    shoot_feedback_updata->trigger_motor.feedback_speed = 
        shoot_feedback_updata->trigger_motor.trigger_motor_measure->speed_rpm * MOTOR_RPM_TO_SPEED;
    
    // 摩擦轮电机速度反馈
    shoot_feedback_updata->shoot_motor_right.feedback_speed = 
        shoot_feedback_updata->shoot_motor_right.shoot_motor_measure->speed_rpm;
    shoot_feedback_updata->shoot_motor_left.feedback_speed = 
        shoot_feedback_updata->shoot_motor_left.shoot_motor_measure->speed_rpm;
    // shoot_feedback_updata->shoot_motor_3.feedback_speed = 
    //     shoot_feedback_updata->shoot_motor_3.shoot_motor_measure->speed_rpm;
    
    // 鼠标按键状态
    shoot_feedback_updata->last_press_r = shoot_feedback_updata->last_press_l;
    shoot_feedback_updata->press_l = shoot_feedback_updata->shoot_dt7_remote_control->mouse.press_l;
    
    // 拨弹盘编码器数据处理
    float fix_dials_ecd = (float)shoot_feedback_updata->trigger_motor.trigger_motor_measure->ecd;
    float fix_last_dials_ecd = (float)shoot_feedback_updata->trigger_motor.trigger_motor_measure->last_ecd;
    shoot_feedback_updata->trigger_motor.dials_ecd_count = fix_dials_ecd - fix_last_dials_ecd;
    
    // 编码器溢出处理：C620反馈的是转子机械角，范围0~8191
    if(shoot_feedback_updata->trigger_motor.dials_ecd_count > (0.5f * TRIGGER_ENCODER_COUNTS_PER_REV))
    {
        shoot_feedback_updata->trigger_motor.dials_ecd_count -= TRIGGER_ENCODER_COUNTS_PER_REV;
    }
    else if(shoot_feedback_updata->trigger_motor.dials_ecd_count < (-0.5f * TRIGGER_ENCODER_COUNTS_PER_REV))
    {
        shoot_feedback_updata->trigger_motor.dials_ecd_count += TRIGGER_ENCODER_COUNTS_PER_REV;
    }
    
    // 编码器计数 -> 转子圈数 -> 转子角度 -> P19输出角 -> 拨盘角度
    shoot_feedback_updata->trigger_motor.add_angle +=
        (shoot_feedback_updata->trigger_motor.dials_ecd_count /
         TRIGGER_ENCODER_COUNTS_PER_REV) * TRIGGER_DEGREES_PER_REV /
        (TRIGGER_P19_REDUCTION_RATIO * TRIGGER_DIAL_REDUCTION_RATIO);
}

/**
  * @brief 控制量设置
  * @param shoot_control_set: 射击系统结构体指针
  */
static void Shoot_Control_Set(hero_shoot_t *shoot_control_set)
{
    // 射击停止模式
    if(shoot_control_set->shoot_mode == SHOOT_STOP)
    {
        // 摩擦轮速度设为0
        shoot_control_set->shoot_motor_right.speed_set = 0;
        shoot_control_set->shoot_motor_left.speed_set = 0;
        // shoot_control_set->shoot_motor_3.speed_set = 0;
        
        // 拨弹电机速度控制
        shoot_control_set->trigger_motor.give_current = 
            pid_calc(&shoot_control_set->trigger_motor.speed_pid, 
                    shoot_control_set->trigger_motor.feedback_speed,
                    shoot_control_set->trigger_motor.trigger_motor_speed_set);
    }
    else  // 射击启动模式
    {
        // 执行射击控制逻辑
        shoot_power_set(shoot_control_set);         // 热量控制
        shoot_speed_set(shoot_control_set);         // 速度控制
        shoot_bullet_control(shoot_control_set);    // 射击频率控制
        trigger_motor_turn_back(shoot_control_set); // 堵转控制
        
        // LQR控制器计算拨弹电机电流
        fp32 feed_back_triiger[3] = {
            shoot_control_set->trigger_motor.add_angle,
            shoot_control_set->trigger_motor.feedback_speed,
            shoot_control_set->trigger_motor.feedback_current
        };
        fp32 set_trigger[3] = {
            shoot_control_set->trigger_motor.trigger_motor_angle_set,
            0,
            0
        };
        shoot_control_set->trigger_motor.give_current = 
            lqr_cal(&shoot_control_set->trigger_motor.lqr, feed_back_triiger, set_trigger);
    }
    
    shoot_motor_t *right_motor = &shoot_control_set->shoot_motor_right;
    shoot_motor_t *left_motor = &shoot_control_set->shoot_motor_left;

    // 目标转速为 0 时直接清零电流，同时清除增量 PID 的历史输出。
    if (right_motor->speed_set == 0.0f)
    {
        right_motor->give_current = 0.0f;
        pid_clear(&right_motor->pid_shoot_speed);
    }
    else
    {
        right_motor->give_current = pid_calc(&right_motor->pid_shoot_speed,
                                             right_motor->feedback_speed,
                                             right_motor->speed_set) + feedforward_current;
    }

    if (left_motor->speed_set == 0.0f)
    {
        left_motor->give_current = 0.0f;
        pid_clear(&left_motor->pid_shoot_speed);
    }
    else
    {
        left_motor->give_current = pid_calc(&left_motor->pid_shoot_speed,
                                            left_motor->feedback_speed,
                                            left_motor->speed_set) - feedforward_current;
    }
    // shoot_control_set->shoot_motor_3.give_current = 
    //     pid_calc(&shoot_control_set->shoot_motor_3.pid_shoot_speed,
    //             shoot_control_set->shoot_motor_3.feedback_speed,
    //             shoot_control_set->shoot_motor_3.speed_set);
}

/**
  * @brief 电机编码值转换为角度
  * @param ecd: 当前编码值
  * @param ecd_zero_angle_set: 零点编码值
  * @return 计算得到的角度值
  */
static fp32 Motor_Ecd_To_Angle(uint16_t ecd, uint16_t ecd_zero_angle_set)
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
    
    return relative_ecd * MOTOR_ECD_TO_RAD;
}

/**
  * @brief 射击速度设置
  * @param shoot_speed_set: 射击系统结构体指针
  */
static void shoot_speed_set(hero_shoot_t *shoot_speed_set)
{
    if (shoot_speed_set->trigger_motor.trigger_mode == TRIGGER_READY ||
        shoot_speed_set->trigger_motor.trigger_mode == TRIGGER_SINGLE)
    {
        shoot_speed_set->shoot_motor_right.speed_set = -6000;  // 右摩擦轮   负值顺时针
        shoot_speed_set->shoot_motor_left.speed_set = 6000;   // 左摩擦轮   正值逆时针
        // shoot_speed_set->shoot_motor_3.speed_set = 4100;   // 下摩擦轮
    }
    else
    {
        shoot_speed_set->shoot_motor_right.speed_set = 0;
        shoot_speed_set->shoot_motor_left.speed_set = 0;
        // shoot_speed_set->shoot_motor_3.speed_set = 0;
    }
}

/**
  * @brief 射击热量控制
  * @param shoot_speed_set: 射击系统结构体指针
  */
static void shoot_power_set(hero_shoot_t *shoot_speed_set)
{
    // 热量限制标志位（此处暂时设为1，实际应有热量计算逻辑）
    shoot_speed_set->trigger_motor.fire_power_flag = 1;

    // 打弹和退弹使用原来的拨弹间隔。
    shoot_speed_set->trigger_motor.shoot_ban_hz =
        shoot_speed_set->trigger_motor.trigger_mode == TRIGGER_READY ? 300 : 1000;
}

  float need_angle = 40.0f;  // 9孔理论步距：360度/9
/**
  * @brief 射击频率控制
  * @param shooot_bullet_control: 射击系统结构体指针
  */
static void shoot_bullet_control(hero_shoot_t *shooot_bullet_control)
{
    trigger_motor_t *trigger = &shooot_bullet_control->trigger_motor;

    // 单发档每次进入只补一个拨弹角度，换档后重新允许单发。
    if (trigger->trigger_mode == TRIGGER_SINGLE)
    {
        if (trigger->single_fire_flag == 0 && trigger->fire_power_flag == 1)
        {
            trigger->single_fire_flag = 1;
            trigger->trigger_motor_angle_set += need_angle;
        }
        return;
    }

    // 鼠标左键、拨轮或自瞄发出拨弹请求。
    if ((shooot_bullet_control->press_l == 1 ||
         shooot_bullet_control->shoot_dt7_remote_control->rc.ch[4] >= 300 ||
         (shooot_bullet_control->gimbal->hero_pc->pc_fire_mode == 2 &&
          shooot_bullet_control->gimbal->gimbal_mode == GIMBAL_AUTO)) &&
        trigger->shoot_ban_time_hz == 0 && trigger->fire_power_flag == 1)
    {
        trigger->shoot_ban_time_hz = 1;
        trigger->fire_ban_hz = 1;
    }

    if (trigger->shoot_ban_time_hz != 0)
    {
        trigger->shoot_ban_time_hz++;
        if (trigger->shoot_ban_time_hz > trigger->shoot_ban_hz)
        {
            trigger->shoot_ban_time_hz = 0;
        }
    }

    if (trigger->fire_ban_hz == 1)
    {
        if (trigger->trigger_mode == TRIGGER_READY)
        {
            trigger->trigger_motor_angle_set += need_angle;
        }
        else if (trigger->trigger_mode == TRIGGER_REVERSE)
        {
            trigger->trigger_motor_angle_set -= need_angle;
        }
        trigger->fire_ban_hz = 0;
    }
}

// 调试用计数器
int num = 0;
float block_need_angle=30;

/**
  * @brief 拨弹电机堵转控制
  * @param shoot_block: 射击系统结构体指针
  */
static void trigger_motor_turn_back(hero_shoot_t *shoot_block)
{
    // 未达到堵转时间，正常旋转
    if(shoot_block->trigger_motor.tigger_bolck.block_time < BLOCK_TIME)
    {
        shoot_block->trigger_motor.trigger_motor_angle_set = 
            shoot_block->trigger_motor.trigger_motor_angle_set;
    }
    // 堵转后反转阶段
    else if(shoot_block->trigger_motor.tigger_bolck.reverse_time <= BLOCK_REVERSE_TIME)
    {
        if(shoot_block->trigger_motor.tigger_bolck.reverse_time == 1)
        {  
            if (shoot_block->trigger_motor.trigger_mode == TRIGGER_READY ||
                shoot_block->trigger_motor.trigger_mode == TRIGGER_SINGLE)
            // 设置反转角度
           { shoot_block->trigger_motor.trigger_motor_angle_set = 
                shoot_block->trigger_motor.add_angle + block_need_angle;}
					 else
					 {
						 
						 shoot_block->trigger_motor.trigger_motor_angle_set = 
                shoot_block->trigger_motor.add_angle -block_need_angle;
					 }
        }
    }
    
    // 堵转检测条件：电流过大且角度误差较大
    if(__fabs(shoot_block->trigger_motor.feedback_current) > BLOCK_CURRENT && 
       __fabs(shoot_block->trigger_motor.trigger_motor_angle_set - 
              shoot_block->trigger_motor.add_angle) > 5 && 
       shoot_block->trigger_motor.tigger_bolck.block_time < BLOCK_TIME)
    {
        // 堵转计时
        shoot_block->trigger_motor.tigger_bolck.block_time++;
        shoot_block->trigger_motor.tigger_bolck.reverse_time = 0;
    }
    // 堵转计时达到阈值，开始反转计时
    else if(shoot_block->trigger_motor.tigger_bolck.block_time == BLOCK_TIME && 
            shoot_block->trigger_motor.tigger_bolck.reverse_time < BLOCK_REVERSE_TIME)
    {
        shoot_block->trigger_motor.tigger_bolck.reverse_time++;
    }
    else  // 无堵转情况
    {
        shoot_block->trigger_motor.tigger_bolck.block_time = 0;
    }
}



