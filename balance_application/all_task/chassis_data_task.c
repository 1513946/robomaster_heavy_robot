#include "chassis_data_task.h"
#include "../can/can_user.h"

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
}  //ң������������

static void mini_chassis_mode_set(gimbal_c_send_data_t *gimbal_send_data,gimbal_control_t *mini_gimbal);
static void send_remote_to_chassis(gimbal_control_t *mini_gimbal);
extern gimbal_control_t mini_gimbal;
void Chassis_Data_Task(void const * argument)
{
	vTaskDelay(CHASSIS_DATA_DELAY);
	while(1)
	{
		mini_chassis_mode_set(&gimbal_send_chassis_data,&mini_gimbal);
		CAN_gimbal_send_chassis(&gimbal_send_chassis_data);
		   const RC_ctrl_t *rc_data = get_dt7_remote_control_point();
	
		    if(rc_data != NULL)
        {
        	send_remote_to_chassis(&mini_gimbal);
        }
		vTaskDelay(1);
	}
	
}
static void send_remote_to_chassis(gimbal_control_t *mini_gimbal)
{
    static uint32_t last_send_time = 0;
    uint32_t current_time = HAL_GetTick();
    
   
    if (current_time - last_send_time < 10)
    {
        return;
    }
    
    if (mini_gimbal->gimbal_dt7_remote_control != NULL)
    {
        
        uint8_t left_switch = mini_gimbal->gimbal_dt7_remote_control->rc.s[1]; 
 
        
       
        CAN_send_remote_to_chassis(left_switch); 
    }
    
    last_send_time = current_time;
}

/**
 * @brief 根据遥控器和�?��输入设置云台发送给底盘的数�?
 *
 * - 对摇杆输入进行�?区�?理，并转�?��底盘的平移控制量
 * - 根据右拨杆选择�?��控制模式或遥控器控制模式
 * - 根据拨杆、按�?��摇杆设置底盘模式、跟随模式、超级电容模式等数据
 *
 * @param gimbal_send_data 云台发送给底盘的控制数�?
 * @param mini_gimbal      云台控制结构体，包含遥控器和�?��状�?
 */
static void mini_chassis_mode_set(gimbal_c_send_data_t *gimbal_send_data,gimbal_control_t *mini_gimbal)
{
	int16_t x_rc=0;
	int16_t y_rc=0;
	Remote_Deadband_Limit(mini_gimbal->gimbal_dt7_remote_control->rc.ch[X_rc_channel],x_rc,RC_DEADBAND);
	Remote_Deadband_Limit(mini_gimbal->gimbal_dt7_remote_control->rc.ch[Y_rc_channel],y_rc,RC_DEADBAND);
	
/* ===== ONE-KEY TURN-AROUND DISABLED: follow_mode forced to 0 =====
	gimbal_send_data->follow_mode=mini_gimbal->gimbal_angle_change.gimbal_change;
	gimbal_send_data->follow_mode_last=mini_gimbal->gimbal_angle_change.gimbal_change_last;
*/
	gimbal_send_data->follow_mode=0;
	gimbal_send_data->follow_mode_last=0;
	
	if(switch_is_up(mini_gimbal->gimbal_dt7_remote_control->rc.s[RIGHT])) //�������ģʽ
	{
		gimbal_send_data->chassis_mode=2;//��ȷ��
		gimbal_send_data->key_control=3;
		
		if(mini_gimbal->gimbal_dt7_remote_control->key.v&FORWARED)    //ǰ
		{
			gimbal_send_data->x_key_data=1;
		}
		else if(mini_gimbal->gimbal_dt7_remote_control->key.v&BACK)  //��
		{
			gimbal_send_data->x_key_data=2;
		}
		else
		{
			gimbal_send_data->x_key_data=0;
		}
		if(mini_gimbal->gimbal_dt7_remote_control->key.v&RGHTWARD)     //��
		{
			gimbal_send_data->y_key_data=1;
		}
		else if(mini_gimbal->gimbal_dt7_remote_control->key.v&LEFTWARD)//��
		{
			gimbal_send_data->y_key_data=2;
		}
		else
		{
			gimbal_send_data->y_key_data=0;
		}

		if(mini_gimbal->gimbal_dt7_remote_control->key.v&CAP_ON_KEY)
		{
			gimbal_send_data->cap_mode=1;
		}
		else
		{
			gimbal_send_data->cap_mode=0;
		}

/* ===== TOP-SPIN DISABLED: top_mode forced to 0 =====
		if(mini_gimbal->gimbal_dt7_remote_control->key.v&TOP_ON_KEY)
		{
			gimbal_send_data->top_mode=1;
		}
		else
		{
			gimbal_send_data->top_mode=0;
		}
*/
		gimbal_send_data->top_mode=0;
	}
	else //����
	{
		gimbal_send_data->chassis_mode=2;
		gimbal_send_data->key_control=0;
		gimbal_send_data->x_rc_data=x_rc;
	    gimbal_send_data->y_rc_data=y_rc;
		if(switch_is_mid(mini_gimbal->gimbal_dt7_remote_control->rc.s[RIGHT]))
		{
			// Scale the left stick after deadband in the right switch mid position.
			gimbal_send_data->x_rc_data /= 12;
			gimbal_send_data->y_rc_data /= 12;

			if(switch_is_up(mini_gimbal->gimbal_dt7_remote_control->rc.s[LEFT]))
			{
				// gimbal_send_data->chassis_mode=2;
			}
			else if (switch_is_mid(mini_gimbal->gimbal_dt7_remote_control->rc.s[LEFT]))
			{
				gimbal_send_data->chassis_mode=3;
			}
			else if(switch_is_down(mini_gimbal->gimbal_dt7_remote_control->rc.s[LEFT]))
			{
				// gimbal_send_data->chassis_mode=3;
			}
			
			if(mini_gimbal->gimbal_dt7_remote_control->rc.ch[4]>300)
			{
				gimbal_send_data->cap_mode=1;
			}
			else
			{
				gimbal_send_data->cap_mode=0;
			}
			
/* ===== TOP-SPIN DISABLED: top_mode forced to 0 =====
			if(mini_gimbal->gimbal_dt7_remote_control->rc.ch[4]<-300)
			{
				gimbal_send_data->top_mode=1;
			}
			else
			{
				gimbal_send_data->top_mode=0;
			}
*/
			gimbal_send_data->top_mode=0;
		}
		else if(switch_is_down(mini_gimbal->gimbal_dt7_remote_control->rc.s[RIGHT]))
		{
			//imbal_send_data->chassis_mode=1;
			if(switch_is_up(mini_gimbal->gimbal_dt7_remote_control->rc.s[LEFT]))
			{
				gimbal_send_data->chassis_mode=0;
			}
			else if (switch_is_mid(mini_gimbal->gimbal_dt7_remote_control->rc.s[LEFT]))
			{
				
			}
			else if(switch_is_down(mini_gimbal->gimbal_dt7_remote_control->rc.s[LEFT]))
			{
				gimbal_send_data->chassis_mode=3;
			}
			
		}
	}
	
}
/*
0 �� CHASSIS_ZERO_FORCE���������������ֵ���ָ�����㡣
1 �� CHASSIS_NO_MOVE�����̲��ƶ�ģʽ��ǰ�󡢺��ƺ�ת���ٶ�Ŀ�����㡣
2 �� CHASSIS_NO_FOLLOW_GIMBAL�����̲�������̨��
3 �� CHASSIS_FOLLOW_GIMBAL�����̸�����̨��
*/