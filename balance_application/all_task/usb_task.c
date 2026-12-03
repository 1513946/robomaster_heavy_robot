#include "usb_task.h"
#include "cmsis_os.h"
#include "usbd_cdc_if.h"
#include "ins_task.h"
#include "gimbal_task.h"
#include "usb_device.h"
#include "can_user.h"
#include "vision_link.h"
#include <string.h>

extern gimbal_c_get_data_t gimbal_can_get;
extern gimbal_control_t mini_gimbal;   /* 定义在 shoot_task.c，仅用于读云台模式 */
autom_pc hero_pc={0};
static const fp32 *gimbal_INT_gyro_angle_point;
fp32 shoot_speed=10.40f;
static uint8_t usb_tx_buf[64];   /* 必须是静态缓冲：CDC 传输期间 USB 栈持有该指针 */
static void Usb_Send_Data(void);
uint8_t aim_auto=0;

#define RAD2DEG   57.29577951308232f

/* ================= USB CDC 上行组帧（视觉侧 usb_cdc_protocol.hpp） =================
 * [0xA5][cmd_id u16 LE][len u8][payload][crc8][0x5A]
 * crc8 = cmd_id 低字节 + 高字节 + len + payload 所有字节，累加取低 8 位
 */

static uint8_t Usb_Crc8_Sum(const uint8_t *p, uint32_t n)
{
	uint8_t sum = 0;

	while (n--)
	{
		sum += *p++;
	}
	return sum;
}

/* 返回帧总长度 = 6 + len（SOF + cmd_id(2) + len + payload + crc8 + EOF） */
static uint32_t Usb_Build_Frame(uint8_t *buf, uint16_t cmd_id, const uint8_t *payload, uint8_t len)
{
	buf[0] = VISION_USB_SOF;
	buf[1] = (uint8_t)(cmd_id & 0xFFu);
	buf[2] = (uint8_t)(cmd_id >> 8);
	buf[3] = len;
	memcpy(&buf[4], payload, len);
	buf[4 + len] = Usb_Crc8_Sum(&buf[1], 3u + (uint32_t)len);   /* cmd_id(2) + len(1) + payload */
	buf[5 + len] = VISION_USB_EOF;

	return 6u + (uint32_t)len;
}

void Usb_Task(void const * argument)
 {
	MX_USB_DEVICE_Init();  //usb初始化
	vTaskDelay(500);
	while(1)
	{
		hero_pc.pc_enable_flag--;
		if(hero_pc.pc_enable_flag<-20)
		{
			hero_pc.pc_enable_flag=-20;
		}
		if(hero_pc.pc_enable_flag<0)
		{
			hero_pc.pc_distance=-1;
			hero_pc.pc_fire_mode=0;
		}

		/* 视觉自瞄开关：DT7 右键 + 拨杆使云台进入 GIMBAL_AUTO 时置 1 */
		if(auto_mode_flag || mini_gimbal.gimbal_mode == GIMBAL_AUTO)
		{
			aim_auto = 1;
		}
		else
		{
			aim_auto = 0;
		}

		Usb_Send_Data();
		vTaskDelay(1);
	}
 }


  const autom_pc *get_crg_pc_point(void)
{
	return (&hero_pc);
 }

/**
 * @brief 发送 0x1021 姿态帧（17B payload）
 * @note  视觉侧要求：yaw/pitch/roll 单位度，yaw 顺时针为正，pitch 抬头为负。
 *        方向标定见 vision_link.h，实机发现反了只改那里的宏。
 */
static void Usb_Send_Data(void)
{
	uint8_t payload[VISION_IMU_PAYLOAD_LEN];
	uint32_t frame_len;
	fp32 yaw_deg;
	fp32 pitch_deg;
	fp32 roll_deg;

	/* TODO: 暂定 16 m/s，接入真实射速（裁判系统/弹速检测）后删除本行 */
	shoot_speed = 16.0f;

	/* INS_angle: [0]=yaw, [1]=pitch, [2]=roll, unit rad */
	gimbal_INT_gyro_angle_point = get_INS_angle_point();
	if (gimbal_INT_gyro_angle_point == NULL)
	{
		return;
	}

	yaw_deg   = VISION_YAW_SIGN   * gimbal_INT_gyro_angle_point[0] * RAD2DEG;
	pitch_deg = VISION_PITCH_SIGN * gimbal_INT_gyro_angle_point[1] * RAD2DEG;
	roll_deg  = gimbal_INT_gyro_angle_point[2] * RAD2DEG;

	memcpy(&payload[0],  &yaw_deg,     4);
	memcpy(&payload[4],  &pitch_deg,   4);
	memcpy(&payload[8],  &roll_deg,    4);
	memcpy(&payload[12], &shoot_speed, 4);
	payload[16] = (aim_auto != 0u) ? 1u : 0u;

	frame_len = Usb_Build_Frame(usb_tx_buf, VISION_CMD_IMU_DATA, payload, (uint8_t)VISION_IMU_PAYLOAD_LEN);

	/* USBD_BUSY = 上一包未发完，本帧直接丢弃，下个周期（1ms）再发 */
	(void)CDC_Transmit_FS(usb_tx_buf, (uint16_t)frame_len);
}
