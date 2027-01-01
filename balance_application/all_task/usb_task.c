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
extern USBD_HandleTypeDef hUsbDeviceFS;
extern gimbal_control_t mini_gimbal;   /* 定义在 shoot_task.c，仅用于读云台模式 */
autom_pc hero_pc={0};
volatile uint32_t vision_ping_pending_seq = 0;
volatile uint8_t vision_ping_pending_flag = 0;
volatile uint32_t vision_cmd_rx_cycles = 0;
volatile uint32_t vision_cmd_rx_count = 0;
volatile uint32_t vision_cmd_apply_delay_us = 0;
volatile uint32_t vision_cmd_apply_count = 0;
volatile uint8_t vision_cmd_apply_pending = 0;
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

/* 发送缓冲在 USB 完成前不能重写；未配置或忙时留到下一轮。 */
static uint8_t Usb_Tx_Ready(void)
{
	USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

	return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
		hcdc != NULL && hcdc->TxState == 0u;
}

/* 返回 1 表示本轮有待回 PING，暂停 IMU 上报以优先处理 ACK。 */
static uint8_t Usb_Send_Ping_Ack(void)
{
	static uint8_t usb_ack_tx_buf[16];
	uint8_t payload[VISION_PING_PAYLOAD_LEN];
	uint32_t seq;
	uint32_t frame_len;
	uint32_t primask;

	if (vision_ping_pending_flag == 0u)
	{
		return 0u;
	}

	/* 短临界区保护序号和清标志，防止接收新 PING 时误清其 pending。 */
	primask = __get_PRIMASK();
	__disable_irq();
	if (Usb_Tx_Ready())
	{
		seq = vision_ping_pending_seq;
		payload[0] = (uint8_t)seq;
		payload[1] = (uint8_t)(seq >> 8);
		payload[2] = (uint8_t)(seq >> 16);
		payload[3] = (uint8_t)(seq >> 24);
		frame_len = Usb_Build_Frame(usb_ack_tx_buf, VISION_CMD_PING_ACK,
			payload, (uint8_t)VISION_PING_PAYLOAD_LEN);
		if (CDC_Transmit_FS(usb_ack_tx_buf, (uint16_t)frame_len) == USBD_OK)
		{
			vision_ping_pending_flag = 0u;
		}
	}
	__set_PRIMASK(primask);

	return 1u;
}

/* 最多每 100ms 上报一次最新采样；忙时保留 pending，下轮重试。 */
static uint8_t Usb_Send_Latency_Diag(void)
{
	static uint8_t usb_diag_tx_buf[20];
	static TickType_t last_diag_tx = 0;
	uint8_t payload[VISION_LATENCY_DIAG_PAYLOAD_LEN];
	uint8_t i;
	uint32_t delay_us;
	uint32_t cmd_count;
	uint32_t frame_len;
	uint32_t primask;
	TickType_t now = xTaskGetTickCount();

	if (vision_cmd_apply_pending == 0u ||
		(TickType_t)(now - last_diag_tx) < pdMS_TO_TICKS(100))
	{
		return 0u;
	}

	/* 同时保护采样快照、发送缓冲和清 pending，避免任务切换或 USB 回调打断。 */
	primask = __get_PRIMASK();
	__disable_irq();
	if (Usb_Tx_Ready())
	{
		delay_us = vision_cmd_apply_delay_us;
		cmd_count = vision_cmd_apply_count;
		for (i = 0; i < 4u; ++i)
		{
			payload[i] = (uint8_t)(delay_us >> (8u * i));
			payload[4u + i] = (uint8_t)(cmd_count >> (8u * i));
		}
		frame_len = Usb_Build_Frame(usb_diag_tx_buf, VISION_CMD_LATENCY_DIAG,
			payload, (uint8_t)VISION_LATENCY_DIAG_PAYLOAD_LEN);
		if (CDC_Transmit_FS(usb_diag_tx_buf, (uint16_t)frame_len) == USBD_OK)
		{
			vision_cmd_apply_pending = 0u;
			last_diag_tx = xTaskGetTickCount();
		}
	}
	__set_PRIMASK(primask);

	return 1u;
}

void Usb_Task(void const * argument)
 {
	/* 在 USB 接收启动前打开周期计数，不重置可能已运行的 CYCCNT。 */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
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

		if (Usb_Send_Ping_Ack() == 0u && Usb_Send_Latency_Diag() == 0u)
		{
			Usb_Send_Data();
		}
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

	/* 先检查空闲，再写静态缓冲，避免覆盖尚在传输的上一帧。 */
	if (!Usb_Tx_Ready())
	{
		return;
	}
	frame_len = Usb_Build_Frame(usb_tx_buf, VISION_CMD_IMU_DATA, payload, (uint8_t)VISION_IMU_PAYLOAD_LEN);

	/* USBD_BUSY = 上一包未发完，本帧直接丢弃，下个周期（1ms）再发 */
	(void)CDC_Transmit_FS(usb_tx_buf, (uint16_t)frame_len);
}
