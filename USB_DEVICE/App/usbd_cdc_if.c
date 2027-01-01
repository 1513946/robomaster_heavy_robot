/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @version        : v1.0_Cube
  * @brief          : Usb device for Virtual Com Port.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc_if.h"

/* USER CODE BEGIN INCLUDE */
#include "usb_task.h"
#include "c_data_typedef.h"
#include "vision_link.h"
#include <string.h>
/* USER CODE END INCLUDE */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

extern autom_pc hero_pc;
/* USER CODE END PV */

/** @addtogroup STM32_USB_OTG_DEVICE_LIBRARY
  * @brief Usb device library.
  * @{
  */

/** @addtogroup USBD_CDC_IF
  * @{
  */

/** @defgroup USBD_CDC_IF_Private_TypesDefinitions USBD_CDC_IF_Private_TypesDefinitions
  * @brief Private types.
  * @{
  */

/* USER CODE BEGIN PRIVATE_TYPES */

/* USER CODE END PRIVATE_TYPES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Defines USBD_CDC_IF_Private_Defines
  * @brief Private defines.
  * @{
  */

/* USER CODE BEGIN PRIVATE_DEFINES */
/* USER CODE END PRIVATE_DEFINES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Macros USBD_CDC_IF_Private_Macros
  * @brief Private macros.
  * @{
  */

/* USER CODE BEGIN PRIVATE_MACRO */

/* USER CODE END PRIVATE_MACRO */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_Variables USBD_CDC_IF_Private_Variables
  * @brief Private variables.
  * @{
  */
/* Create buffer for reception and transmission           */
/* It's up to user to redefine and/or remove those define */
/** Received data over USB are stored in this buffer      */
uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];

/** Data to send over USB CDC are stored in this buffer   */
uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* USER CODE BEGIN PRIVATE_VARIABLES */
/* 视觉下行帧：[0xA5][len=27/4][控制载荷/seq][crc8][0x5A]，按字节接收 */
static uint8_t  pc_cmd_rx_buf[VISION_CMD_PAYLOAD_LEN];
static uint32_t pc_cmd_rx_len = 0;
static uint8_t  pc_cmd_rx_expected_len = 0;
static uint8_t  pc_cmd_rx_crc = 0;
static uint8_t  pc_cmd_rx_stage = 0;  /* 0=等SOF 1=等LEN 2=收payload 3=等CRC 4=等EOF */

/* 调试计数器：Keil Watch 里观察，确认 USB 下行链路是否工作 */
volatile uint32_t dbg_rx_calls   = 0; /* CDC_Receive_FS 被调用次数 */
volatile uint32_t dbg_rx_bytes   = 0; /* 累计收到字节数 */
volatile uint32_t dbg_pc_frames  = 0; /* 组满一帧并通过 CRC 的次数 */
volatile uint32_t dbg_pc_crc_err = 0; /* CRC 或帧尾错误次数 */
volatile uint32_t dbg_pc_len_err = 0; /* 长度字段错误次数 */
/* USER CODE END PRIVATE_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */

extern USBD_HandleTypeDef hUsbDeviceFS;

/* USER CODE BEGIN EXPORTED_VARIABLES */

/* USER CODE END EXPORTED_VARIABLES */

/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Private_FunctionPrototypes USBD_CDC_IF_Private_FunctionPrototypes
  * @brief Private functions declaration.
  * @{
  */

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t* pbuf, uint32_t *Len);
static int8_t CDC_TransmitCplt_FS(uint8_t *pbuf, uint32_t *Len, uint8_t epnum);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */
static void PC_Apply_Cmd_Frame(const uint8_t *buf);

/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

/**
  * @}
  */

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS,
  CDC_TransmitCplt_FS
};

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  Initializes the CDC media low layer over the FS USB IP
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Init_FS(void)
{
  /* USER CODE BEGIN 3 */
  /* Set Application Buffers */
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
  return (USBD_OK);
  /* USER CODE END 3 */
}

/**
  * @brief  DeInitializes the CDC media low layer
  * @retval USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_DeInit_FS(void)
{
  /* USER CODE BEGIN 4 */
  return (USBD_OK);
  /* USER CODE END 4 */
}

/**
  * @brief  Manage the CDC class requests
  * @param  cmd: Command code
  * @param  pbuf: Buffer containing command data (request parameters)
  * @param  length: Number of data to be sent (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  /* USER CODE BEGIN 5 */
  switch(cmd)
  {
    case CDC_SEND_ENCAPSULATED_COMMAND:

    break;

    case CDC_GET_ENCAPSULATED_RESPONSE:

    break;

    case CDC_SET_COMM_FEATURE:

    break;

    case CDC_GET_COMM_FEATURE:

    break;

    case CDC_CLEAR_COMM_FEATURE:

    break;

  /*******************************************************************************/
  /* Line Coding Structure                                                       */
  /*-----------------------------------------------------------------------------*/
  /* Offset | Field       | Size | Value  | Description                          */
  /* 0      | dwDTERate   |   4  | Number |Data terminal rate, in bits per second*/
  /* 4      | bCharFormat |   1  | Number | Stop bits                            */
  /*                                        0 - 1 Stop bit                       */
  /*                                        1 - 1.5 Stop bits                    */
  /*                                        2 - 2 Stop bits                      */
  /* 5      | bParityType |  1   | Number | Parity                               */
  /*                                        0 - None                             */
  /*                                        1 - Odd                              */
  /*                                        2 - Even                             */
  /*                                        3 - Mark                             */
  /*                                        4 - Space                            */
  /* 6      | bDataBits  |   1   | Number Data bits (5, 6, 7, 8 or 16).          */
  /*******************************************************************************/
    case CDC_SET_LINE_CODING:

    break;

    case CDC_GET_LINE_CODING:

    break;

    case CDC_SET_CONTROL_LINE_STATE:

    break;

    case CDC_SEND_BREAK:

    break;

  default:
    break;
  }

  return (USBD_OK);
  /* USER CODE END 5 */
}

/**
  * @brief  Data received over USB OUT endpoint are sent over CDC interface
  *         through this function.
  *
  *         @note
  *         This function will issue a NAK packet on any OUT packet received on
  *         USB endpoint until exiting this function. If you exit this function
  *         before transfer is complete on CDC interface (ie. using DMA controller)
  *         it will result in receiving more data while previous ones are still
  *         not sent.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  /* USER CODE BEGIN 6 */
	uint32_t i;
	uint32_t usb_len = *Len;

	dbg_rx_calls++;
	dbg_rx_bytes += usb_len;

	/* 控制帧和 PING 可分包或粘包；不依赖一次回调刚好收到一帧 */
	for (i = 0; i < usb_len; ++i)
	{
		uint8_t b = Buf[i];
		switch (pc_cmd_rx_stage)
		{
		case 0: /* 等帧头 */
			if (b == VISION_USB_SOF)
			{
				pc_cmd_rx_stage = 1;
			}
			break;
		case 1: /* 等长度：27B 控制帧或 4B PING */
			if (b == VISION_CMD_PAYLOAD_LEN || b == VISION_PING_PAYLOAD_LEN)
			{
				pc_cmd_rx_expected_len = b;
				pc_cmd_rx_len = 0;
				pc_cmd_rx_crc = b;
				pc_cmd_rx_stage = 2;
			}
			else if (b == VISION_USB_SOF)
			{
				/* 仍是帧头，保持当前状态 */
			}
			else
			{
				dbg_pc_len_err++;
				pc_cmd_rx_stage = 0;
			}
			break;
		case 2: /* 收 payload */
			pc_cmd_rx_buf[pc_cmd_rx_len++] = b;
			pc_cmd_rx_crc += b;
			if (pc_cmd_rx_len >= pc_cmd_rx_expected_len)
			{
				pc_cmd_rx_stage = 3;
			}
			break;
		case 3: /* 校验 CRC */
			if (b == pc_cmd_rx_crc)
			{
				pc_cmd_rx_stage = 4;
			}
			else
			{
				dbg_pc_crc_err++;
				pc_cmd_rx_stage = (b == VISION_USB_SOF) ? 1 : 0;
			}
			break;
		case 4: /* 等帧尾 */
			if (b == VISION_USB_EOF)
			{
				if (pc_cmd_rx_expected_len == VISION_CMD_PAYLOAD_LEN)
				{
					PC_Apply_Cmd_Frame(pc_cmd_rx_buf);
					dbg_pc_frames++;
				}
				else if (pc_cmd_rx_expected_len == VISION_PING_PAYLOAD_LEN)
				{
					/* 只发布待回复序号，不改控制状态，也不在接收回调里发送。 */
					vision_ping_pending_seq = (uint32_t)pc_cmd_rx_buf[0]
						| ((uint32_t)pc_cmd_rx_buf[1] << 8)
						| ((uint32_t)pc_cmd_rx_buf[2] << 16)
						| ((uint32_t)pc_cmd_rx_buf[3] << 24);
					vision_ping_pending_flag = 1u;
				}
				pc_cmd_rx_stage = 0;
			}
			else
			{
				dbg_pc_crc_err++;
				pc_cmd_rx_stage = (b == VISION_USB_SOF) ? 1 : 0;
			}
			break;
		default:
			pc_cmd_rx_stage = 0;
			break;
		}
	}

	USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
	USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return (USBD_OK);
  /* USER CODE END 6 */
}

/**
  * @brief  CDC_Transmit_FS
  *         Data to send over USB IN endpoint are sent over CDC interface
  *         through this function.
  *         @note
  *
  *
  * @param  Buf: Buffer of data to be sent
  * @param  Len: Number of data to be sent (in bytes)
  * @retval USBD_OK if all operations are OK else USBD_FAIL or USBD_BUSY
  */
uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 7 */
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
  if (hcdc->TxState != 0){
    return USBD_BUSY;
  }
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, Buf, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);
  /* USER CODE END 7 */
  return result;
}

/**
  * @brief  CDC_TransmitCplt_FS
  *         Data transmitted callback
  *
  *         @note
  *         This function is IN transfer complete callback used to inform user that
  *         the submitted Data is successfully sent over USB.
  *
  * @param  Buf: Buffer of data to be received
  * @param  Len: Number of data received (in bytes)
  * @retval Result of the operation: USBD_OK if all operations are OK else USBD_FAIL
  */
static int8_t CDC_TransmitCplt_FS(uint8_t *Buf, uint32_t *Len, uint8_t epnum)
{
  uint8_t result = USBD_OK;
  /* USER CODE BEGIN 13 */
  UNUSED(Buf);
  UNUSED(Len);
  UNUSED(epnum);
  /* USER CODE END 13 */
  return result;
}

/* USER CODE BEGIN PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
 * @brief 解析一帧视觉下行指令 payload（27B，与视觉 GimbalCommand 对齐）
 * @note  由 CDC_Receive_FS 完成帧头/长度/CRC/帧尾校验后调用，buf 指向 payload 首字节。
 *        字段范围/NaN 检查通过后才刷新 hero_pc 和通信超时标志。
 *        布局：[0]yaw [4]pitch [8]yaw_spd [12]pitch_spd [16]yaw_acc [20]pitch_acc
 *              [24]shoot [25]target_id [26]mode   （全部小端，角度 rad）
 */
static void PC_Apply_Cmd_Frame(const uint8_t *buf)
{
	float yaw;
	float pitch;
	float yaw_spd;
	float pitch_spd;
	float yaw_acc;
	float pitch_acc;
	uint8_t shoot;
	uint8_t target_id;
	uint8_t mode;

	memcpy(&yaw,       buf + 0,  4);
	memcpy(&pitch,     buf + 4,  4);
	memcpy(&yaw_spd,   buf + 8,  4);
	memcpy(&pitch_spd, buf + 12, 4);
	memcpy(&yaw_acc,   buf + 16, 4);
	memcpy(&pitch_acc, buf + 20, 4);
	shoot     = buf[24];
	target_id = buf[25];
	mode      = buf[26];

	/* NaN 会自然比较失败；pitch 仍按视觉协议的 ±1.6 rad 接收，
	 * 这个范围已经覆盖机械限位外的目标，不需要为了“接收所有目标”放到 ±3.2。
	 * 云台侧会把超机械限位的目标钳到限位内侧，而不是整帧丢弃。 */
	if (!(yaw > -3.2f && yaw < 3.2f))
	{
		return;
	}
	if (!(pitch > -1.6f && pitch < 1.6f))
	{
		return;
	}
	if (shoot > 3u || target_id > 9u || mode > 1u)
	{
		return;
	}

	/* 角度和速度/加速度必须用同一个方向符号，否则前馈会反着给 */
	hero_pc.pc_yaw       = VISION_CMD_YAW_SIGN * yaw;
	hero_pc.pc_pitch     = VISION_CMD_PITCH_SIGN * pitch;
	hero_pc.pc_yaw_vel   = VISION_CMD_YAW_SIGN * yaw_spd;
	hero_pc.pc_pitch_vel = VISION_CMD_PITCH_SIGN * pitch_spd;
	hero_pc.pc_yaw_acc   = VISION_CMD_YAW_SIGN * yaw_acc;
	hero_pc.pc_pitch_acc = VISION_CMD_PITCH_SIGN * pitch_acc;

	/* 映射到旧 fire_mode 语义：0 不接管；1 接管云台不开火；2 接管并允许开火 */
	hero_pc.pc_fire_mode = (mode == 0u) ? 0u : ((shoot != 0u) ? 2u : 1u);
	hero_pc.pc_enable_flag = 20;
	/* 仅记录已接受的控制帧；非法帧和 PING 不更新时间或计数。 */
	vision_cmd_rx_cycles = DWT->CYCCNT;
	vision_cmd_rx_count++;
}

/* USER CODE END PRIVATE_FUNCTIONS_IMPLEMENTATION */

/**
  * @}
  */

/**
  * @}
  */
