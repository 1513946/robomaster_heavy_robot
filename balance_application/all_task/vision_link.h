#ifndef VISION_LINK_H
#define VISION_LINK_H

/* ================= 视觉 USB CDC 链路配置 =================
 * 与视觉侧 timedserial/UsbCdc/usb_cdc_protocol.hpp 对齐：
 *   上行：[0xA5][cmd_id u16 LE][len u8][payload][crc8][0x5A]
 *         crc8 = cmd_id(2) + len + payload 所有字节累加
 *   下行控制：[0xA5][len=27][payload 27B][crc8][0x5A] = 31B
 *   下行 PING：[0xA5][len=4][seq u32 LE][crc8][0x5A] = 8B
 *         crc8 = len + payload 所有字节累加
 *
 * ---- pitch 方向标定（第一次上电必做）----
 * 把枪管抬头，观察 INS_angle[1]（Vofa 或调试器）：
 *   角度变小 -> 标准 DJI 约定（抬头为负），保持默认值，不用改；
 *   角度变大 -> 本板 INS 抬头为正，把下面两个宏同时取反：
 *       VISION_PITCH_SIGN      -> -1.0f
 *       VISION_CMD_PITCH_SIGN  -> +1.0f
 * 两个宏必须始终互为相反数，否则上行姿态和下行指令必有一个是反的。
 *
 * ---- yaw 方向标定 ----
 * 自瞄时若目标在左、云台往右转（左右反），把两个 YAW 宏同时取反。
 */

/* 上行：INS -> 视觉（视觉要求：度，yaw 顺时针为正，pitch 抬头为负） */
#define VISION_YAW_SIGN          (+1.0f)
#define VISION_PITCH_SIGN        (-1.0f)

/* 下行：视觉 -> INS（视觉下发：rad，yaw 顺时针为正，pitch 抬头为正） */
#define VISION_CMD_YAW_SIGN      (+1.0f)
#define VISION_CMD_PITCH_SIGN    (+1.0f)

/* 协议常量 */
#define VISION_USB_SOF           0xA5u
#define VISION_USB_EOF           0x5Au
#define VISION_CMD_IMU_DATA      0x1021u
#define VISION_CMD_ROBOT_DATA    0x1022u
#define VISION_CMD_PING_ACK      0x1023u
#define VISION_CMD_LATENCY_DIAG  0x1024u
#define VISION_IMU_PAYLOAD_LEN   17u
#define VISION_CMD_PAYLOAD_LEN   27u
#define VISION_PING_PAYLOAD_LEN  4u
#define VISION_LATENCY_DIAG_PAYLOAD_LEN 8u
#define VISION_CMD_FRAME_LEN     31u   /* SOF + len + payload(27) + crc8 + EOF */

#endif /* VISION_LINK_H */
