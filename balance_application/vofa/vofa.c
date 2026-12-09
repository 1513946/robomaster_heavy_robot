#include "vofa.h"
#include "usart.h"
#include <string.h>

int debug_to_vofa(const fp32 *channels, uint8_t *tx_frame, size_t frame_size)
{
    static const uint8_t tail[] = {0x00, 0x00, 0x80, 0x7F};

    if (channels == NULL || tx_frame == NULL || frame_size <= sizeof(tail) ||
        frame_size > UINT16_MAX || frame_size % sizeof(*channels) != 0U)
    {
        return 0;
    }

    /* 上一帧尚未发送完时，让 DMA 继续读原缓冲区。 */
    if (huart1.gState != HAL_UART_STATE_READY)
    {
        return 0;
    }

    const size_t payload_size = frame_size - sizeof(tail);
    memcpy(tx_frame, channels, payload_size);
    memcpy(tx_frame + payload_size, tail, sizeof(tail));

    return HAL_UART_Transmit_DMA(&huart1, tx_frame, (uint16_t)frame_size) == HAL_OK;
}
