#include "ET08A.hpp"
#include <cstring>

ET08A::ET08A(UART_HandleTypeDef *_huart, EventGroupHandle_t &_event, uint32_t _eventBit)
        : RemoteControl(_huart, 3 * FRAME_LENGTH, _event)
{
    // Should be executed after MX_USARTx_UART_Init()
    uart_.recvDmaMultiBufInit(buf_ + FRAME_LENGTH, 2 * FRAME_LENGTH);
    uart_.registerCallback([this, _eventBit](UART_HandleTypeDef *_huart, uint16_t _dataLength) {
        callBackFromISR(_huart, _dataLength, _eventBit);
    });

    rxLostCnt_ = RX_LOST_MAX;
}

ET08A::~ET08A()
{
    Dma::instance().ram_free(buf_);
    uart_.unregisterCallback();
}

void ET08A::callBackFromISR(UART_HandleTypeDef *_huart, uint16_t _pos, uint32_t _eventBit)
{
    // NOLINTBEGIN(readability-redundant-casting)
    auto *dmaStream = (DMA_Stream_TypeDef *)_huart->hdmarx->Instance;
    if (_pos != FRAME_LENGTH) {
        __HAL_DMA_DISABLE(_huart->hdmarx);
        __HAL_DMA_SET_COUNTER(_huart->hdmarx, FRAME_LENGTH);
        __HAL_DMA_ENABLE(_huart->hdmarx);
        return;
    }

    uint8_t *dmaBuf = buf_ + FRAME_LENGTH;
    const bool dmaWritingM1 = (dmaStream->CR & DMA_SxCR_CT) != RESET;
    const uint8_t *completedBuf = dmaWritingM1 ? dmaBuf : (dmaBuf + FRAME_LENGTH);
    std::memcpy(buf_, completedBuf, FRAME_LENGTH);
    if (buf_[0] == 0x0f) {
        xEventGroupSetBitsFromISR(event_, _eventBit, nullptr);
    }
    // NOLINTEND(readability-redundant-casting)
}

void ET08A::parse()
{
    sbus_.ch[0] = ((buf_[2] << 8) + (buf_[1])) & 0x07ff;
    sbus_.ch[1] = ((buf_[3] << 5) + (buf_[2] >> 3)) & 0x07ff;
    sbus_.ch[2] = ((buf_[5] << 10) + (buf_[4] << 2) + (buf_[3] >> 6)) & 0x07ff;
    sbus_.ch[3] = ((buf_[6] << 7) + (buf_[5] >> 1)) & 0x07ff;
    sbus_.ch[4] = ((buf_[7] << 4) + (buf_[6] >> 4)) & 0x07ff;
    sbus_.ch[5] = ((buf_[9] << 9) + (buf_[8] << 1) + (buf_[7] >> 7)) & 0x07ff;
    sbus_.ch[6] = ((buf_[10] << 6) + (buf_[9] >> 2)) & 0x07ff;
    sbus_.ch[7] = ((buf_[11] << 3) + (buf_[10] >> 5)) & 0x07ff;

    data_.ch0 = (int16_t)(sbus_.ch[0] - CH_VALUE_OFFSET);
    data_.ch1 = (int16_t)(-sbus_.ch[1] + CH_VALUE_OFFSET);
    data_.ch2 = (int16_t)(sbus_.ch[3] - CH_VALUE_OFFSET);
    data_.ch3 = (int16_t)(sbus_.ch[2] - CH_VALUE_OFFSET);

    data_.switchLeft = static_cast<Sw_e>(sbus_.ch[4]);
    data_.switchRight = static_cast<Sw_e>(sbus_.ch[5]);

    data_.ld = sbus_.ch[6];
    data_.rd = sbus_.ch[7];

    rxLostCnt_ = 0;
}

bool ET08A::isOnline()
{
    if (rxLostCnt_ < RX_LOST_MAX) {
        rxLostCnt_.fetch_add(1, std::memory_order_relaxed);
        return true;
    } else
        return false;
}

void *ET08A::getData() { return &data_; }
