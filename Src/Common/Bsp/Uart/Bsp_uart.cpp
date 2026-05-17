#include "Bsp_uart.hpp"
#include <vector>
#include <cstdint>

static std::vector<std::pair<UART_HandleTypeDef *, Uart::callback> > cbTable;

struct RxDmaContext_s {
    UART_HandleTypeDef *huart = nullptr;
    uint8_t *buf = nullptr;
    uint32_t len = 0U;
    bool multiBuffer = false;
};

static std::vector<RxDmaContext_s> rxDmaTable;

static HAL_StatusTypeDef startMultiBufferReceive(UART_HandleTypeDef *_huart,
                                                 uint8_t *_dstAddress,
                                                 uint32_t _dataLength);

static RxDmaContext_s *findRxDmaContext(UART_HandleTypeDef *_huart)
{
    for (auto &context : rxDmaTable) {
        if (context.huart == _huart) {
            return &context;
        }
    }
    return nullptr;
}

static void rememberRxDmaContext(UART_HandleTypeDef *_huart, uint8_t *_buf,
                                 uint32_t _len, bool _multiBuffer)
{
    if (auto *context = findRxDmaContext(_huart); context != nullptr) {
        context->buf = _buf;
        context->len = _len;
        context->multiBuffer = _multiBuffer;
        return;
    }
    rxDmaTable.push_back({ .huart = _huart, .buf = _buf, .len = _len,
                           .multiBuffer = _multiBuffer });
}

static void restartRxDmaContext(UART_HandleTypeDef *_huart)
{
    auto *context = findRxDmaContext(_huart);
    if (context == nullptr) {
        return;
    }

    if (context->multiBuffer) {
        (void)startMultiBufferReceive(_huart, context->buf, context->len);
        return;
    }

    (void)HAL_UARTEx_ReceiveToIdle_DMA(_huart, context->buf, context->len);
    if (_huart != nullptr && _huart->hdmarx != nullptr) {
        __HAL_DMA_DISABLE_IT(_huart->hdmarx, DMA_IT_HT);
    }
}

static HAL_StatusTypeDef startMultiBufferReceive(UART_HandleTypeDef *_huart,
                                                 uint8_t *_dstAddress,
                                                 uint32_t _dataLength)
{
    if (_huart == nullptr || _dstAddress == nullptr || _huart->hdmarx == nullptr ||
        _dataLength < 2U || (_dataLength % 2U) != 0U) {
        return HAL_ERROR;
    }

    const uint32_t halfLength = _dataLength / 2U;
    _huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
    _huart->RxEventType = HAL_UART_RXEVENT_IDLE;
    _huart->RxXferSize = halfLength;
    _huart->pRxBuffPtr = _dstAddress;
    _huart->RxState = HAL_UART_STATE_BUSY_RX;
    SET_BIT(_huart->Instance->CR3, USART_CR3_DMAR);
    __HAL_UART_ENABLE_IT(_huart, UART_IT_IDLE);
    uint8_t *secondMemAddress = _dstAddress + halfLength;
    return HAL_DMAEx_MultiBufferStart(_huart->hdmarx,
                                      (uint32_t)&_huart->Instance->RDR,
                                      (uint32_t)_dstAddress,
                                      (uint32_t)secondMemAddress, halfLength);
}

Uart::Uart(UART_HandleTypeDef *_huart) : huart_(_huart)
{
    /* reserve 4 firstly */
    cbTable.reserve(4);
}

void Uart::registerCallback(callback _pCallback)
{
    for (const auto &pair : cbTable) {
        if (pair.first == huart_) {
            return;
        }
    }
    cbTable.emplace_back(huart_, _pCallback);
}

void Uart::unregisterCallback()
{
    for (auto it = cbTable.begin(); it != cbTable.end(); ++it) {
        if (it->first == huart_) {
            cbTable.erase(it);
            return;
        }
    }
}

HAL_StatusTypeDef Uart::recvDmaMultiBufInit(uint8_t *_dstAddress, uint32_t _dataLength)
{
    HAL_StatusTypeDef result = startMultiBufferReceive(huart_, _dstAddress, _dataLength);
    if (result == HAL_OK) {
        rememberRxDmaContext(huart_, _dstAddress, _dataLength, true);
    }

    return result;
}

HAL_StatusTypeDef Uart::recvDmaInit(uint8_t *_dstAddress, uint32_t _dataLength)
{
    HAL_StatusTypeDef result = HAL_OK;
    __HAL_UART_ENABLE_IT(huart_, UART_IT_IDLE);
    result = HAL_UARTEx_ReceiveToIdle_DMA(huart_, _dstAddress, _dataLength);
    __HAL_DMA_DISABLE_IT(huart_->hdmarx, DMA_IT_HT);
    if (result == HAL_OK) {
        rememberRxDmaContext(huart_, _dstAddress, _dataLength, false);
    }
    return result;
}

HAL_StatusTypeDef Uart::transmit(const uint8_t *_pData, uint16_t _size)
{
    return HAL_UART_Transmit(huart_, _pData, _size, 0);
}

HAL_StatusTypeDef Uart::transmitDma(const uint8_t *_pData, uint16_t _size)
{
    return HAL_UART_Transmit_DMA(huart_, _pData, _size);
}

HAL_StatusTypeDef Uart::receive(uint8_t *_pData, uint16_t _size) { return HAL_UART_Receive(huart_, _pData, _size, 0); }

HAL_StatusTypeDef Uart::receiveDma(uint8_t *_pData, uint16_t _size)
{
    HAL_StatusTypeDef result = HAL_UARTEx_ReceiveToIdle_DMA(huart_, _pData, _size);
    __HAL_DMA_DISABLE_IT(huart_->hdmarx, DMA_IT_HT);
    if (result == HAL_OK) {
        rememberRxDmaContext(huart_, _pData, _size, false);
    }
    return result;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *_huart, uint16_t _size)
{
    for (const auto &pair : cbTable) {
        if (pair.first == _huart) {
            pair.second(_huart, _size);
            break;
        }
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *_huart)
{
    const uint32_t error = HAL_UART_GetError(_huart);
    if ((error & (HAL_UART_ERROR_ORE | HAL_UART_ERROR_FE |
                  HAL_UART_ERROR_NE | HAL_UART_ERROR_PE)) != 0U) {
        if ((error & HAL_UART_ERROR_ORE) != 0U) {
            __HAL_UART_CLEAR_OREFLAG(_huart);
        }
        if ((error & HAL_UART_ERROR_FE) != 0U) {
            __HAL_UART_CLEAR_FEFLAG(_huart);
        }
        if ((error & HAL_UART_ERROR_NE) != 0U) {
            __HAL_UART_CLEAR_NEFLAG(_huart);
        }
        if ((error & HAL_UART_ERROR_PE) != 0U) {
            __HAL_UART_CLEAR_PEFLAG(_huart);
        }
        restartRxDmaContext(_huart);
        return;
    }
    //https://blog.csdn.net/Jonshen/article/details/144032215 (上电初始化出现帧错误（FE）)
}
