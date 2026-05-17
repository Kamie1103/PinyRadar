
#include "Crc.hpp"
#include "Referee.hpp"
#include <algorithm>
#include <cstring>

namespace REFEREE {

namespace DebugData {
Uart10Debug_s uart10{};
} // namespace DebugData

namespace {

void copyDebugBytes(std::array<uint8_t, UART10_DEBUG_BYTES> &_dst,
                    uint16_t &_copiedLen, const uint8_t *_src,
                    uint16_t _len)
{
    std::fill(_dst.begin(), _dst.end(), 0U);
    _copiedLen = static_cast<uint16_t>(
            std::min<size_t>(_len, _dst.size()));
    if (_src != nullptr && _copiedLen > 0U) {
        std::memcpy(_dst.data(), _src, _copiedLen);
    }
}

void recordUart10TxAttempt(uint16_t _cmdId, uint16_t _dataLen, bool _raw)
{
    auto &debug = DebugData::uart10;
    ++debug.txAttemptCount;
    debug.lastTxTick = xTaskGetTickCount();
    debug.lastTxCmdId = _cmdId;
    debug.lastTxDataLen = _dataLen;
    debug.lastTxWasRawFrame = _raw;
    debug.lastTxHalStatus = 0;
}

void recordUart10TxFrame(const uint8_t *_frame, uint16_t _len)
{
    auto &debug = DebugData::uart10;
    debug.lastTxLen = _len;
    if (_frame != nullptr && _len >= sizeof(FrameHeader_s)) {
        const auto *header = reinterpret_cast<const FrameHeader_s *>(_frame);
        debug.lastTxDataLen = header->dataLen;
        debug.lastTxSeq = header->seq;
    }
    if (_frame != nullptr &&
        _len >= static_cast<uint16_t>(sizeof(FrameHeader_s) + LEN_CMDID)) {
        debug.lastTxCmdId = rawFrameCmdId(_frame, _len);
    }
    copyDebugBytes(debug.lastTxFrame, debug.lastTxCopiedLen, _frame, _len);
}

void recordUart10RxDmaBytes(const uint8_t *_buf, uint16_t _len)
{
    auto &debug = DebugData::uart10;
    ++debug.rxSnapshotCount;
    debug.lastRxTick = xTaskGetTickCountFromISR();
    debug.lastRxDmaLen = _len;
    copyDebugBytes(debug.lastRxDmaBytes, debug.lastRxDmaCopiedLen, _buf,
                   _len);
}

void recordUart10RxFrame(const uint8_t *_frame, uint16_t _len,
                         uint16_t _dataLen, uint16_t _cmdId, bool _knownCmd,
                         bool _crc8Ok, bool _crc16Ok)
{
    auto &debug = DebugData::uart10;
    debug.lastRxTick = xTaskGetTickCount();
    debug.lastRxLen = _len;
    debug.lastRxDataLen = _dataLen;
    debug.lastRxCmdId = _cmdId;
    debug.lastRxKnownCmd = _knownCmd;
    debug.lastRxCrc8Ok = _crc8Ok;
    debug.lastRxCrc16Ok = _crc16Ok;
    if (_frame != nullptr && _len >= sizeof(FrameHeader_s)) {
        const auto *header = reinterpret_cast<const FrameHeader_s *>(_frame);
        debug.lastRxSeq = header->seq;
    }
    copyDebugBytes(debug.lastRxFrame, debug.lastRxCopiedLen, _frame, _len);
}

} // namespace

uint16_t rawFrameDataLen(const uint8_t *_frame, uint16_t _len)
{
    if (_frame == nullptr || _len < sizeof(FrameHeader_s)) {
        return 0U;
    }

    uint16_t dataLen = 0U;
    std::memcpy(&dataLen, &_frame[1], sizeof(dataLen));
    return dataLen;
}

uint16_t rawFrameCmdId(const uint8_t *_frame, uint16_t _len)
{
    if (_frame == nullptr ||
        _len < static_cast<uint16_t>(sizeof(FrameHeader_s) + LEN_CMDID)) {
        return 0U;
    }

    uint16_t cmdId = 0U;
    std::memcpy(&cmdId, &_frame[sizeof(FrameHeader_s)], sizeof(cmdId));
    return cmdId;
}

bool validateRawFrame(const uint8_t *_frame, uint16_t _len)
{
    if (_frame == nullptr || _len < refereeFrameLen(0U) ||
        _len > REFEREE_MAX_RAW_TX_FRAME_LEN || _frame[0] != SOF) {
        return false;
    }

    const uint16_t dataLen = rawFrameDataLen(_frame, _len);
    if (refereeFrameLen(dataLen) != _len) {
        return false;
    }

    return Verify_CRC8_Check_Sum(_frame, sizeof(FrameHeader_s)) != 0U &&
           Verify_CRC16_Check_Sum(_frame, _len) != 0U;
}

Referee::Referee(UART_HandleTypeDef *_huart, const EventGroupHandle_t &_event, uint32_t _eventBit)
        : receiver(_huart, _event, _eventBit), transmitter(_huart)
{
}

Receiver::Receiver(UART_HandleTypeDef *_huart, const EventGroupHandle_t &_event, uint32_t _eventBit)
        : uart_(_huart), rxBuffer_((uint8_t *)Dma::instance().ram_alloc(REFEREE_RX_BUFFER_LEN))
{
    // Should be executed after MX_USARTx_UART_Init()
    uart_.recvDmaInit(rxBuffer_, REFEREE_RX_BUFFER_LEN);
    uart_.registerCallback([this, _event, _eventBit](UART_HandleTypeDef *_huart, uint16_t _size) {
        this->uartIdleCallback(_huart, _size, _event, _eventBit);
    });
}

Receiver::~Receiver()
{
    Dma::instance().ram_free(rxBuffer_);
    uart_.unregisterCallback();
}

void Receiver::uartIdleCallback(UART_HandleTypeDef *_huart, uint16_t _size, const EventGroupHandle_t &_event,
                                uint32_t _eventBit)
{
    if (_huart->Instance != uart_.huart_->Instance)
        return;

    ++DebugData::uart10.rxEventCount;
    DebugData::uart10.lastRxEventLen = _size;
    enqueueRxSnapshotFromIsr(_size);
    const HAL_StatusTypeDef status =
            uart_.receiveDma(rxBuffer_, REFEREE_RX_BUFFER_LEN);
    DebugData::uart10.lastRxRestartHalStatus = static_cast<int32_t>(status);
    if (status != HAL_OK) {
        ++DebugData::uart10.rxRestartDmaFailCount;
    }
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    xEventGroupSetBitsFromISR(_event, _eventBit, &higherPriorityTaskWoken);
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void Receiver::enqueueRxSnapshotFromIsr(uint16_t _len)
{
    const uint16_t copyLen = static_cast<uint16_t>(
            std::min<uint16_t>(_len, REFEREE_RX_BUFFER_LEN));
    recordUart10RxDmaBytes(rxBuffer_, copyLen);

    auto &slot = rxPendingSlots_[rxPendingWriteIndex_];
    slot.len = copyLen;
    std::fill(slot.bytes.begin(), slot.bytes.end(), 0U);
    if (copyLen > 0U) {
        std::memcpy(slot.bytes.data(), rxBuffer_, copyLen);
    }

    rxPendingWriteIndex_ = static_cast<uint8_t>(
            (rxPendingWriteIndex_ + 1U) % REFEREE_RX_PENDING_SLOT_COUNT);
    if (rxPendingCount_ >= REFEREE_RX_PENDING_SLOT_COUNT) {
        rxPendingReadIndex_ = static_cast<uint8_t>(
                (rxPendingReadIndex_ + 1U) % REFEREE_RX_PENDING_SLOT_COUNT);
        ++DebugData::uart10.rxSnapshotDropCount;
    } else {
        rxPendingCount_ = static_cast<uint8_t>(rxPendingCount_ + 1U);
    }
    DebugData::uart10.rxPendingCount = rxPendingCount_;
}

bool Receiver::popRxSnapshot(RxSnapshot_s &_snapshot)
{
    taskENTER_CRITICAL();
    if (rxPendingCount_ == 0U) {
        taskEXIT_CRITICAL();
        return false;
    }

    const uint8_t index = rxPendingReadIndex_;
    _snapshot.len = rxPendingSlots_[index].len;
    std::memcpy(_snapshot.bytes.data(), rxPendingSlots_[index].bytes.data(),
                _snapshot.bytes.size());
    rxPendingReadIndex_ = static_cast<uint8_t>(
            (rxPendingReadIndex_ + 1U) % REFEREE_RX_PENDING_SLOT_COUNT);
    rxPendingCount_ = static_cast<uint8_t>(rxPendingCount_ - 1U);
    DebugData::uart10.rxPendingCount = rxPendingCount_;
    taskEXIT_CRITICAL();
    return true;
}

void Receiver::parseRefereeBytes(const uint8_t *_buf, uint16_t _receivedLen)
{
    ++DebugData::uart10.rxReadCount;
    uint16_t frameHeaderPos = 0U;
    while (frameHeaderPos < _receivedLen) {
        while (frameHeaderPos < _receivedLen && _buf[frameHeaderPos] != SOF) {
            frameHeaderPos++;
        }

        if (frameHeaderPos >= _receivedLen) {
            break;
        }
        if (!refereeBufferHasBytes(
                    _receivedLen, frameHeaderPos,
                    static_cast<uint16_t>(sizeof(FrameHeader_s)))) {
            ++DebugData::uart10.rxIncompleteCount;
            recordUart10RxFrame(&_buf[frameHeaderPos],
                                static_cast<uint16_t>(
                                        _receivedLen - frameHeaderPos),
                                0U, 0U, false, false, false);
            break;
        }

        const FrameHeader_s *header =
                reinterpret_cast<const FrameHeader_s *>(&_buf[frameHeaderPos]);
        if (header->dataLen > REFEREE_MAX_DATA_LEN) {
            ++DebugData::uart10.rxOversizeCount;
            recordUart10RxFrame(&_buf[frameHeaderPos],
                                static_cast<uint16_t>(
                                        _receivedLen - frameHeaderPos),
                                header->dataLen, 0U, false, false, false);
            frameHeaderPos++;
            continue;
        }

        const uint16_t frameLen = refereeFrameLen(header->dataLen);
        if (!refereeBufferHasBytes(_receivedLen, frameHeaderPos, frameLen)) {
            ++DebugData::uart10.rxIncompleteCount;
            recordUart10RxFrame(&_buf[frameHeaderPos],
                                static_cast<uint16_t>(
                                        _receivedLen - frameHeaderPos),
                                header->dataLen, 0U, false, false, false);
            break;
        }

        const bool crc8Ok =
                Verify_CRC8_Check_Sum(&_buf[frameHeaderPos],
                                      sizeof(FrameHeader_s)) != 0U;
        const bool crc16Ok =
                Verify_CRC16_Check_Sum(&_buf[frameHeaderPos],
                                       frameLen) != 0U;
        const uint16_t cmdId = rawFrameCmdId(&_buf[frameHeaderPos],
                                             frameLen);
        if (!crc8Ok || !crc16Ok) {
            ++DebugData::uart10.rxCrcFailCount;
            recordUart10RxFrame(&_buf[frameHeaderPos], frameLen,
                                header->dataLen, cmdId, false, crc8Ok,
                                crc16Ok);
            frameHeaderPos++;
            continue;
        }

        bool knownCmd = false;
        for (size_t infoIndex = 0U; infoIndex < INFO_NUM; ++infoIndex) {
            const auto &i = INFO[infoIndex];
            if (static_cast<CmdId_e>(cmdId) == i.cmdId) {
                if (header->dataLen < i.size) {
                    break;
                }
                knownCmd = true;
                rxCnt_++;
                void *dataPtr = reinterpret_cast<uint8_t *>(&refereeData_) + i.offsetByte;
                taskENTER_CRITICAL();
                memcpy(dataPtr, &_buf[frameHeaderPos + sizeof(FrameHeader_s) + LEN_CMDID], i.size);
                receivedInfoMask_ |= receivedMaskForInfoIndex(infoIndex);
                taskEXIT_CRITICAL();
                break;
            }
        }
        if (!knownCmd) {
            ++DebugData::uart10.rxUnknownCmdCount;
        }
        ++DebugData::uart10.rxFrameCount;
        recordUart10RxFrame(&_buf[frameHeaderPos], frameLen,
                            header->dataLen, cmdId, knownCmd, true, true);
        frameHeaderPos = static_cast<uint16_t>(frameHeaderPos + frameLen);
    }
}

void Receiver::snapshot(RefereeProt_s &_data,
                        uint32_t &_receivedInfoMask) const
{
    taskENTER_CRITICAL();
    _data = refereeData_;
    _receivedInfoMask = receivedInfoMask_;
    taskEXIT_CRITICAL();
}

bool Receiver::hasReceived(CmdId_e _cmdId) const
{
    taskENTER_CRITICAL();
    const bool result =
            (receivedInfoMask_ & receivedMaskForCmd(_cmdId)) != 0U;
    taskEXIT_CRITICAL();
    return result;
}

uint32_t Receiver::receivedInfoMask() const
{
    taskENTER_CRITICAL();
    const uint32_t mask = receivedInfoMask_;
    taskEXIT_CRITICAL();
    return mask;
}

void Receiver::readRefereeData()
{
    while (popRxSnapshot(rxCurrentSnapshot_)) {
        parseRefereeBytes(rxCurrentSnapshot_.bytes.data(),
                          rxCurrentSnapshot_.len);
    }
}

void Receiver::rxFreqCalc()
{
    static uint32_t lastTick = 0;
    if ((xTaskGetTickCount() - lastTick) >= pdMS_TO_TICKS(1000)) {
        rxFreq_ = static_cast<float>(rxCnt_) / (static_cast<float>(xTaskGetTickCount() - lastTick) / 1000.f);
        rxCnt_ = 0;
        lastTick = xTaskGetTickCount();
    }
}

Transmitter::Transmitter(UART_HandleTypeDef *_huart)
        : uart_(_huart),
          txBuffer_(static_cast<uint8_t *>(
                  Dma::instance().ram_alloc(REFEREE_TX_BUFFER_LEN)))
{
}

uint16_t Transmitter::sendData(uint16_t _cmdId, uint8_t *_data, uint16_t _dataLen)
{
    uint16_t totalSize;
    FrameHeader_s txHeader;

    recordUart10TxAttempt(_cmdId, _dataLen, false);
    if (_dataLen + sizeof(FrameHeader_s) + 4 > REFEREE_TX_BUFFER_LEN) {
        ++DebugData::uart10.txOversizeCount;
        return 0;
    }
    if (txBuffer_ == nullptr) {
        DebugData::uart10.lastTxHalStatus = static_cast<int32_t>(HAL_ERROR);
        ++DebugData::uart10.txDmaFailCount;
        return 0;
    }
    const auto uartState = HAL_UART_GetState(uart_.huart_);
    DebugData::uart10.lastTxUartState = static_cast<uint32_t>(uartState);
    if (uartState == HAL_UART_STATE_BUSY_TX ||
        uartState == HAL_UART_STATE_BUSY_TX_RX) {
        ++DebugData::uart10.txBusyCount;
        return 0;
    }
    memset(txBuffer_, 0, REFEREE_TX_BUFFER_LEN);

    txHeader.sof = SOF;
    txHeader.dataLen = _dataLen;
    txHeader.seq = seq_;
    txHeader.crc8 = Get_CRC8_Check_Sum((uint8_t *)&txHeader, sizeof(FrameHeader_s) - 1, 0xff);

    memcpy(txBuffer_, &txHeader, sizeof(FrameHeader_s));
    memcpy(&txBuffer_[sizeof(FrameHeader_s)], &_cmdId, sizeof(_cmdId));
    if (_data != nullptr && _dataLen > 0)
        memcpy(&txBuffer_[sizeof(FrameHeader_s) + LEN_CMDID], _data, _dataLen);

    totalSize = sizeof(FrameHeader_s) + LEN_CMDID + _dataLen + LEN_TAIL;
    Append_CRC16_Check_Sum(txBuffer_, totalSize);
    recordUart10TxFrame(txBuffer_, totalSize);

    const HAL_StatusTypeDef status = uart_.transmitDma(txBuffer_, totalSize);
    DebugData::uart10.lastTxHalStatus = static_cast<int32_t>(status);
    if (status != HAL_OK) {
        ++DebugData::uart10.txDmaFailCount;
        return 0;
    }
    ++DebugData::uart10.txSuccessCount;
    DebugData::uart10.lastTxSuccessTick = xTaskGetTickCount();
    seq_ = nextFrameSeq(seq_);
    return totalSize;
}

uint16_t Transmitter::sendRawFrame(const uint8_t *_frame, uint16_t _len)
{
    recordUart10TxAttempt(rawFrameCmdId(_frame, _len),
                          rawFrameDataLen(_frame, _len), true);
    recordUart10TxFrame(_frame, _len);
    if (!validateRawFrame(_frame, _len)) {
        ++DebugData::uart10.txInvalidRawFrameCount;
        return 0U;
    }
    if (txBuffer_ == nullptr) {
        DebugData::uart10.lastTxHalStatus = static_cast<int32_t>(HAL_ERROR);
        ++DebugData::uart10.txDmaFailCount;
        return 0U;
    }

    const auto uartState = HAL_UART_GetState(uart_.huart_);
    DebugData::uart10.lastTxUartState = static_cast<uint32_t>(uartState);
    if (uartState == HAL_UART_STATE_BUSY_TX ||
        uartState == HAL_UART_STATE_BUSY_TX_RX) {
        ++DebugData::uart10.txBusyCount;
        return 0U;
    }

    memset(txBuffer_, 0, REFEREE_TX_BUFFER_LEN);
    memcpy(txBuffer_, _frame, _len);
    const HAL_StatusTypeDef status = uart_.transmitDma(txBuffer_, _len);
    DebugData::uart10.lastTxHalStatus = static_cast<int32_t>(status);
    if (status != HAL_OK) {
        ++DebugData::uart10.txDmaFailCount;
        return 0U;
    }
    ++DebugData::uart10.txSuccessCount;
    DebugData::uart10.lastTxSuccessTick = xTaskGetTickCount();
    return _len;
}

} // namespace REFEREE
