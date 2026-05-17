/**
 * @file Referee.hpp
 * @brief 裁判系统类定�?
 *
 * @version Version 1.2.0
 * @date 2026/3/3
 *
 * @copyright SCNU-PIONEER (c) 2025-2026
 *
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "RefereeProt.hpp"
#include "FreeRTOS.h"
#include "event_groups.h"
#include "Bsp.hpp"
#include "Lazy.hpp"

namespace REFEREE {

static constexpr uint8_t LEN_HEADER = 5;
static constexpr uint8_t LEN_CMDID = 2;
static constexpr uint8_t LEN_TAIL = 2;
static constexpr uint8_t SOF = 0xA5;
static constexpr uint16_t REFEREE_MAX_DATA_LEN = 128;
static constexpr uint8_t REFEREE_TX_BUFFER_LEN = 128;
static constexpr uint16_t REFEREE_MAX_RAW_TX_FRAME_LEN =
        REFEREE_TX_BUFFER_LEN;
inline constexpr size_t UART10_DEBUG_BYTES = 160U;
inline constexpr size_t REFEREE_RX_PENDING_SLOT_COUNT = 4U;

inline constexpr uint8_t nextFrameSeq(uint8_t _seq)
{
    return static_cast<uint8_t>(_seq + 1U);
}

inline constexpr bool refereeBufferHasBytes(uint16_t _receivedLen,
                                            uint16_t _offset,
                                            uint16_t _needed)
{
    return _offset <= _receivedLen &&
           _needed <= static_cast<uint16_t>(_receivedLen - _offset);
}

inline constexpr uint16_t refereeFrameLen(uint16_t _dataLen)
{
    return static_cast<uint16_t>(sizeof(FrameHeader_s) + LEN_CMDID +
                                 _dataLen + LEN_TAIL);
}

bool validateRawFrame(const uint8_t *_frame, uint16_t _len);
uint16_t rawFrameDataLen(const uint8_t *_frame, uint16_t _len);
uint16_t rawFrameCmdId(const uint8_t *_frame, uint16_t _len);

inline constexpr uint32_t receivedMaskForInfoIndex(size_t _index)
{
    return _index < 32U ? (1UL << _index) : 0U;
}

inline constexpr uint32_t receivedMaskForCmd(CmdId_e _cmdId)
{
    for (size_t i = 0; i < INFO_NUM; ++i) {
        if (INFO[i].cmdId == _cmdId) {
            return receivedMaskForInfoIndex(i);
        }
    }
    return 0U;
}

static_assert(INFO_NUM <= 32U);

struct Uart10Debug_s {
    uint32_t txAttemptCount = 0U;
    uint32_t txSuccessCount = 0U;
    uint32_t txBusyCount = 0U;
    uint32_t txDmaFailCount = 0U;
    uint32_t txOversizeCount = 0U;
    uint32_t txInvalidRawFrameCount = 0U;
    uint32_t lastTxTick = 0U;
    uint32_t lastTxSuccessTick = 0U;
    uint32_t lastTxUartState = 0U;
    int32_t lastTxHalStatus = 0;
    uint16_t lastTxLen = 0U;
    uint16_t lastTxCopiedLen = 0U;
    uint16_t lastTxDataLen = 0U;
    uint16_t lastTxCmdId = 0U;
    uint8_t lastTxSeq = 0U;
    bool lastTxWasRawFrame = false;
    std::array<uint8_t, UART10_DEBUG_BYTES> lastTxFrame{};

    uint32_t rxEventCount = 0U;
    uint32_t rxReadCount = 0U;
    uint32_t rxFrameCount = 0U;
    uint32_t rxCrcFailCount = 0U;
    uint32_t rxOversizeCount = 0U;
    uint32_t rxIncompleteCount = 0U;
    uint32_t rxUnknownCmdCount = 0U;
    uint32_t rxSnapshotCount = 0U;
    uint32_t rxSnapshotDropCount = 0U;
    uint32_t rxRestartDmaFailCount = 0U;
    uint32_t lastRxTick = 0U;
    int32_t lastRxRestartHalStatus = 0;
    uint16_t lastRxEventLen = 0U;
    uint16_t lastRxDmaLen = 0U;
    uint16_t lastRxDmaCopiedLen = 0U;
    uint16_t rxPendingCount = 0U;
    uint16_t lastRxLen = 0U;
    uint16_t lastRxCopiedLen = 0U;
    uint16_t lastRxDataLen = 0U;
    uint16_t lastRxCmdId = 0U;
    uint8_t lastRxSeq = 0U;
    bool lastRxKnownCmd = false;
    bool lastRxCrc8Ok = false;
    bool lastRxCrc16Ok = false;
    std::array<uint8_t, UART10_DEBUG_BYTES> lastRxDmaBytes{};
    std::array<uint8_t, UART10_DEBUG_BYTES> lastRxFrame{};
};

namespace DebugData {
extern Uart10Debug_s uart10;
} // namespace DebugData

class Receiver {
    static constexpr uint16_t REFEREE_RX_BUFFER_LEN = 256;
    static constexpr uint8_t REFEREE_SYS_MAX_LOST = 5;

public:
    Receiver(UART_HandleTypeDef *_huart, const EventGroupHandle_t &_event, uint32_t _eventBit);
    ~Receiver();

    void uartIdleCallback(UART_HandleTypeDef *_huart, uint16_t _size, const EventGroupHandle_t &_event,
                          uint32_t _eventBit);
    void readRefereeData();

    void rxFreqCalc();
    float getRxFreq() { return rxFreq_; }

    void snapshot(RefereeProt_s &_data, uint32_t &_receivedInfoMask) const;
    bool hasReceived(CmdId_e _cmdId) const;
    uint32_t receivedInfoMask() const;

private:
    struct RxSnapshot_s {
        uint16_t len = 0U;
        std::array<uint8_t, REFEREE_RX_BUFFER_LEN> bytes{};
    };

    void enqueueRxSnapshotFromIsr(uint16_t _len);
    bool popRxSnapshot(RxSnapshot_s &_snapshot);
    void parseRefereeBytes(const uint8_t *_buf, uint16_t _receivedLen);

    Uart uart_;
    uint8_t *rxBuffer_;
    RefereeProt_s refereeData_;
    uint32_t receivedInfoMask_ = 0U;

    float rxFreq_ = 0.f;
    uint16_t rxCnt_ = 0;
    std::array<RxSnapshot_s, REFEREE_RX_PENDING_SLOT_COUNT>
            rxPendingSlots_{};
    RxSnapshot_s rxCurrentSnapshot_{};
    volatile uint8_t rxPendingWriteIndex_ = 0U;
    volatile uint8_t rxPendingReadIndex_ = 0U;
    volatile uint8_t rxPendingCount_ = 0U;
};

class Transmitter {
public:
    Transmitter(UART_HandleTypeDef *_huart);

    uint16_t sendData(uint16_t _cmdId, uint8_t *_pStruct, uint16_t _len);
    uint16_t sendRawFrame(const uint8_t *_frame, uint16_t _len);

private:
    Uart uart_;

    uint8_t *txBuffer_ = nullptr;
    uint8_t seq_ = 0U;
};

class Referee {
public:
    Referee(UART_HandleTypeDef *_huart, const EventGroupHandle_t &_event, uint32_t _eventBit);
    Receiver receiver;
    Transmitter transmitter;
};

} // namespace REFEREE

#if EXTENSION_REFEREE
inline Lazy<REFEREE::Referee> referee;
#endif
