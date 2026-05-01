#include "Vision.hpp"

#include <cstring>

#include "Bsp_usb.hpp"
#include "Gimbal.hpp"

using namespace GIMBAL;

namespace {
void bump(volatile uint32_t &_value)
{
    _value = _value + 1U;
}

void snapshotVisionRxBytes(const uint8_t *_buf, uint16_t _len)
{
    auto &stats = GIMBAL::DebugData::visionCommStats;
    const uint32_t copyLen = _len < GIMBAL::VISION_COMM_RAW_SNAPSHOT_LEN ?
            _len : GIMBAL::VISION_COMM_RAW_SNAPSHOT_LEN;

    stats.lastRxFrame.rawLen = _len;
    for (uint32_t i = 0; i < GIMBAL::VISION_COMM_RAW_SNAPSHOT_LEN; ++i) {
        stats.lastRxFrame.raw[i] = i < copyLen ? _buf[i] : 0U;
    }

    VisionRxPacket::Data_u frame{};
    const uint32_t decodeLen = _len < VisionRxPacket::LEN ? _len : VisionRxPacket::LEN;
    std::memcpy(frame.bytes, _buf, decodeLen);

    stats.lastRxFrame.header = frame.content.header;
    stats.lastRxFrame.flag = _len > 1U ? _buf[1] : 0U;
    stats.lastRxFrame.setzero = frame.content.setzero;
    stats.lastRxFrame.enable = frame.content.enable;
    stats.lastRxFrame.reserved = frame.content.reserved;
    stats.lastRxFrame.pitch = frame.content.pitch;
    stats.lastRxFrame.yaw = frame.content.yaw;
    stats.lastRxFrame.timestamp = frame.content.timestamp;
    stats.lastRxFrame.checksum = frame.content.checksum;
}

void storeVisionTxDebugFrame(const VisionTxPacket::Data_u &_frame)
{
    auto &debug = GIMBAL::DebugData::visionTx;
    debug.header = _frame.content.header;
    debug.anglePitch = _frame.content.anglePitch;
    debug.angleYaw = _frame.content.angleYaw;
    debug.timestamp = _frame.content.timestamp;
    debug.checksum = _frame.content.checksum;
}

void storeVisionRxDebugFrame(const VisionRxPacket::Data_u &_frame)
{
    auto &debug = GIMBAL::DebugData::visionRx;
    debug.header = _frame.content.header;
    debug.flag = _frame.bytes[1];
    debug.setzero = _frame.content.setzero;
    debug.enable = _frame.content.enable;
    debug.reserved = _frame.content.reserved;
    debug.pitch = _frame.content.pitch;
    debug.yaw = _frame.content.yaw;
    debug.timestamp = _frame.content.timestamp;
    debug.checksum = _frame.content.checksum;
}
} // namespace

namespace GIMBAL::DebugData {
VisionRxFrameDebug_s visionRx{};
VisionTxFrameDebug_s visionTx{};
volatile VisionCommStats_s visionCommStats{};
#if GIMBAL_ENABLE_RADAR_LINK
PcRxPacket::ProtoData_s radarRx{};
PcTxPacket::ProtoData_s radarTx{};
#endif
PINYMOTOR::Data_s yawMotor{};
PINYMOTOR::Data_s pitchMotor{};
bool manualMotorEnable = false;
float manualYawRad = 0.0f;
float manualPitchRad = 0.0f;
float manualMaxSpeedRadps = 2.0f;
float ctrlMaxSpeedRadps = 12.0f;
float inspectYawSpeedRadps = 0.8f;
float inspectPitchSpeedRadps = 0.8f;
bool overrideStateEnable = false;
FSMState_e overrideState = FSMState_e::STOP;
volatile bool readMotorPidRequest = false;
volatile bool motorPidReadBusy = false;
volatile bool motorPidReadDone = false;
volatile bool motorPidReadFailed = false;
uint8_t motorPidReadFailAxis = MOTOR_PID_AXIS_NONE;
uint8_t motorPidReadFailIndex = MOTOR_PID_INDEX_NONE;
uint32_t motorPidReadTimestamp = 0;
MotorPidDebug_s pitchPid{};
MotorPidDebug_s yawPid{};
volatile bool motorPidAutoSyncEnable = true;
volatile bool motorPidSyncBusy = false;
volatile bool motorPidSyncFailed = false;
uint8_t motorPidSyncAxis = MOTOR_PID_AXIS_NONE;
uint8_t motorPidSyncIndex = MOTOR_PID_INDEX_NONE;
uint32_t motorPidSyncTimestamp = 0;
volatile bool yawMotorResetRequest = false;
volatile bool pitchMotorResetRequest = false;
} // namespace GIMBAL::DebugData

Vision::Vision() : TxPacket<VisionTxPacket>(100.f) { registerCallback(); }

bool Vision::receiverOnline(float _minFreqHz, uint32_t _timeoutMs) const
{
    return freq() >= _minFreqHz && onlineWithin(_timeoutMs);
}

void Vision::transmit(uint8_t *_buf, uint16_t _len)
{
    auto &stats = DebugData::visionCommStats;
    bump(stats.tx.attemptCnt);
    stats.tx.lastLen = _len;

    if (_len == VisionTxPacket::LEN) {
        VisionTxPacket::Data_u frame{};
        std::memcpy(frame.bytes, _buf, sizeof(frame.bytes));
        storeVisionTxDebugFrame(frame);
    }

    if (Usb::instance().send(_buf, _len) == 0) {
        bump(stats.tx.okCnt);
        pcState = PCState_e::ONLINE;
    } else {
        bump(stats.tx.failCnt);
        pcState = PCState_e::OFFLINE;
    }
}

void Vision::registerCallback()
{
    Usb::instance().registerCallback([this](uint8_t *_buf, uint16_t _len) {
        auto &stats = DebugData::visionCommStats;
        bump(stats.rxUsb.cbCnt);
        stats.rxUsb.byteCnt = stats.rxUsb.byteCnt + _len;
        stats.rxUsb.lastLen = _len;
        stats.rxUsb.expectedLen = VisionRxPacket::LEN;
        stats.rxUsb.firstByte = _len > 0U ? _buf[0] : 0U;
        snapshotVisionRxBytes(_buf, _len);

        if (_len == VisionRxPacket::LEN) {
            bump(stats.rxUsb.lenMatchCnt);
        } else {
            bump(stats.rxUsb.lenMismatchCnt);
        }

        VisionRxPacket::Data_u frame{};
        for (uint16_t i = 0; i < _len; ++i) {
            if (rxAssembler_.push(_buf[i], frame)) {
                bump(stats.rxFrame.okCnt);
                stats.rxFrame.lastCrcOk = 1U;
                storeVisionRxDebugFrame(frame);
                const BaseType_t queueResult = xQueueSend(this->queue_, frame.bytes, 0);
                stats.rxFrame.lastQueueResult = static_cast<uint32_t>(queueResult);
                if (queueResult == pdTRUE) {
                    bump(stats.rxFrame.queueOkCnt);
                } else {
                    bump(stats.rxFrame.queueFailCnt);
                }
            } else if (rxAssembler_.lastRejected()) {
                bump(stats.rxFrame.rejectCnt);
                stats.rxFrame.lastCrcOk = 0U;
            }
        }
    });
}

#if GIMBAL_ENABLE_RADAR_LINK
PcLink::PcLink(float _txFreqHz) : TxPacket<PcTxPacket>(_txFreqHz) { registerCallback(); }

bool PcLink::receiverOnline(float _minFreqHz, uint32_t _timeoutMs) const
{
    return freq() >= _minFreqHz && onlineWithin(_timeoutMs);
}

void PcLink::transmit(uint8_t *_buf, uint16_t _len)
{
    if (_len == PcTxPacket::LEN) {
        PcTxPacket::Data_u frame{};
        std::memcpy(frame.bytes, _buf, sizeof(frame.bytes));
        PcTxPacket::decompress(frame, DebugData::radarTx);
    }

    if (Usb::instance().send(_buf, _len) == 0) {
        txState = LinkState_e::ONLINE;
    } else {
        txState = LinkState_e::OFFLINE;
    }
}

void PcLink::registerCallback()
{
    Usb::instance().registerCallback([this](uint8_t *_buf, uint16_t _len) {
        PcRxPacket::Data_u frame{};
        for (uint16_t i = 0; i < _len; ++i) {
            if (rxAssembler_.push(_buf[i], frame)) {
                PcRxPacket::decompress(frame, DebugData::radarRx);
                xQueueSendFromISR(this->queue_, frame.bytes, nullptr);
            }
        }
    });
}
#endif
