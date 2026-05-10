#include "Vision.hpp"

#include <cstring>

#include "Bsp_usb.hpp"
#include "Gimbal.hpp"

using namespace GIMBAL;

namespace GIMBAL::DebugData {
VisionTxPacket::ProtoData_s visionTx{};
VisionRxPacket::ProtoData_s visionRx{};
#if GIMBAL_ENABLE_RADAR_LINK
PcRxPacket::ProtoData_s radarRx{};
PcTxPacket::ProtoData_s radarTx{};
#endif
PINYMOTOR::Data_s yawMotor{};
PINYMOTOR::Data_s pitchMotor{};
GimbalErrorDebug_s gimbalError{};
bool manualMotorEnable = false;
float manualYawRad = 0.0f;
float manualPitchRad = 0.0f;
float visionCtrlMaxSpeedRadps = 12.0f;
bool overrideStateEnable = false;
FSMState_e overrideState = FSMState_e::STOP;
MotorPidDebug_s pitchPid{};
MotorPidDebug_s yawPid{};
volatile bool yawMotorResetRequest = false;
volatile bool pitchMotorResetRequest = false;
} // namespace GIMBAL::DebugData

Vision::Vision() : TxPacket<VisionTxPacket>(500.f) { registerCallback(); }

bool Vision::receiverOnline(float _minFreqHz, uint32_t _timeoutMs) const
{
    return freq() >= _minFreqHz && onlineWithin(_timeoutMs);
}

void Vision::transmit(uint8_t *_buf, uint16_t _len)
{
    if (_len == VisionTxPacket::LEN) {
        VisionTxPacket::Data_u frame{};
        std::memcpy(frame.bytes, _buf, sizeof(frame.bytes));
        VisionTxPacket::decompress(frame, DebugData::visionTx);
    }

    if (Usb::instance().send(_buf, _len) == 0) {
        pcState = PCState_e::ONLINE;
    } else {
        pcState = PCState_e::OFFLINE;
    }
}

void Vision::registerCallback()
{
    Usb::instance().registerCallback([this](uint8_t *_buf, uint16_t _len) {
        VisionRxPacket::Data_u frame{};
        for (uint16_t i = 0; i < _len; ++i) {
            if (rxAssembler_.push(_buf[i], frame)) {
                VisionRxPacket::decompress(frame, DebugData::visionRx);
                xQueueSend(this->queue_, frame.bytes, 0);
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
