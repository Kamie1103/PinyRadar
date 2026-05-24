#include "Vision.hpp"

#include <cstring>

#include "Bsp_usb.hpp"
#include "Gimbal.hpp"

using namespace GIMBAL;

namespace GIMBAL::DebugData {
// VisionTxPacket::ProtoData_s visionTx{};
// VisionRxPacket::ProtoData_s visionRx{};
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

Vision::Vision() : TxPacket<VisionTxPacket>(500.f)
{
    COMM::TxPacket<VisionTxPacket>::stop();
    COMM::RxPacket<VisionRxPacket, 3>::stop();
    // registerCallback();
}

bool Vision::receiverOnline(float _minFreqHz, uint32_t _timeoutMs) const
{
    return freq() >= _minFreqHz && onlineWithin(_timeoutMs);
}

void Vision::transmit(uint8_t *_buf, uint16_t _len)
{
    (void)_buf;
    (void)_len;
    pcState = PCState_e::OFFLINE;
    // if (_len == VisionTxPacket::LEN) {
    //     VisionTxPacket::Data_u frame{};
    //     std::memcpy(frame.bytes, _buf, sizeof(frame.bytes));
    //     VisionTxPacket::decompress(frame, DebugData::visionTx);
    // }
    //
    // if (Usb::instance().send(_buf, _len) == 0) {
    //     pcState = PCState_e::ONLINE;
    // } else {
    //     pcState = PCState_e::OFFLINE;
    // }
}

void Vision::registerCallback()
{
    // Usb::instance().registerCallback([this](uint8_t *_buf, uint16_t _len) {
    //     VisionRxPacket::Data_u frame{};
    //     for (uint16_t i = 0; i < _len; ++i) {
    //         if (rxAssembler_.push(_buf[i], frame)) {
    //             VisionRxPacket::decompress(frame, DebugData::visionRx);
    //             if (xQueueSend(this->queue_, frame.bytes, 0) != pdTRUE) {
    //                 this->noteRxDrop();
    //             }
    //         }
    //     }
    // });
}
