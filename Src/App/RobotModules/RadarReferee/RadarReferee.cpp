#include "RadarReferee.hpp"

#include <algorithm>
#include <cstring>

#include "Bsp_usb.hpp"
#include "FreeRTOS.h"
#include "Referee.hpp"
#include "task.h"

using namespace RADAR_REFEREE;

namespace RADAR_REFEREE::DebugData {
PcRxPacket::ProtoData_s radarRx{};
PcTxPacket::ProtoData_s radarTx{};
RadioModeTxPacket::ProtoData_s radioModeTx{};
RadioJammingKeyRxPacket::ProtoData_s radioJammingKeyRx{};
RadioInfoWaveRxPacket::ProtoData_s radioInfoWaveRx{};
UsbRxRawDebug_s usbRxRaw{};
} // namespace RADAR_REFEREE::DebugData

namespace {

constexpr uint32_t RADAR_MAP_TX_PERIOD_MS = 200U;
constexpr uint32_t RADAR_AUTONOMOUS_TX_PERIOD_MS = 200U;
constexpr uint32_t RADAR_LINK_RX_TIMEOUT_MS = 400U;
constexpr uint32_t RADIO_INFO_RELAY_TX_PERIOD_MS = 40U;
constexpr uint32_t RADIO_INFO_RX_TIMEOUT_MS = 500U;
constexpr uint32_t REFEREE_TX_GUARD_MS = 10U;

uint32_t lastRefereeTxTick = 0U;
uint32_t lastRadarMapTxTick = 0U;
uint32_t lastRadarAutonomousTxTick = 0U;
uint8_t lastRadarCmd = 0U;
bool radarCmdSent = false;
uint32_t lastRadioJammingKeySentUpdateCount = 0U;
uint32_t lastRadioInfoRelayTxTick = 0U;
size_t nextRadioInfoReceiverIndex = 0U;

void recordUsbRawBytes(const uint8_t *_buf, uint16_t _len)
{
    auto &debug = DebugData::usbRxRaw;
    debug.lastTick = xTaskGetTickCount();
    ++debug.callbackCount;
    debug.totalBytes += _len;
    debug.lastLen = _len;
    debug.copiedLen = static_cast<uint16_t>(
            std::min<size_t>(_len, debug.lastBytes.size()));
    if (debug.copiedLen < _len) {
        ++debug.truncatedCount;
    }

    std::fill(debug.lastBytes.begin(), debug.lastBytes.end(), 0U);
    if (debug.copiedLen > 0U) {
        std::memcpy(debug.lastBytes.data(), _buf, debug.copiedLen);
    }
}

void recordRadarFrame(const PcRxPacket::Data_u &_frame)
{
    auto &debug = DebugData::usbRxRaw;
    ++debug.radarFrameCount;
    std::memcpy(debug.lastRadarFrame.data(), _frame.bytes, PcRxPacket::LEN);
}

void recordRadioJammingKeyFrame(const RadioJammingKeyRxPacket::Data_u &_frame)
{
    auto &debug = DebugData::usbRxRaw;
    ++debug.radioJammingKeyFrameCount;
    std::memcpy(debug.lastRadioJammingKeyFrame.data(), _frame.bytes,
                RadioJammingKeyRxPacket::LEN);
}

void recordRadioInfoWaveFrame(const RadioInfoWaveRxPacket::Data_u &_frame)
{
    auto &debug = DebugData::usbRxRaw;
    ++debug.radioInfoWaveFrameCount;
    std::memcpy(debug.lastRadioInfoWaveFrame.data(), _frame.bytes,
                RadioInfoWaveRxPacket::LEN);
}

bool refereeRadarSenderId(uint16_t &_senderId)
{
    if (!referee) {
        return false;
    }
    _senderId = referee->receiver.getRefereeData().gameRobotStatus.robotId;
    return isRadarSenderId(_senderId);
}

bool sendRefereeDataGuarded(uint16_t _cmdId, uint8_t *_data, uint16_t _len)
{
    if (!referee) {
        return false;
    }

    const uint32_t now = xTaskGetTickCount();
    if ((now - lastRefereeTxTick) < pdMS_TO_TICKS(REFEREE_TX_GUARD_MS)) {
        return false;
    }

    const uint16_t sentLen = referee->transmitter.sendData(_cmdId, _data, _len);
    if (sentLen == 0U) {
        return false;
    }

    lastRefereeTxTick = now;
    return true;
}

void updateRadioModeFromReferee(RadioLink &_radioLink)
{
    uint16_t senderId = 0U;
    if (!refereeRadarSenderId(senderId)) {
        return;
    }

    const uint8_t radarInfo =
            referee->receiver.getRefereeData().radarInfo.radarInfo;
    _radioLink.setData() = RadioModeTxPacket::fromRefereeData(
            static_cast<uint8_t>(senderId), radarInfo);
}

void forwardRadarMapToReferee(RadarLink &_radarLink)
{
    const uint32_t now = xTaskGetTickCount();
    if ((now - lastRadarMapTxTick) < pdMS_TO_TICKS(RADAR_MAP_TX_PERIOD_MS)) {
        return;
    }
    if (!_radarLink.onlineWithin(RADAR_LINK_RX_TIMEOUT_MS)) {
        return;
    }

    uint16_t senderId = 0U;
    if (!refereeRadarSenderId(senderId)) {
        return;
    }

    auto map = makeRadarMapRobotData(_radarLink.data());
    if (!sendRefereeDataGuarded(
                static_cast<uint16_t>(
                        REFEREE::CmdId_e::RADAR_TARGET_POSITIONX),
                reinterpret_cast<uint8_t *>(&map), sizeof(map))) {
        return;
    }
    lastRadarMapTxTick = now;
}

void forwardRadarAutonomousToReferee(RadarLink &_radarLink,
                                     RadioLink &_radioLink)
{
    const uint32_t now = xTaskGetTickCount();
    if ((now - lastRadarAutonomousTxTick) <
        pdMS_TO_TICKS(RADAR_AUTONOMOUS_TX_PERIOD_MS)) {
        return;
    }

    const bool radarOnline = _radarLink.onlineWithin(RADAR_LINK_RX_TIMEOUT_MS);
    const auto &radar = _radarLink.data();
    const bool radarCmdChanged =
            radarOnline && (!radarCmdSent || radar.radarCmd != lastRadarCmd);
    const bool radioKeyChanged =
            _radioLink.jammingKeyUpdateCount() !=
            lastRadioJammingKeySentUpdateCount;
    if (!radarCmdChanged && !radioKeyChanged) {
        return;
    }

    uint16_t senderId = 0U;
    if (!refereeRadarSenderId(senderId)) {
        return;
    }

    const auto cmd = makeRadarAutonomousCmd(
            radarOnline ? radar : PcRxPacket::ProtoData_s{},
            _radioLink.jammingKeyData());
    auto interaction = makeRadarAutonomousInteractionData(senderId, cmd);
    if (!sendRefereeDataGuarded(
                static_cast<uint16_t>(
                        REFEREE::CmdId_e::ROBOT_INTERACTION_DATA),
                reinterpret_cast<uint8_t *>(&interaction),
                robotInteractionDataLen<REFEREE::RadarAutonomousCmd_s>())) {
        return;
    }
    if (radarOnline) {
        lastRadarCmd = radar.radarCmd;
        radarCmdSent = true;
    }
    lastRadioJammingKeySentUpdateCount = _radioLink.jammingKeyUpdateCount();
    lastRadarAutonomousTxTick = now;
}

void forwardRadioInfoToReferee(RadioLink &_radioLink)
{
    const uint32_t now = xTaskGetTickCount();
    if ((now - lastRadioInfoRelayTxTick) <
        pdMS_TO_TICKS(RADIO_INFO_RELAY_TX_PERIOD_MS)) {
        return;
    }
    if (!_radioLink.infoWaveOnlineWithin(RADIO_INFO_RX_TIMEOUT_MS)) {
        return;
    }

    uint16_t senderId = 0U;
    if (!refereeRadarSenderId(senderId)) {
        return;
    }

    const auto relay = makeRadioInfoRelayData(_radioLink.infoWaveData());
    if (relay.validMask == 0U) {
        return;
    }

    const auto receivers = friendlyRobotReceiversForRadar(senderId);
    const uint16_t receiverId = receivers[nextRadioInfoReceiverIndex];
    auto interaction = makeRadioInfoInteractionData(senderId, receiverId, relay);
    if (!sendRefereeDataGuarded(
                static_cast<uint16_t>(
                        REFEREE::CmdId_e::ROBOT_INTERACTION_DATA),
                reinterpret_cast<uint8_t *>(&interaction),
                robotInteractionDataLen<RadioInfoRelayData_s>())) {
        return;
    }
    nextRadioInfoReceiverIndex =
            (nextRadioInfoReceiverIndex + 1U) % FRIENDLY_ROBOT_RECEIVER_COUNT;
    lastRadioInfoRelayTxTick = now;
}

} // namespace

RadarLink::RadarLink(float _txFreqHz) : TxPacket<PcTxPacket>(_txFreqHz)
{
    registerCallback();
}

bool RadarLink::receiverOnline(float _minFreqHz, uint32_t _timeoutMs) const
{
    return freq() >= _minFreqHz && onlineWithin(_timeoutMs);
}

void RadarLink::transmit(uint8_t *_buf, uint16_t _len)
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

void RadarLink::registerCallback()
{
    Usb::instance().registerCallback([this](uint8_t *_buf, uint16_t _len) {
        recordUsbRawBytes(_buf, _len);

        PcRxPacket::Data_u frame{};
        for (uint16_t i = 0; i < _len; ++i) {
            if (rxAssembler_.push(_buf[i], frame)) {
                recordRadarFrame(frame);
                PcRxPacket::decompress(frame, DebugData::radarRx);
                if (xQueueSendFromISR(this->queue_, frame.bytes, nullptr) !=
                    pdTRUE) {
                    this->noteRxDrop();
                }
            } else if (rxAssembler_.lastRejected()) {
                ++DebugData::usbRxRaw.radarRejectCount;
            }
        }
    });
}

RadioLink::RadioLink(float _txFreqHz) : TxPacket<RadioModeTxPacket>(_txFreqHz)
{
    registerCallback();
}

bool RadioLink::infoWaveOnlineWithin(uint32_t _timeoutMs) const
{
    return lastInfoWaveTick_ != 0U &&
           (xTaskGetTickCount() - lastInfoWaveTick_) <=
                   pdMS_TO_TICKS(_timeoutMs);
}

bool RadioLink::consumeJammingKeyUpdate(
        RadioJammingKeyRxPacket::ProtoData_s &_data)
{
    if (consumedJammingKeyUpdateCount_ == jammingKeyUpdateCount_) {
        return false;
    }
    _data = jammingKeyData_;
    consumedJammingKeyUpdateCount_ = jammingKeyUpdateCount_;
    return true;
}

void RadioLink::transmit(uint8_t *_buf, uint16_t _len)
{
    if (_len == RadioModeTxPacket::LEN) {
        RadioModeTxPacket::Data_u frame{};
        std::memcpy(frame.bytes, _buf, sizeof(frame.bytes));
        RadioModeTxPacket::decompress(frame, DebugData::radioModeTx);
    }

    if (Usb::instance().send(_buf, _len) == 0) {
        txState = LinkState_e::ONLINE;
    } else {
        txState = LinkState_e::OFFLINE;
    }
}

void RadioLink::registerCallback()
{
    Usb::instance().registerCallback([this](uint8_t *_buf, uint16_t _len) {
        RadioJammingKeyRxPacket::Data_u keyFrame{};
        RadioInfoWaveRxPacket::Data_u infoFrame{};
        for (uint16_t i = 0; i < _len; ++i) {
            if (jammingKeyAssembler_.push(_buf[i], keyFrame)) {
                recordRadioJammingKeyFrame(keyFrame);
                RadioJammingKeyRxPacket::decompress(keyFrame,
                                                    jammingKeyData_);
                DebugData::radioJammingKeyRx = jammingKeyData_;
                ++jammingKeyUpdateCount_;
            } else if (jammingKeyAssembler_.lastRejected()) {
                ++DebugData::usbRxRaw.radioJammingKeyRejectCount;
            }
            if (infoWaveAssembler_.push(_buf[i], infoFrame)) {
                recordRadioInfoWaveFrame(infoFrame);
                RadioInfoWaveRxPacket::decompress(infoFrame, infoWaveData_);
                DebugData::radioInfoWaveRx = infoWaveData_;
                lastInfoWaveTick_ = xTaskGetTickCount();
                ++infoWaveUpdateCount_;
            } else if (infoWaveAssembler_.lastRejected()) {
                ++DebugData::usbRxRaw.radioInfoWaveRejectCount;
            }
        }
    });
}

void RadarReferee::update()
{
    forwardRadarMapToReferee(radarLink);
    forwardRadarAutonomousToReferee(radarLink, radioLink);
    updateRadioModeFromReferee(radioLink);
    forwardRadioInfoToReferee(radioLink);
}
