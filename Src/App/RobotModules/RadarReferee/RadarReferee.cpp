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
RadarConfigTxPacket::ProtoData_s radarConfigTx{};
RefereeStatusTxPacket::ProtoData_s refereeStatusTx{};
RadioModeTxPacket::ProtoData_s radioModeTx{};
REFEREE::RadarAutonomousCmd_s radarAutonomousCmdRx{};
RadioInfoWaveRxPacket::ProtoData_s radioInfoWaveRx{};
UsbRxRawDebug_s usbRxRaw{};
UpperTxDebug_s upperTx{};
} // namespace RADAR_REFEREE::DebugData

namespace {

constexpr uint32_t RADAR_MAP_TX_PERIOD_MS = 200U;
constexpr uint32_t RADAR_AUTONOMOUS_TX_PERIOD_MS = 200U;
constexpr uint32_t RADAR_LINK_RX_TIMEOUT_MS = 400U;
constexpr uint32_t RADIO_INFO_RELAY_TX_PERIOD_MS = 40U;
constexpr uint32_t RADIO_INFO_RX_TIMEOUT_MS = 500U;
constexpr uint32_t REFEREE_TX_GUARD_MS = 10U;
constexpr uint32_t RADAR_FEEDBACK_USB_TX_PERIOD_MS = 200U;
constexpr uint32_t RADIO_MODE_USB_TX_PERIOD_MS = 200U;
constexpr uint32_t RADAR_CONFIG_USB_TX_PERIOD_MS = 500U;
constexpr uint32_t REFEREE_STATUS_USB_TX_PERIOD_MS = 1000U;

enum class UpperTxPacketSlot_e : uint8_t {
    RADAR_FEEDBACK = 0U,
    RADIO_MODE,
    RADAR_CONFIG,
    REFEREE_STATUS,
    COUNT,
};

struct UpperTxPendingSlot_s {
    std::array<uint8_t, UPPER_TX_DEBUG_BYTES> bytes{};
    uint16_t len = 0U;
    uint32_t expectedPeriodMs = 0U;
    bool pending = false;
};

std::array<UpperTxPendingSlot_s,
           static_cast<size_t>(UpperTxPacketSlot_e::COUNT)>
        upperTxPendingSlots{};
size_t nextUpperTxFlushIndex = 0U;

uint32_t lastRefereeTxTick = 0U;
uint32_t lastRadarMapTxTick = 0U;
uint32_t lastRadarAutonomousTxTick = 0U;
uint8_t lastRadarCmd = 0U;
bool radarCmdSent = false;
uint32_t lastRawRefereeFrameSentUpdateCount = 0U;
uint32_t ownJammingKeySeed = 0x52616461U;
uint32_t ownJammingKeyGenerationCount = 0U;
uint8_t lastOwnJammingKeyJamLevel = 0U;
bool ownJammingKeySent = false;
uint32_t lastDecodedRadioPasswordForwardTick = 0U;
bool decodedRadioPasswordForwarded = false;
uint32_t lastRadioInfoRelayTxTick = 0U;
size_t nextRadioInfoReceiverIndex = 0U;
uint16_t radarConfigSeq = 0U;
uint16_t refereeStatusSeq = 0U;
RefereeBridgeStatus_s refereeBridgeStatus{};
OpponentJammingKeyThrottle opponentKeyThrottle{};
PcRxPacket::ProtoData_s radarAutonomousRadarScratch{};
REFEREE::RadarAutonomousCmd_s radioAutonomousCmdScratch{};
REFEREE::RadarAutonomousCmd_s radarAutonomousCmdScratch{};
REFEREE::RadarAutonomousCmd_s radioAutonomousCmdForSendScratch{};
REFEREE::RadarAutonomousCmd_s lastDecodedRadioPasswordCmd{};
REFEREE::RobotInteractionData_s robotInteractionScratch{};
RadioInfoWaveRxPacket::ProtoData_s radioInfoWaveScratch{};
RadioInfoRelayData_s radioInfoRelayScratch{};
RefereeRawFrame_s rawRefereeForwardScratch{};
uint32_t radioPositionObservedUpdateCount = 0U;
uint32_t radioPositionObservedTick = 0U;
uint32_t radioPositionConsecutiveValidUpdates = 0U;

struct RefereeSnapshot_s {
    REFEREE::RefereeProt_s data{};
    uint32_t receivedMask = 0U;
    bool available = false;

    bool hasReceived(REFEREE::CmdId_e _cmdId) const
    {
        return available && refereeMaskHasCmd(receivedMask, _cmdId);
    }
};

RefereeSnapshot_s refereeSnapshot{};

void makeRefereeSnapshot(RefereeSnapshot_s &_snapshot)
{
    _snapshot.available = false;
    _snapshot.receivedMask = 0U;
    if (!referee) {
        return;
    }
    referee->receiver.snapshot(_snapshot.data, _snapshot.receivedMask);
    _snapshot.available = true;
}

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

void recordRawRefereeFrame(const RefereeRawFrame_s &_frame)
{
    auto &debug = DebugData::usbRxRaw;
    ++debug.rawRefereeFrameCount;
    debug.lastRawRefereeFrameLen = _frame.len;
    std::fill(debug.lastRawRefereeFrame.begin(),
              debug.lastRawRefereeFrame.end(), 0U);
    if (_frame.len > 0U) {
        std::memcpy(debug.lastRawRefereeFrame.data(), _frame.bytes.data(),
                    _frame.len);
    }
}

void updateUpperTxInterval(UpperTxPacketDebug_s &_debug, uint32_t _now)
{
    if (_debug.lastAttemptTick != 0U) {
        const uint32_t interval = _now - _debug.lastAttemptTick;
        _debug.lastIntervalMs = interval;
        if (_debug.minIntervalMs == 0U || interval < _debug.minIntervalMs) {
            _debug.minIntervalMs = interval;
        }
        if (interval > _debug.maxIntervalMs) {
            _debug.maxIntervalMs = interval;
        }
    }
    _debug.lastAttemptTick = _now;
}

UpperTxPacketDebug_s &upperTxDebugFor(UpperTxPacketSlot_e _slot)
{
    switch (_slot) {
    case UpperTxPacketSlot_e::RADAR_FEEDBACK:
        return DebugData::upperTx.radarFeedback;
    case UpperTxPacketSlot_e::RADIO_MODE:
        return DebugData::upperTx.radioMode;
    case UpperTxPacketSlot_e::RADAR_CONFIG:
        return DebugData::upperTx.radarConfig;
    case UpperTxPacketSlot_e::REFEREE_STATUS:
    default:
        return DebugData::upperTx.refereeStatus;
    }
}

UpperTxPendingSlot_s &upperTxPendingSlotFor(UpperTxPacketSlot_e _slot)
{
    return upperTxPendingSlots[static_cast<size_t>(_slot)];
}

void copyUpperTxBytes(UpperTxPacketDebug_s &_debug, const uint8_t *_buf,
                      uint16_t _len)
{
    _debug.lastLen = _len;
    _debug.copiedLen = static_cast<uint16_t>(
            std::min<size_t>(_len, _debug.lastBytes.size()));
    std::fill(_debug.lastBytes.begin(), _debug.lastBytes.end(), 0U);
    if (_debug.copiedLen > 0U) {
        std::memcpy(_debug.lastBytes.data(), _buf, _debug.copiedLen);
        _debug.lastHeader = _buf[0];
    } else {
        _debug.lastHeader = 0U;
    }
}

void recordUpperTxAttempt(UpperTxPacketDebug_s &_debug, const uint8_t *_buf,
                          uint16_t _len, uint32_t _expectedPeriodMs)
{
    const uint32_t now = xTaskGetTickCount();
    updateUpperTxInterval(_debug, now);
    ++_debug.attemptCount;
    _debug.expectedPeriodMs = _expectedPeriodMs;
    _debug.lastSkipReason = UpperTxSkipReason_e::NONE;
    copyUpperTxBytes(_debug, _buf, _len);
}

void recordUpperTxResult(UpperTxPacketDebug_s &_debug, int8_t _result)
{
    _debug.lastSendResult = _result;
    const uint32_t now = xTaskGetTickCount();
    if (_result == 0) {
        ++_debug.successCount;
        _debug.lastSuccessTick = now;
        _debug.pending = false;
    } else {
        ++_debug.failCount;
        _debug.lastFailTick = now;
        _debug.pending = true;
    }
}

void recordUpperTxSkip(UpperTxPacketDebug_s &_debug,
                       UpperTxSkipReason_e _reason)
{
    ++_debug.skipCount;
    _debug.lastSkipTick = xTaskGetTickCount();
    _debug.lastSkipReason = _reason;
    _debug.lastSendResult = -1;
    _debug.pending = false;
}

void recordUpperTxPrepareSkip(UpperTxPacketDebug_s &_debug,
                              UpperTxSkipReason_e _reason,
                              uint8_t _robotId = 0U,
                              uint8_t _radarInfo = 0U)
{
    const uint32_t now = xTaskGetTickCount();
    if (_debug.lastPrepareSkipReason != _reason ||
        (_debug.lastPrepareSkipTick == 0U ||
         (now - _debug.lastPrepareSkipTick) >=
                 pdMS_TO_TICKS(RADIO_MODE_USB_TX_PERIOD_MS))) {
        ++_debug.prepareSkipCount;
    }
    _debug.lastPrepareSkipTick = now;
    _debug.lastPrepareSkipReason = _reason;
    _debug.lastRobotId = _robotId;
    _debug.lastRadarInfo = _radarInfo;
    _debug.expectedPeriodMs = RADIO_MODE_USB_TX_PERIOD_MS;
    _debug.pending = false;
}

void enqueueUpperTxFrame(UpperTxPacketSlot_e _slot, const uint8_t *_buf,
                         uint16_t _len, uint32_t _expectedPeriodMs)
{
    auto &pending = upperTxPendingSlotFor(_slot);
    auto &debug = upperTxDebugFor(_slot);
    const uint32_t now = xTaskGetTickCount();
    if (pending.pending) {
        ++debug.overwriteCount;
    }
    pending.len = _len;
    pending.expectedPeriodMs = _expectedPeriodMs;
    pending.pending = true;
    std::fill(pending.bytes.begin(), pending.bytes.end(), 0U);
    if (_len > 0U) {
        const size_t copyLen = std::min<size_t>(_len, pending.bytes.size());
        std::memcpy(pending.bytes.data(), _buf, copyLen);
    }

    ++debug.enqueueCount;
    debug.lastEnqueueTick = now;
    debug.expectedPeriodMs = _expectedPeriodMs;
    debug.pending = true;
    debug.lastSkipReason = UpperTxSkipReason_e::NONE;
    copyUpperTxBytes(debug, _buf, _len);
}

void flushUpperTxFrame()
{
    constexpr size_t slotCount = static_cast<size_t>(UpperTxPacketSlot_e::COUNT);
    for (size_t offset = 0U; offset < slotCount; ++offset) {
        const size_t index = (nextUpperTxFlushIndex + offset) % slotCount;
        auto &pending = upperTxPendingSlots[index];
        if (!pending.pending) {
            continue;
        }

        auto &debug = upperTxDebugFor(
                static_cast<UpperTxPacketSlot_e>(index));
        recordUpperTxAttempt(debug, pending.bytes.data(), pending.len,
                             pending.expectedPeriodMs);
        const int8_t result = Usb::instance().send(pending.bytes.data(),
                                                   pending.len);
        recordUpperTxResult(debug, result);
        if (result == 0) {
            pending.pending = false;
            nextUpperTxFlushIndex = (index + 1U) % slotCount;
        } else {
            nextUpperTxFlushIndex = index;
        }
        return;
    }
}

void recordRadioModeFields(UpperTxPacketDebug_s &_debug,
                           const RadioModeTxPacket::ProtoData_s &_mode)
{
    _debug.lastRobotId = _mode.robotId;
    _debug.lastTeam = _mode.team;
    _debug.lastJamLevel = _mode.jamLevel;
    _debug.lastRadarInfo = _mode.radarInfo;
    _debug.lastValidMask = 0U;
}

void recordRadarConfigFields(UpperTxPacketDebug_s &_debug,
                             const RadarConfigTxPacket::ProtoData_s &_config)
{
    _debug.lastRobotId = _config.robotId;
    _debug.lastTeam = _config.team;
    _debug.lastJamLevel = _config.jamLevel;
    _debug.lastRadarInfo = _config.radarInfo;
    _debug.lastValidMask = _config.validMask;
}

bool refereeRadarSenderId(const RefereeSnapshot_s &_snapshot,
                          uint16_t &_senderId)
{
    if (!_snapshot.available) {
        return false;
    }
    _senderId = _snapshot.data.gameRobotStatus.robotId;
    return isRadarSenderId(_senderId);
}

void recordRefereeReject(uint8_t _packetType, uint16_t _cmdId,
                         RefereeTxError_e _error, bool _drop = true)
{
    ++refereeBridgeStatus.rejectedCount;
    refereeBridgeStatus.lastPacketType = _packetType;
    refereeBridgeStatus.lastCmdId = _cmdId;
    refereeBridgeStatus.lastError = _error;
    if (_drop) {
        ++refereeBridgeStatus.dropCount;
    }
    if (_error == RefereeTxError_e::RATE_LIMITED) {
        ++refereeBridgeStatus.rateLimitedCount;
    } else if (_error == RefereeTxError_e::UART_BUSY_OR_WRITE_FAILED) {
        ++refereeBridgeStatus.serialWriteErrorCount;
    }
}

void recordRefereeTxSuccess(uint8_t _packetType, uint16_t _cmdId,
                            uint32_t _acceptedTick)
{
    ++refereeBridgeStatus.acceptedCount;
    ++refereeBridgeStatus.txCount;
    refereeBridgeStatus.lastPacketType = _packetType;
    refereeBridgeStatus.lastCmdId = _cmdId;
    refereeBridgeStatus.lastError = RefereeTxError_e::NONE;
    const uint32_t now = xTaskGetTickCount();
    const uint32_t latency = _acceptedTick == 0U ? 0U : now - _acceptedTick;
    refereeBridgeStatus.lastTxLatencyMs = static_cast<uint16_t>(
            std::min<uint32_t>(latency, 0xFFFFU));
}

bool sendRefereeDataGuarded(uint16_t _cmdId, uint8_t *_data, uint16_t _len,
                            uint8_t _sourcePacketType = REFEREE::SOF,
                            uint32_t _acceptedTick = 0U,
                            bool _dropOnRateLimit = false)
{
    if (!referee) {
        recordRefereeReject(_sourcePacketType, _cmdId,
                            RefereeTxError_e::NO_REFEREE);
        return false;
    }

    const uint32_t now = xTaskGetTickCount();
    if ((now - lastRefereeTxTick) < pdMS_TO_TICKS(REFEREE_TX_GUARD_MS)) {
        if (_dropOnRateLimit) {
            recordRefereeReject(_sourcePacketType, _cmdId,
                                RefereeTxError_e::RATE_LIMITED);
        } else {
            ++refereeBridgeStatus.rateLimitedCount;
        }
        return false;
    }

    const uint16_t sentLen = referee->transmitter.sendData(_cmdId, _data, _len);
    if (sentLen == 0U) {
        recordRefereeReject(_sourcePacketType, _cmdId,
                            RefereeTxError_e::UART_BUSY_OR_WRITE_FAILED);
        return false;
    }

    lastRefereeTxTick = now;
    recordRefereeTxSuccess(_sourcePacketType, _cmdId, _acceptedTick);
    return true;
}

bool sendRawRefereeFrameGuarded(const RefereeRawFrame_s &_frame,
                                uint32_t _acceptedTick)
{
    const uint16_t cmdId =
            REFEREE::rawFrameCmdId(_frame.bytes.data(), _frame.len);
    if (!referee) {
        recordRefereeReject(REFEREE::SOF, cmdId,
                            RefereeTxError_e::NO_REFEREE);
        return false;
    }
    if (!REFEREE::validateRawFrame(_frame.bytes.data(), _frame.len)) {
        recordRefereeReject(REFEREE::SOF, cmdId,
                            RefereeTxError_e::INVALID_FRAME);
        return false;
    }

    const uint32_t now = xTaskGetTickCount();
    if ((now - lastRefereeTxTick) < pdMS_TO_TICKS(REFEREE_TX_GUARD_MS)) {
        recordRefereeReject(REFEREE::SOF, cmdId,
                            RefereeTxError_e::RATE_LIMITED);
        return false;
    }

    const uint16_t sentLen =
            referee->transmitter.sendRawFrame(_frame.bytes.data(), _frame.len);
    if (sentLen == 0U) {
        recordRefereeReject(REFEREE::SOF, cmdId,
                            RefereeTxError_e::UART_BUSY_OR_WRITE_FAILED);
        return false;
    }

    lastRefereeTxTick = now;
    recordRefereeTxSuccess(REFEREE::SOF, cmdId, _acceptedTick);
    return true;
}

uint32_t nextOwnJammingKeySeed(uint16_t _senderId, uint8_t _radarInfo)
{
    uint32_t seed = ownJammingKeySeed;
    seed ^= xTaskGetTickCount();
    seed ^= static_cast<uint32_t>(_senderId) << 16U;
    seed ^= static_cast<uint32_t>(_radarInfo) << 24U;
    seed ^= ++ownJammingKeyGenerationCount * 0x9E3779B9U;
    seed ^= static_cast<uint32_t>(reinterpret_cast<std::uintptr_t>(&seed));
    ownJammingKeySeed = mixOwnJammingKeySeed(seed);
    return ownJammingKeySeed;
}

void updateRadioModeFromReferee(RadioLink &_radioLink,
                                const RefereeSnapshot_s &_referee)
{
    uint16_t senderId = 0U;
    if (!refereeRadarSenderId(_referee, senderId)) {
        const auto reason = _referee.available ?
                UpperTxSkipReason_e::NOT_RADAR_SENDER :
                UpperTxSkipReason_e::NO_REFEREE;
        const uint8_t robotId = _referee.available ?
                _referee.data.gameRobotStatus.robotId :
                0U;
        recordUpperTxPrepareSkip(DebugData::upperTx.radioMode, reason,
                                 robotId, 0U);
        return;
    }
    if (!_referee.hasReceived(REFEREE::CmdId_e::RADAR_AUTONOMOUS_SYN)) {
        recordUpperTxPrepareSkip(DebugData::upperTx.radioMode,
                                 UpperTxSkipReason_e::MISSING_RADAR_INFO,
                                 static_cast<uint8_t>(senderId), 0U);
        return;
    }

    const uint8_t radarInfo = _referee.data.radarInfo.radarInfo;
    _radioLink.setData() = RadioModeTxPacket::fromRefereeData(
            static_cast<uint8_t>(senderId), radarInfo);
    recordRadioModeFields(DebugData::upperTx.radioMode, _radioLink.setData());
    DebugData::upperTx.radioMode.lastPrepareSkipReason =
            UpperTxSkipReason_e::NONE;
}

void updateRadarFeedbackFromReferee(RadarLink &_radarLink,
                                    const RefereeSnapshot_s &_referee)
{
    if (!_referee.available) {
        return;
    }
    _radarLink.setData() = makeRadarFeedbackFromReferee(
            _referee.data, _referee.receivedMask);
}

void updateRadarConfigFromReferee(RadarConfigLink &_configLink,
                                  const RefereeSnapshot_s &_referee)
{
    if (!_referee.available) {
        return;
    }
    _configLink.setData() = makeRadarConfigFromReferee(
            _referee.data, _referee.receivedMask, radarConfigSeq++);
}

void updateRefereeStatusLink(RefereeStatusLink &_statusLink)
{
    _statusLink.setData() = makeRefereeStatusPacket(
            refereeBridgeStatus, refereeStatusSeq++, static_cast<bool>(referee));
}

bool radioInfoPositionStableForMap(
        const RadioInfoWaveRxPacket::ProtoData_s &_info,
        uint32_t _updateCount, uint32_t _lastTick, uint32_t _now)
{
    const bool recent =
            _updateCount != 0U &&
            (_now - _lastTick) <= pdMS_TO_TICKS(RADIO_INFO_RX_TIMEOUT_MS);
    if (!recent || !radioInfoPositionValid(_info)) {
        radioPositionConsecutiveValidUpdates = 0U;
        radioPositionObservedUpdateCount = _updateCount;
        radioPositionObservedTick = _lastTick;
        return false;
    }

    if (_updateCount != radioPositionObservedUpdateCount) {
        const bool continuous =
                radioPositionConsecutiveValidUpdates != 0U &&
                (_lastTick - radioPositionObservedTick) <=
                        pdMS_TO_TICKS(RADIO_INFO_RX_TIMEOUT_MS);
        radioPositionConsecutiveValidUpdates =
                continuous ? radioPositionConsecutiveValidUpdates + 1U : 1U;
        radioPositionObservedUpdateCount = _updateCount;
        radioPositionObservedTick = _lastTick;
    }

    return radioInfoPositionStable(_info,
                                   radioPositionConsecutiveValidUpdates);
}

void forwardRadarMapToClientsViaReferee(RadarLink &_radarLink,
                                        RadioLink &_radioLink,
                                        const RefereeSnapshot_s &_referee)
{
    const uint32_t now = xTaskGetTickCount();
    if ((now - lastRadarMapTxTick) < pdMS_TO_TICKS(RADAR_MAP_TX_PERIOD_MS)) {
        return;
    }

    uint16_t senderId = 0U;
    if (!refereeRadarSenderId(_referee, senderId)) {
        return;
    }

    const bool radarOnline = _radarLink.onlineWithin(RADAR_LINK_RX_TIMEOUT_MS);
    uint32_t infoWaveUpdateCount = 0U;
    uint32_t infoWaveLastTick = 0U;
    const bool radioRecent =
            _radioLink.snapshotInfoWave(radioInfoWaveScratch,
                                        infoWaveUpdateCount,
                                        infoWaveLastTick) &&
            infoWaveUpdateCount != 0U &&
            (now - infoWaveLastTick) <=
                    pdMS_TO_TICKS(RADIO_INFO_RX_TIMEOUT_MS);
    const bool preferRadio =
            radioRecent &&
            radioInfoPositionStableForMap(
                    radioInfoWaveScratch, infoWaveUpdateCount, infoWaveLastTick,
                    now);

    if (!radioRecent) {
        static_cast<void>(radioInfoPositionStableForMap(
                radioInfoWaveScratch, infoWaveUpdateCount, infoWaveLastTick,
                now));
    }

    if (!radarOnline && !preferRadio) {
        return;
    }

    auto map = radarOnline ? makeRadarMapRobotData(_radarLink.data()) :
                             REFEREE::MapRobotData_s{};
    if (radioRecent) {
        applyRadioPositionFusion(map, radioInfoWaveScratch, preferRadio);
    }
    // 0x0305 is the protocol-defined radar mini-map packet.
    // The radar sends it to the referee system, which then forwards it to all
    // friendly operator clients. No per-client receiverId is required here.
    if (!sendRefereeDataGuarded(
                static_cast<uint16_t>(
                        REFEREE::CmdId_e::RADAR_TARGET_POSITIONX),
                reinterpret_cast<uint8_t *>(&map), sizeof(map))) {
        return;
    }
    lastRadarMapTxTick = now;
}

void forwardRadarAutonomousToReferee(RadarLink &_radarLink,
                                     RadioLink &_radioLink,
                                     const RefereeSnapshot_s &_referee)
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
    radioAutonomousCmdScratch = {};
    uint32_t radioKeyUpdateCount = 0U;
    const bool radioCmdSnapshotValid =
            _radioLink.snapshotRadarAutonomousCmd(radioAutonomousCmdScratch,
                                                  radioKeyUpdateCount);
    const bool radioCmdAvailable =
            radioCmdSnapshotValid && radioKeyUpdateCount != 0U &&
            isValidRadarAutonomousPasswordCommand(radioAutonomousCmdScratch);
    const bool decodedRadioPasswordChanged =
            !decodedRadioPasswordForwarded ||
            !sameOpponentJammingKey(radioAutonomousCmdScratch,
                                    lastDecodedRadioPasswordCmd) ||
            radioAutonomousCmdScratch.passwordCmd !=
                    lastDecodedRadioPasswordCmd.passwordCmd;
    const bool decodedRadioPasswordForwardDue =
            radioCmdAvailable &&
            (!decodedRadioPasswordForwarded || decodedRadioPasswordChanged ||
             (now - lastDecodedRadioPasswordForwardTick) >=
                     pdMS_TO_TICKS(DECODED_RADIO_PASSWORD_FORWARD_PERIOD_MS));

    uint16_t senderId = 0U;
    if (!refereeRadarSenderId(_referee, senderId)) {
        return;
    }

    uint8_t radarInfo = 0U;
    bool ownKeyUpdateDue = false;
    if (_referee.hasReceived(REFEREE::CmdId_e::RADAR_AUTONOMOUS_SYN)) {
        radarInfo = _referee.data.radarInfo.radarInfo;
        ownKeyUpdateDue = shouldSendOwnJammingKeyUpdate(
                ownJammingKeySent, lastOwnJammingKeyJamLevel, radarInfo);
    }

    if (!radarCmdChanged && !decodedRadioPasswordForwardDue && !ownKeyUpdateDue) {
        return;
    }

    radarAutonomousRadarScratch = {};
    radarAutonomousRadarScratch.radarCmd =
            radarCmdChanged ? radar.radarCmd : lastRadarCmd;

    radarAutonomousCmdScratch = {};
    bool includeRadioPasswordCommand = false;
    uint8_t sourcePacketType = PcRxPacket::ID;
    radioAutonomousCmdForSendScratch = {};
    if (ownKeyUpdateDue) {
        const auto ownKey = makeOwnJammingKeyFromSeed(
                nextOwnJammingKeySeed(senderId, radarInfo));
        radarAutonomousCmdScratch = makeOwnJammingKeyUpdateCmd(
                radarAutonomousRadarScratch, ownKey);
    } else {
        radarAutonomousCmdScratch =
                makeRadarAutonomousCmd(radarAutonomousRadarScratch);
        if (decodedRadioPasswordForwardDue) {
            radioAutonomousCmdForSendScratch = radioAutonomousCmdScratch;
            if (isValidOwnJammingKeyUpdate(radioAutonomousCmdScratch)) {
                includeRadioPasswordCommand = true;
                sourcePacketType = RadioJammingKeyRxPacket::ID;
                radarAutonomousCmdScratch = makeRadarAutonomousCmd(
                        radarAutonomousRadarScratch,
                        radioAutonomousCmdScratch, true);
            } else {
                if (isValidOpponentJammingKey(radioAutonomousCmdScratch)) {
                    includeRadioPasswordCommand = true;
                    sourcePacketType = RadioJammingKeyRxPacket::ID;
                    radarAutonomousCmdScratch = makeOpponentJammingKeyVerifyCmd(
                            radarAutonomousRadarScratch,
                            radioAutonomousCmdScratch);
                }
            }
        }
        if (!radarCmdChanged && !includeRadioPasswordCommand) {
            return;
        }
    }

    robotInteractionScratch = {};
    robotInteractionScratch.dataCmdId = REFEREE::RADAR_AUTONOMOUS_CMD_ID;
    robotInteractionScratch.senderId = senderId;
    robotInteractionScratch.receiverId = REFEREE::REFEREE_SERVER_ID;
    std::memcpy(robotInteractionScratch.userData, &radarAutonomousCmdScratch,
                sizeof(radarAutonomousCmdScratch));
    if (!sendRefereeDataGuarded(
                static_cast<uint16_t>(
                        REFEREE::CmdId_e::ROBOT_INTERACTION_DATA),
                reinterpret_cast<uint8_t *>(&robotInteractionScratch),
                robotInteractionDataLen<REFEREE::RadarAutonomousCmd_s>(),
                sourcePacketType, now)) {
        return;
    }
    if (radarCmdChanged) {
        lastRadarCmd = radar.radarCmd;
        radarCmdSent = true;
    }
    if (includeRadioPasswordCommand) {
        lastDecodedRadioPasswordCmd = radioAutonomousCmdScratch;
        lastDecodedRadioPasswordForwardTick = now;
        decodedRadioPasswordForwarded = true;
    }
    if (ownKeyUpdateDue) {
        ownJammingKeySent = true;
        lastOwnJammingKeyJamLevel = radarInfoJamLevel(radarInfo);
    }
    lastRadarAutonomousTxTick = now;
}

void forwardRadioInfoToReferee(RadioLink &_radioLink,
                               const RefereeSnapshot_s &_referee)
{
    const uint32_t now = xTaskGetTickCount();
    if ((now - lastRadioInfoRelayTxTick) <
        pdMS_TO_TICKS(RADIO_INFO_RELAY_TX_PERIOD_MS)) {
        return;
    }
    uint32_t infoWaveUpdateCount = 0U;
    uint32_t infoWaveLastTick = 0U;
    radioInfoWaveScratch = {};
    if (!_radioLink.snapshotInfoWave(radioInfoWaveScratch, infoWaveUpdateCount,
                                     infoWaveLastTick) ||
        infoWaveUpdateCount == 0U) {
        return;
    }
    if ((now - infoWaveLastTick) > pdMS_TO_TICKS(RADIO_INFO_RX_TIMEOUT_MS)) {
        return;
    }

    uint16_t senderId = 0U;
    if (!refereeRadarSenderId(_referee, senderId)) {
        return;
    }

    radioInfoRelayScratch = makeRadioInfoRelayData(radioInfoWaveScratch);
    const RadioInfoRelayData_s emptyRelay{};
    if (std::memcmp(&radioInfoRelayScratch, &emptyRelay,
                    sizeof(radioInfoRelayScratch)) == 0) {
        return;
    }

    const auto &receivers = friendlyRobotReceiversForRadar(senderId);
    const uint16_t receiverId = receivers[nextRadioInfoReceiverIndex];
    robotInteractionScratch = {};
    robotInteractionScratch.dataCmdId = RADIO_INFO_RELAY_CMD_ID;
    robotInteractionScratch.senderId = senderId;
    robotInteractionScratch.receiverId = receiverId;
    std::memcpy(robotInteractionScratch.userData, &radioInfoRelayScratch,
                sizeof(radioInfoRelayScratch));
    if (!sendRefereeDataGuarded(
                static_cast<uint16_t>(
                        REFEREE::CmdId_e::ROBOT_INTERACTION_DATA),
                reinterpret_cast<uint8_t *>(&robotInteractionScratch),
                robotInteractionDataLen<RadioInfoRelayData_s>())) {
        return;
    }
    nextRadioInfoReceiverIndex =
            (nextRadioInfoReceiverIndex + 1U) % FRIENDLY_ROBOT_RECEIVER_COUNT;
    lastRadioInfoRelayTxTick = now;
}

void forwardRawRefereeFrameToReferee(RadioLink &_radioLink)
{
    uint32_t updateCount = 0U;
    if (!_radioLink.snapshotRawRefereeFrame(rawRefereeForwardScratch,
                                            updateCount) ||
        updateCount == lastRawRefereeFrameSentUpdateCount) {
        return;
    }

    if (!sendRawRefereeFrameGuarded(rawRefereeForwardScratch, 0U)) {
        return;
    }

    lastRawRefereeFrameSentUpdateCount = updateCount;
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

    enqueueUpperTxFrame(UpperTxPacketSlot_e::RADAR_FEEDBACK, _buf, _len,
                        RADAR_FEEDBACK_USB_TX_PERIOD_MS);
    txState = LinkState_e::ONLINE;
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
                if (xQueueSend(this->queue_, frame.bytes, 0) !=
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
    RadioInfoWaveRxPacket::ProtoData_s data{};
    uint32_t updateCount = 0U;
    uint32_t lastTick = 0U;
    return snapshotInfoWave(data, updateCount, lastTick) &&
           (xTaskGetTickCount() - lastTick) <= pdMS_TO_TICKS(_timeoutMs);
}

bool RadioLink::snapshotRadarAutonomousCmd(
        REFEREE::RadarAutonomousCmd_s &_data,
        uint32_t &_updateCount) const
{
    taskENTER_CRITICAL();
    _data = radarAutonomousCmdData_;
    _updateCount = radarAutonomousCmdUpdateCount_;
    taskEXIT_CRITICAL();
    return _updateCount != 0U;
}

bool RadioLink::snapshotInfoWave(RadioInfoWaveRxPacket::ProtoData_s &_data,
                                 uint32_t &_updateCount,
                                 uint32_t &_lastTick) const
{
    taskENTER_CRITICAL();
    _data = infoWaveData_;
    _updateCount = infoWaveUpdateCount_;
    _lastTick = lastInfoWaveTick_;
    taskEXIT_CRITICAL();
    return _lastTick != 0U;
}

bool RadioLink::snapshotRawRefereeFrame(RefereeRawFrame_s &_frame,
                                        uint32_t &_updateCount) const
{
    taskENTER_CRITICAL();
    _frame = rawRefereeFrame_;
    _updateCount = rawRefereeFrameUpdateCount_;
    taskEXIT_CRITICAL();
    return _updateCount != 0U;
}

bool RadioLink::consumeRadarAutonomousCmdUpdate(
        REFEREE::RadarAutonomousCmd_s &_data)
{
    taskENTER_CRITICAL();
    if (consumedRadarAutonomousCmdUpdateCount_ ==
        radarAutonomousCmdUpdateCount_) {
        taskEXIT_CRITICAL();
        return false;
    }
    _data = radarAutonomousCmdData_;
    consumedRadarAutonomousCmdUpdateCount_ =
            radarAutonomousCmdUpdateCount_;
    taskEXIT_CRITICAL();
    return true;
}

bool RadioLink::consumeRawRefereeFrame(RefereeRawFrame_s &_frame)
{
    taskENTER_CRITICAL();
    if (consumedRawRefereeFrameUpdateCount_ == rawRefereeFrameUpdateCount_) {
        taskEXIT_CRITICAL();
        return false;
    }
    _frame = rawRefereeFrame_;
    consumedRawRefereeFrameUpdateCount_ = rawRefereeFrameUpdateCount_;
    taskEXIT_CRITICAL();
    return true;
}

void RadioLink::transmit(uint8_t *_buf, uint16_t _len)
{
    copyUpperTxBytes(DebugData::upperTx.radioMode, _buf, _len);
    DebugData::upperTx.radioMode.expectedPeriodMs =
            RADIO_MODE_USB_TX_PERIOD_MS;
    if (_len == RadioModeTxPacket::LEN) {
        RadioModeTxPacket::Data_u frame{};
        std::memcpy(frame.bytes, _buf, sizeof(frame.bytes));
        RadioModeTxPacket::ProtoData_s mode{};
        RadioModeTxPacket::decompress(frame, mode);
        recordRadioModeFields(DebugData::upperTx.radioMode, mode);
        if (!shouldTransmitRadioMode(mode)) {
            const auto reason = mode.robotId == 0U ?
                    UpperTxSkipReason_e::INVALID_ROBOT_ID :
                    UpperTxSkipReason_e::NOT_RADAR_SENDER;
            recordUpperTxSkip(DebugData::upperTx.radioMode, reason);
            return;
        }
        DebugData::radioModeTx = mode;
    } else {
        recordUpperTxSkip(DebugData::upperTx.radioMode,
                          UpperTxSkipReason_e::FILTERED_BEFORE_SEND);
        return;
    }

    enqueueUpperTxFrame(UpperTxPacketSlot_e::RADIO_MODE, _buf, _len,
                        RADIO_MODE_USB_TX_PERIOD_MS);
    txState = LinkState_e::ONLINE;
}

RadarConfigLink::RadarConfigLink(float _txFreqHz)
        : TxPacket<RadarConfigTxPacket>(_txFreqHz)
{
}

void RadarConfigLink::transmit(uint8_t *_buf, uint16_t _len)
{
    if (_len == RadarConfigTxPacket::LEN) {
        RadarConfigTxPacket::Data_u frame{};
        std::memcpy(frame.bytes, _buf, sizeof(frame.bytes));
        RadarConfigTxPacket::decompress(frame, DebugData::radarConfigTx);
        recordRadarConfigFields(DebugData::upperTx.radarConfig,
                                DebugData::radarConfigTx);
    }

    enqueueUpperTxFrame(UpperTxPacketSlot_e::RADAR_CONFIG, _buf, _len,
                        RADAR_CONFIG_USB_TX_PERIOD_MS);
    txState = LinkState_e::ONLINE;
}

RefereeStatusLink::RefereeStatusLink(float _txFreqHz)
        : TxPacket<RefereeStatusTxPacket>(_txFreqHz)
{
}

void RefereeStatusLink::transmit(uint8_t *_buf, uint16_t _len)
{
    if (_len == RefereeStatusTxPacket::LEN) {
        RefereeStatusTxPacket::Data_u frame{};
        std::memcpy(frame.bytes, _buf, sizeof(frame.bytes));
        RefereeStatusTxPacket::decompress(frame, DebugData::refereeStatusTx);
    }

    enqueueUpperTxFrame(UpperTxPacketSlot_e::REFEREE_STATUS, _buf, _len,
                        REFEREE_STATUS_USB_TX_PERIOD_MS);
    txState = LinkState_e::ONLINE;
}

void RadioLink::registerCallback()
{
    Usb::instance().registerCallback([this](uint8_t *_buf, uint16_t _len) {
        const bool maybeRawRefereeFrame =
                rawRefereeAssembler_.active() ||
                (_len > 0U && _buf[0] == REFEREE::SOF);
        for (uint16_t i = 0; i < _len; ++i) {
            if (maybeRawRefereeFrame) {
                if (rawRefereeAssembler_.push(_buf[i], rxRawFrame_)) {
                    recordRawRefereeFrame(rxRawFrame_);
                    taskENTER_CRITICAL();
                    rawRefereeFrame_ = rxRawFrame_;
                    ++rawRefereeFrameUpdateCount_;
                    taskEXIT_CRITICAL();
                } else if (rawRefereeAssembler_.lastRejected()) {
                    ++DebugData::usbRxRaw.rawRefereeRejectCount;
                    recordRefereeReject(REFEREE::SOF, 0U,
                                        RefereeTxError_e::INVALID_FRAME);
                }
            }
            if (radarAutonomousCmdAssembler_.push(_buf[i], rxKeyFrame_)) {
                recordRadioJammingKeyFrame(rxKeyFrame_);
                RadioJammingKeyRxPacket::decompress(rxKeyFrame_,
                                                    rxParsedCmd_);
                if (isValidRadarAutonomousPasswordCommand(rxParsedCmd_)) {
                    taskENTER_CRITICAL();
                    radarAutonomousCmdData_ = rxParsedCmd_;
                    ++radarAutonomousCmdUpdateCount_;
                    taskEXIT_CRITICAL();
                    DebugData::radarAutonomousCmdRx = rxParsedCmd_;
                } else {
                    ++DebugData::usbRxRaw.radioJammingKeyRejectCount;
                }
            } else if (radarAutonomousCmdAssembler_.lastRejected()) {
                ++DebugData::usbRxRaw.radioJammingKeyRejectCount;
            }
            if (infoWaveAssembler_.push(_buf[i], rxInfoFrame_)) {
                recordRadioInfoWaveFrame(rxInfoFrame_);
                RadioInfoWaveRxPacket::decompress(rxInfoFrame_,
                                                  rxParsedInfo_);
                const uint32_t now = xTaskGetTickCount();
                taskENTER_CRITICAL();
                infoWaveData_ = rxParsedInfo_;
                lastInfoWaveTick_ = now;
                ++infoWaveUpdateCount_;
                taskEXIT_CRITICAL();
                DebugData::radioInfoWaveRx = rxParsedInfo_;
            } else if (infoWaveAssembler_.lastRejected()) {
                ++DebugData::usbRxRaw.radioInfoWaveRejectCount;
            }
        }
    });
}

void RadarReferee::update()
{
    makeRefereeSnapshot(refereeSnapshot);
    flushUpperTxFrame();
    updateRadarFeedbackFromReferee(radarLink, refereeSnapshot);
    updateRadarConfigFromReferee(radarConfigLink, refereeSnapshot);
    updateRadioModeFromReferee(radioLink, refereeSnapshot);
    forwardRadarMapToClientsViaReferee(radarLink, radioLink, refereeSnapshot);
    forwardRadarAutonomousToReferee(radarLink, radioLink, refereeSnapshot);
    forwardRadioInfoToReferee(radioLink, refereeSnapshot);
    forwardRawRefereeFrameToReferee(radioLink);
    updateRefereeStatusLink(refereeStatusLink);
}
