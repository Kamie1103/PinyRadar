#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "RadarPacketImpl.hpp"
#include "RadioPacketImpl.hpp"
#include "PacketStreamAssembler.hpp"
#include "Referee.hpp"
#include "RefereeProt.hpp"
#include "RxPacket.hpp"
#include "TxPacket.hpp"

namespace RADAR_REFEREE {

inline constexpr uint16_t RADIO_INFO_RELAY_CMD_ID = 0x0200U;
inline constexpr size_t FRIENDLY_ROBOT_RECEIVER_COUNT = 7U;
inline constexpr size_t USB_RAW_DEBUG_BYTES = 128U;
inline constexpr size_t UPPER_TX_DEBUG_BYTES = 64U;
inline constexpr size_t OWN_JAMMING_KEY_LEN = 6U;
inline constexpr uint8_t OWN_JAMMING_KEY_UPDATE_CMD = 0x01U;
inline constexpr uint8_t OPPONENT_JAMMING_KEY_VERIFY_CMD = 0x02U;
inline constexpr uint8_t RADAR_INFO_JAM_LEVEL_SHIFT = 3U;
inline constexpr uint8_t RADAR_INFO_JAM_LEVEL_MASK = 0x03U;
inline constexpr uint8_t RADAR_INFO_KEY_UPDATE_ALLOWED = 1U << 5U;
inline constexpr uint16_t RADAR_CONFIG_VALID_ROBOT_ID = 0x0001U;
inline constexpr uint16_t RADAR_CONFIG_VALID_TEAM = 0x0002U;
inline constexpr uint16_t RADAR_CONFIG_VALID_JAM_LEVEL = 0x0004U;
inline constexpr uint16_t RADAR_CONFIG_VALID_RADAR_INFO = 0x0008U;
inline constexpr uint16_t RADAR_CONFIG_VALID_GAME_STATUS = 0x0010U;
inline constexpr uint32_t OPPONENT_KEY_DUPLICATE_WINDOW_MS = 10000U;
inline constexpr uint32_t DECODED_RADIO_PASSWORD_FORWARD_PERIOD_MS = 5000U;
inline constexpr uint32_t RADIO_INFO_POSITION_STABLE_MIN_UPDATES = 2U;
inline constexpr std::array<uint16_t, FRIENDLY_ROBOT_RECEIVER_COUNT>
        RED_FRIENDLY_ROBOT_RECEIVERS = { 1U, 2U, 3U, 4U, 5U, 6U, 7U };
inline constexpr std::array<uint16_t, FRIENDLY_ROBOT_RECEIVER_COUNT>
        BLUE_FRIENDLY_ROBOT_RECEIVERS = { 101U, 102U, 103U, 104U, 105U, 106U, 107U };

enum class UpperTxSkipReason_e : uint8_t {
    NONE = 0U,
    NO_REFEREE = 1U,
    INVALID_ROBOT_ID = 2U,
    NOT_RADAR_SENDER = 3U,
    MISSING_RADAR_INFO = 4U,
    FILTERED_BEFORE_SEND = 5U,
};

inline constexpr bool isRadarSenderId(uint16_t _senderId)
{
    return _senderId == 9U || _senderId == 109U;
}

inline constexpr bool shouldTransmitRadioMode(
        const RadioModeTxPacket::ProtoData_s &_mode)
{
    return isRadarSenderId(_mode.robotId);
}

inline constexpr bool isAsciiAlnum(uint8_t _byte)
{
    return (_byte >= '0' && _byte <= '9') ||
           (_byte >= 'A' && _byte <= 'Z') ||
           (_byte >= 'a' && _byte <= 'z');
}

inline constexpr bool hasValidJammingKeyPasswordBytes(
        const REFEREE::RadarAutonomousCmd_s &_cmd)
{
    return isAsciiAlnum(_cmd.password1) && isAsciiAlnum(_cmd.password2) &&
           isAsciiAlnum(_cmd.password3) && isAsciiAlnum(_cmd.password4) &&
           isAsciiAlnum(_cmd.password5) && isAsciiAlnum(_cmd.password6);
}

inline constexpr bool isValidOwnJammingKeyUpdate(
        const REFEREE::RadarAutonomousCmd_s &_cmd)
{
    return _cmd.passwordCmd == OWN_JAMMING_KEY_UPDATE_CMD &&
           hasValidJammingKeyPasswordBytes(_cmd);
}

inline constexpr bool isValidOpponentJammingKey(
        const REFEREE::RadarAutonomousCmd_s &_cmd)
{
    return _cmd.passwordCmd == OPPONENT_JAMMING_KEY_VERIFY_CMD &&
           hasValidJammingKeyPasswordBytes(_cmd);
}

inline constexpr bool isValidRadarAutonomousPasswordCommand(
        const REFEREE::RadarAutonomousCmd_s &_cmd)
{
    return isValidOwnJammingKeyUpdate(_cmd) ||
           isValidOpponentJammingKey(_cmd);
}

inline constexpr bool sameOpponentJammingKey(
        const REFEREE::RadarAutonomousCmd_s &_lhs,
        const REFEREE::RadarAutonomousCmd_s &_rhs)
{
    return _lhs.password1 == _rhs.password1 &&
           _lhs.password2 == _rhs.password2 &&
           _lhs.password3 == _rhs.password3 &&
           _lhs.password4 == _rhs.password4 &&
           _lhs.password5 == _rhs.password5 &&
           _lhs.password6 == _rhs.password6;
}

class OpponentJammingKeyThrottle {
public:
    bool verificationCooldownActive(uint32_t _nowMs) const
    {
        return hasLastKey_ &&
               (_nowMs - lastAcceptedTickMs_) < OPPONENT_KEY_DUPLICATE_WINDOW_MS;
    }

    uint8_t nextVerificationCmd(
            const REFEREE::RadarAutonomousCmd_s &_key,
            uint32_t _nowMs) const
    {
        if (!isValidOpponentJammingKey(_key)) {
            return 0U;
        }
        if (verificationCooldownActive(_nowMs)) {
            return 0U;
        }
        if (isDuplicate(_key, _nowMs)) {
            return 0U;
        }
        return OPPONENT_JAMMING_KEY_VERIFY_CMD;
    }

    bool isDuplicate(const REFEREE::RadarAutonomousCmd_s &_key,
                     uint32_t _nowMs) const
    {
        return hasLastKey_ && sameOpponentJammingKey(lastKey_, _key) &&
               (_nowMs - lastAcceptedTickMs_) < OPPONENT_KEY_DUPLICATE_WINDOW_MS;
    }

    void rememberVerified(const REFEREE::RadarAutonomousCmd_s &_key,
                          uint32_t _nowMs)
    {
        lastKey_ = _key;
        lastAcceptedTickMs_ = _nowMs;
        hasLastKey_ = true;
    }

    bool accept(const REFEREE::RadarAutonomousCmd_s &_key,
                uint32_t _nowMs)
    {
        if (!isValidOpponentJammingKey(_key)) {
            return false;
        }
        rememberVerified(_key, _nowMs);
        return true;
    }

private:
    REFEREE::RadarAutonomousCmd_s lastKey_{};
    uint32_t lastAcceptedTickMs_ = 0U;
    bool hasLastKey_ = false;
};

inline constexpr uint8_t asciiAlnumFromIndex(uint32_t _index)
{
    _index %= 62U;
    if (_index < 10U) {
        return static_cast<uint8_t>('0' + _index);
    }
    if (_index < 36U) {
        return static_cast<uint8_t>('A' + (_index - 10U));
    }
    return static_cast<uint8_t>('a' + (_index - 36U));
}

inline constexpr uint32_t mixOwnJammingKeySeed(uint32_t _seed)
{
    _seed += 0x9E3779B9U;
    _seed = (_seed ^ (_seed >> 16U)) * 0x85EBCA6BU;
    _seed = (_seed ^ (_seed >> 13U)) * 0xC2B2AE35U;
    return _seed ^ (_seed >> 16U);
}

inline constexpr std::array<uint8_t, OWN_JAMMING_KEY_LEN>
makeOwnJammingKeyFromSeed(uint32_t _seed)
{
    std::array<uint8_t, OWN_JAMMING_KEY_LEN> key{};
    for (size_t i = 0U; i < key.size(); ++i) {
        _seed = mixOwnJammingKeySeed(_seed + static_cast<uint32_t>(i));
        key[i] = asciiAlnumFromIndex(_seed);
    }
    return key;
}

inline constexpr uint8_t radarInfoJamLevel(uint8_t _radarInfo)
{
    return static_cast<uint8_t>(
            (_radarInfo >> RADAR_INFO_JAM_LEVEL_SHIFT) &
            RADAR_INFO_JAM_LEVEL_MASK);
}

inline constexpr bool radarInfoAllowsOwnKeyUpdate(uint8_t _radarInfo)
{
    return (_radarInfo & RADAR_INFO_KEY_UPDATE_ALLOWED) != 0U;
}

inline constexpr bool shouldSendOwnJammingKeyUpdate(
        bool _hasSentOwnKey, uint8_t _lastSentJamLevel, uint8_t _radarInfo)
{
    const uint8_t jamLevel = radarInfoJamLevel(_radarInfo);
    return radarInfoAllowsOwnKeyUpdate(_radarInfo) && jamLevel > 0U &&
           (!_hasSentOwnKey || jamLevel > _lastSentJamLevel);
}

#pragma pack(push, 1)
struct RadioInfoRelayData_s {
    uint16_t opponentHeroX = 0U;
    uint16_t opponentHeroY = 0U;
    uint16_t opponentEngineerX = 0U;
    uint16_t opponentEngineerY = 0U;
    uint16_t opponentInfantry3X = 0U;
    uint16_t opponentInfantry3Y = 0U;
    uint16_t opponentInfantry4X = 0U;
    uint16_t opponentInfantry4Y = 0U;
    uint16_t opponentAerialX = 0U;
    uint16_t opponentAerialY = 0U;
    uint16_t opponentSentryX = 0U;
    uint16_t opponentSentryY = 0U;

    uint16_t opponentHeroHP = 0U;
    uint16_t opponentEngineerHP = 0U;
    uint16_t opponentInfantry3HP = 0U;
    uint16_t opponentInfantry4HP = 0U;
    uint16_t reservedHP = 0U;
    uint16_t opponentSentryHP = 0U;

    uint16_t opponentHeroBulletRemaining = 0U;
    uint16_t opponentInfantry3BulletRemaining = 0U;
    uint16_t opponentInfantry4BulletRemaining = 0U;
    uint16_t opponentAerialBulletRemaining = 0U;
    uint16_t opponentSentryBulletRemaining = 0U;

    uint16_t opponentCoinRemain = 0U;
    uint16_t opponentCumulativeCoin = 0U;
    uint32_t opponentMacroStatus = 0U;

    uint8_t opponentHeroRegenerationBuff = 0U;
    uint16_t opponentHeroHeatCoolingBuff = 0U;
    uint8_t opponentHeroPositiveDefenceBuff = 0U;
    uint8_t opponentHeroNegativeDefenceBuff = 0U;
    uint16_t opponentHeroAttackBuff = 0U;

    uint8_t opponentEngineerRegenerationBuff = 0U;
    uint16_t opponentEngineerHeatCoolingBuff = 0U;
    uint8_t opponentEngineerPositiveDefenceBuff = 0U;
    uint8_t opponentEngineerNegativeDefenceBuff = 0U;
    uint16_t opponentEngineerAttackBuff = 0U;

    uint8_t opponentInfantry3RegenerationBuff = 0U;
    uint16_t opponentInfantry3HeatCoolingBuff = 0U;
    uint8_t opponentInfantry3PositiveDefenceBuff = 0U;
    uint8_t opponentInfantry3NegativeDefenceBuff = 0U;
    uint16_t opponentInfantry3AttackBuff = 0U;

    uint8_t opponentInfantry4RegenerationBuff = 0U;
    uint16_t opponentInfantry4HeatCoolingBuff = 0U;
    uint8_t opponentInfantry4PositiveDefenceBuff = 0U;
    uint8_t opponentInfantry4NegativeDefenceBuff = 0U;
    uint16_t opponentInfantry4AttackBuff = 0U;

    uint8_t opponentSentryRegenerationBuff = 0U;
    uint16_t opponentSentryHeatCoolingBuff = 0U;
    uint8_t opponentSentryPositiveDefenceBuff = 0U;
    uint8_t opponentSentryNegativeDefenceBuff = 0U;
    uint16_t opponentSentryAttackBuff = 0U;
    uint8_t opponentSentryPosture = 0U;
};
#pragma pack(pop)

struct UsbRxRawDebug_s {
    uint32_t lastTick = 0U;
    uint32_t callbackCount = 0U;
    uint32_t totalBytes = 0U;
    uint16_t lastLen = 0U;
    uint16_t copiedLen = 0U;
    uint32_t truncatedCount = 0U;
    std::array<uint8_t, USB_RAW_DEBUG_BYTES> lastBytes{};

    uint32_t radarFrameCount = 0U;
    uint32_t radarRejectCount = 0U;
    std::array<uint8_t, PcRxPacket::LEN> lastRadarFrame{};

    uint32_t radioJammingKeyFrameCount = 0U;
    uint32_t radioJammingKeyRejectCount = 0U;
    std::array<uint8_t, RadioJammingKeyRxPacket::LEN>
            lastRadioJammingKeyFrame{};

    uint32_t radioInfoWaveFrameCount = 0U;
    uint32_t radioInfoWaveRejectCount = 0U;
    std::array<uint8_t, RadioInfoWaveRxPacket::LEN> lastRadioInfoWaveFrame{};

    uint32_t rawRefereeFrameCount = 0U;
    uint32_t rawRefereeRejectCount = 0U;
    uint16_t lastRawRefereeFrameLen = 0U;
    std::array<uint8_t, REFEREE::REFEREE_MAX_RAW_TX_FRAME_LEN>
            lastRawRefereeFrame{};
};

struct UpperTxPacketDebug_s {
    uint32_t lastEnqueueTick = 0U;
    uint32_t lastAttemptTick = 0U;
    uint32_t lastSuccessTick = 0U;
    uint32_t lastFailTick = 0U;
    uint32_t lastSkipTick = 0U;
    uint32_t lastPrepareSkipTick = 0U;
    uint32_t enqueueCount = 0U;
    uint32_t overwriteCount = 0U;
    uint32_t attemptCount = 0U;
    uint32_t successCount = 0U;
    uint32_t failCount = 0U;
    uint32_t skipCount = 0U;
    uint32_t prepareSkipCount = 0U;
    uint32_t expectedPeriodMs = 0U;
    uint32_t lastIntervalMs = 0U;
    uint32_t minIntervalMs = 0U;
    uint32_t maxIntervalMs = 0U;
    uint16_t lastLen = 0U;
    uint16_t copiedLen = 0U;
    int8_t lastSendResult = 0;
    uint8_t lastHeader = 0U;
    uint8_t lastRobotId = 0U;
    uint8_t lastTeam = 0U;
    uint8_t lastJamLevel = 0U;
    uint8_t lastRadarInfo = 0U;
    uint16_t lastValidMask = 0U;
    UpperTxSkipReason_e lastSkipReason = UpperTxSkipReason_e::NONE;
    UpperTxSkipReason_e lastPrepareSkipReason = UpperTxSkipReason_e::NONE;
    bool pending = false;
    std::array<uint8_t, UPPER_TX_DEBUG_BYTES> lastBytes{};
};

struct UpperTxDebug_s {
    UpperTxPacketDebug_s radarFeedback{};
    UpperTxPacketDebug_s radioMode{};
    UpperTxPacketDebug_s radarConfig{};
    UpperTxPacketDebug_s refereeStatus{};
};

static_assert(sizeof(RadioInfoRelayData_s) <=
              sizeof(REFEREE::RobotInteractionData_s::userData));

struct RefereeRawFrame_s {
    uint16_t len = 0U;
    std::array<uint8_t, REFEREE::REFEREE_MAX_RAW_TX_FRAME_LEN> bytes{};
};

class RefereeRawFrameStreamAssembler {
public:
    bool push(uint8_t _byte, RefereeRawFrame_s &_frame)
    {
        lastRejected_ = false;
        if (offset_ == 0U && _byte != REFEREE::SOF) {
            return false;
        }

        if (offset_ >= buffer_.bytes.size()) {
            rejectAndReset();
            return false;
        }

        buffer_.bytes[offset_++] = _byte;
        if (offset_ == sizeof(REFEREE::FrameHeader_s)) {
            if (!Verify_CRC8_Check_Sum(buffer_.bytes.data(),
                                       sizeof(REFEREE::FrameHeader_s))) {
                rejectAndReset();
                return false;
            }
            expectedLen_ = REFEREE::refereeFrameLen(
                    REFEREE::rawFrameDataLen(buffer_.bytes.data(), offset_));
            if (expectedLen_ > buffer_.bytes.size()) {
                rejectAndReset();
                return false;
            }
        }

        if (expectedLen_ == 0U || offset_ < expectedLen_) {
            return false;
        }

        if (!REFEREE::validateRawFrame(buffer_.bytes.data(), expectedLen_)) {
            rejectAndReset();
            return false;
        }

        _frame.len = expectedLen_;
        std::memcpy(_frame.bytes.data(), buffer_.bytes.data(), expectedLen_);
        reset();
        return true;
    }

    void reset()
    {
        offset_ = 0U;
        expectedLen_ = 0U;
    }

    bool lastRejected() const { return lastRejected_; }
    bool active() const { return offset_ != 0U; }

private:
    void rejectAndReset()
    {
        lastRejected_ = true;
        reset();
    }

    RefereeRawFrame_s buffer_{};
    uint16_t offset_ = 0U;
    uint16_t expectedLen_ = 0U;
    bool lastRejected_ = false;
};

template <typename PayloadT> constexpr uint16_t robotInteractionDataLen()
{
    return static_cast<uint16_t>(offsetof(REFEREE::RobotInteractionData_s,
                                         userData) +
                                 sizeof(PayloadT));
}

inline constexpr std::array<uint16_t, FRIENDLY_ROBOT_RECEIVER_COUNT>
friendlyRobotReceiversForRadar(uint16_t _senderId)
{
    return _senderId >= 100U ? BLUE_FRIENDLY_ROBOT_RECEIVERS :
                               RED_FRIENDLY_ROBOT_RECEIVERS;
}

inline REFEREE::MapRobotData_s makeRadarMapRobotData(
        const PcRxPacket::ProtoData_s &_radar)
{
    REFEREE::MapRobotData_s map{};
    map.enemyHeroPositionX = _radar.enemyHeroPositionX;
    map.enemyHeroPositionY = _radar.enemyHeroPositionY;
    map.enemyEngineerPositionX = _radar.enemyEngineerPositionX;
    map.enemyEngineerPositionY = _radar.enemyEngineerPositionY;
    map.enemyInfantry3PositionX = _radar.enemyInfantry3PositionX;
    map.enemyInfantry3PositionY = _radar.enemyInfantry3PositionY;
    map.enemyInfantry4PositionX = _radar.enemyInfantry4PositionX;
    map.enemyInfantry4PositionY = _radar.enemyInfantry4PositionY;
    map.enemyDronePositionX = _radar.enemyDronePositionX;
    map.enemyDronePositionY = _radar.enemyDronePositionY;
    map.enemySentryPositionX = _radar.enemySentryPositionX;
    map.enemySentryPositionY = _radar.enemySentryPositionY;
    map.allyHeroPositionX = _radar.allyHeroPositionX;
    map.allyHeroPositionY = _radar.allyHeroPositionY;
    map.allyEngineerPositionX = _radar.allyEngineerPositionX;
    map.allyEngineerPositionY = _radar.allyEngineerPositionY;
    map.allyInfantry3PositionX = _radar.allyInfantry3PositionX;
    map.allyInfantry3PositionY = _radar.allyInfantry3PositionY;
    map.allyInfantry4PositionX = _radar.allyInfantry4PositionX;
    map.allyInfantry4PositionY = _radar.allyInfantry4PositionY;
    map.allyDronePositionX = _radar.allyDronePositionX;
    map.allyDronePositionY = _radar.allyDronePositionY;
    map.allySentryPositionX = _radar.allySentryPositionX;
    map.allySentryPositionY = _radar.allySentryPositionY;
    return map;
}

inline constexpr bool positionUnavailable(uint16_t _x, uint16_t _y)
{
    return _x == 0U && _y == 0U;
}

inline constexpr bool radioInfoPositionValid(
        const RadioInfoWaveRxPacket::ProtoData_s &_info)
{
    return (_info.validMask & RadioInfoWaveRxPacket::POSITION_VALID) != 0U;
}

inline constexpr bool radioInfoPositionStable(
        const RadioInfoWaveRxPacket::ProtoData_s &_info,
        uint32_t _consecutiveValidUpdates)
{
    return radioInfoPositionValid(_info) &&
           _consecutiveValidUpdates >= RADIO_INFO_POSITION_STABLE_MIN_UPDATES;
}

inline void applyRadioPosition(uint16_t &_mapX, uint16_t &_mapY,
                               uint16_t _radioX, uint16_t _radioY,
                               bool _preferRadio)
{
    if (_preferRadio || positionUnavailable(_mapX, _mapY)) {
        _mapX = _radioX;
        _mapY = _radioY;
    }
}

inline void applyRadioPositionFusion(
        REFEREE::MapRobotData_s &_map,
        const RadioInfoWaveRxPacket::ProtoData_s &_info,
        bool _preferRadio)
{
    if (!radioInfoPositionValid(_info)) {
        return;
    }

    applyRadioPosition(_map.enemyHeroPositionX, _map.enemyHeroPositionY,
                       _info.opponentHeroX, _info.opponentHeroY,
                       _preferRadio);
    applyRadioPosition(_map.enemyEngineerPositionX,
                       _map.enemyEngineerPositionY,
                       _info.opponentEngineerX, _info.opponentEngineerY,
                       _preferRadio);
    applyRadioPosition(_map.enemyInfantry3PositionX,
                       _map.enemyInfantry3PositionY,
                       _info.opponentInfantry3X, _info.opponentInfantry3Y,
                       _preferRadio);
    applyRadioPosition(_map.enemyInfantry4PositionX,
                       _map.enemyInfantry4PositionY,
                       _info.opponentInfantry4X, _info.opponentInfantry4Y,
                       _preferRadio);
    applyRadioPosition(_map.enemyDronePositionX, _map.enemyDronePositionY,
                       _info.opponentAerialX, _info.opponentAerialY,
                       _preferRadio);
    applyRadioPosition(_map.enemySentryPositionX, _map.enemySentryPositionY,
                       _info.opponentSentryX, _info.opponentSentryY,
                       _preferRadio);
}

inline void applyRadioPositionFallback(
        REFEREE::MapRobotData_s &_map,
        const RadioInfoWaveRxPacket::ProtoData_s &_info)
{
    applyRadioPositionFusion(_map, _info, false);
}

inline constexpr bool refereeMaskHasCmd(uint32_t _receivedMask,
                                        REFEREE::CmdId_e _cmdId)
{
    return (_receivedMask & REFEREE::receivedMaskForCmd(_cmdId)) != 0U;
}

inline RadarTxPacket::ProtoData_s makeRadarFeedbackFromReferee(
        const REFEREE::RefereeProt_s &_refereeData, uint32_t _receivedMask)
{
    RadarTxPacket::ProtoData_s feedback{};
    if (refereeMaskHasCmd(_receivedMask, REFEREE::CmdId_e::GAME_STATE)) {
        feedback.stageRemainTime =
                _refereeData.gameStatus.stageRemainTime;
    }
    if (refereeMaskHasCmd(_receivedMask, REFEREE::CmdId_e::GAME_ROBOT_HP)) {
        feedback.ally1RobotHP = _refereeData.gameRobotHP.ally1RobotHP;
        feedback.ally2RobotHP = _refereeData.gameRobotHP.ally2RobotHP;
        feedback.ally3RobotHP = _refereeData.gameRobotHP.ally3RobotHP;
        feedback.ally4RobotHP = _refereeData.gameRobotHP.ally4RobotHP;
        feedback.ally7RobotHP = _refereeData.gameRobotHP.ally7RobotHP;
        feedback.allyOutpostHP = _refereeData.gameRobotHP.allyOutpostHP;
        feedback.allyBaseHP = _refereeData.gameRobotHP.allyBaseHP;
    }
    if (refereeMaskHasCmd(_receivedMask, REFEREE::CmdId_e::DART_COUNTDOWN)) {
        feedback.dartRemainingTime =
                _refereeData.dartRemainingTime.dartRemainingTime;
        feedback.dartIsAttackTarget = static_cast<uint8_t>(
                (_refereeData.dartRemainingTime.dartInfo >> 6U) & 0x07U);
    }
    if (refereeMaskHasCmd(_receivedMask,
                          REFEREE::CmdId_e::RADAR_MARKING_DATA)) {
        const uint16_t mark = _refereeData.radarMarkData.markProgress;
        feedback.opponentHeroIsMarked = static_cast<uint8_t>(mark & 0x01U);
        feedback.opponentEngineerIsMarked =
                static_cast<uint8_t>((mark >> 1U) & 0x01U);
        feedback.opponentInfantry3IsMarked =
                static_cast<uint8_t>((mark >> 2U) & 0x01U);
        feedback.opponentInfantry4IsMarked =
                static_cast<uint8_t>((mark >> 3U) & 0x01U);
        feedback.opponentSentryIsMarked =
                static_cast<uint8_t>((mark >> 5U) & 0x01U);
    }
    if (refereeMaskHasCmd(_receivedMask,
                          REFEREE::CmdId_e::RADAR_AUTONOMOUS_SYN)) {
        const uint8_t radarInfo = _refereeData.radarInfo.radarInfo;
        feedback.doubleVulnerabilityChance =
                static_cast<uint16_t>(radarInfo & 0x03U);
        feedback.doubleVulnerabilityActive =
                static_cast<uint8_t>((radarInfo >> 2U) & 0x01U);
        feedback.operatorRequest =
                radarInfoAllowsOwnKeyUpdate(radarInfo) ? 1U : 0U;
    }
    return feedback;
}

inline RadarConfigTxPacket::ProtoData_s makeRadarConfigFromReferee(
        const REFEREE::RefereeProt_s &_refereeData, uint32_t _receivedMask,
        uint16_t _seq)
{
    RadarConfigTxPacket::ProtoData_s config{};
    config.protocolVersion = RadarConfigTxPacket::PROTOCOL_VERSION;
    config.seq = _seq;

    if (refereeMaskHasCmd(_receivedMask,
                          REFEREE::CmdId_e::GAME_ROBOT_STATE)) {
        const uint8_t robotId = _refereeData.gameRobotStatus.robotId;
        if (isRadarSenderId(robotId)) {
            config.robotId = robotId;
            config.team = robotId >= 100U ? 1U : 0U;
            config.validMask |= RADAR_CONFIG_VALID_ROBOT_ID |
                                RADAR_CONFIG_VALID_TEAM;
        }
    }

    if (refereeMaskHasCmd(_receivedMask,
                          REFEREE::CmdId_e::RADAR_AUTONOMOUS_SYN)) {
        config.radarInfo = _refereeData.radarInfo.radarInfo;
        config.jamLevel = radarInfoJamLevel(config.radarInfo);
        config.validMask |= RADAR_CONFIG_VALID_RADAR_INFO |
                            RADAR_CONFIG_VALID_JAM_LEVEL;
    }

    if (refereeMaskHasCmd(_receivedMask, REFEREE::CmdId_e::GAME_STATE)) {
        config.gameType = _refereeData.gameStatus.gameType;
        config.gameProgress = _refereeData.gameStatus.gameProgress;
        config.stageRemainTime = _refereeData.gameStatus.stageRemainTime;
        config.validMask |= RADAR_CONFIG_VALID_GAME_STATUS;
    }

    return config;
}

enum class RefereeTxError_e : uint8_t {
    NONE = 0U,
    NO_REFEREE = 1U,
    INVALID_FRAME = 2U,
    OVERSIZE = 3U,
    RATE_LIMITED = 4U,
    UART_BUSY_OR_WRITE_FAILED = 5U,
    DUPLICATE_KEY = 6U,
    INVALID_PACKET = 7U,
    KEY_VERIFY_COOLDOWN = 8U,
};

struct RefereeBridgeStatus_s {
    uint32_t acceptedCount = 0U;
    uint32_t rejectedCount = 0U;
    uint8_t lastPacketType = 0U;
    uint16_t lastCmdId = 0U;
    RefereeTxError_e lastError = RefereeTxError_e::NONE;
    uint8_t queueDepth = 0U;
    uint32_t txCount = 0U;
    uint32_t dropCount = 0U;
    uint32_t serialWriteErrorCount = 0U;
    uint32_t rateLimitedCount = 0U;
    uint16_t lastTxLatencyMs = 0U;
};

inline RefereeStatusTxPacket::ProtoData_s makeRefereeStatusPacket(
        const RefereeBridgeStatus_s &_status, uint16_t _seq,
        bool _refereeSerialConnected)
{
    RefereeStatusTxPacket::ProtoData_s packet{};
    packet.protocolVersion = RefereeStatusTxPacket::PROTOCOL_VERSION;
    packet.seq = _seq;
    packet.refereeSerialConnected = _refereeSerialConnected ? 1U : 0U;
    packet.acceptedCount = _status.acceptedCount;
    packet.rejectedCount = _status.rejectedCount;
    packet.lastPacketType = _status.lastPacketType;
    packet.lastCmdId = _status.lastCmdId;
    packet.lastError = static_cast<uint8_t>(_status.lastError);
    packet.queueDepth = _status.queueDepth;
    packet.txCount = _status.txCount;
    packet.dropCount = _status.dropCount;
    packet.serialWriteErrorCount = _status.serialWriteErrorCount;
    packet.rateLimitedCount = _status.rateLimitedCount;
    packet.lastTxLatencyMs = _status.lastTxLatencyMs;
    return packet;
}

inline constexpr bool isLegalRadarCmdTransition(bool _hasLastSentCmd,
                                                uint8_t _lastSentCmd,
                                                uint8_t _nextCmd)
{
    if (!_hasLastSentCmd) {
        return _nextCmd <= 1U;
    }
    return static_cast<uint16_t>(_nextCmd) ==
           static_cast<uint16_t>(_lastSentCmd) + 1U;
}

inline constexpr REFEREE::RadarAutonomousCmd_s makeRadarAutonomousCmd(
        const PcRxPacket::ProtoData_s &_radar)
{
    REFEREE::RadarAutonomousCmd_s cmd{};
    cmd.radarCmd = _radar.radarCmd;
    return cmd;
}

inline constexpr REFEREE::RadarAutonomousCmd_s makeRadarAutonomousCmd(
        const PcRxPacket::ProtoData_s &_radar,
        const REFEREE::RadarAutonomousCmd_s &_key,
        bool _includeKey)
{
    REFEREE::RadarAutonomousCmd_s cmd = makeRadarAutonomousCmd(_radar);
    if (_includeKey) {
        cmd.passwordCmd = _key.passwordCmd;
        cmd.password1 = _key.password1;
        cmd.password2 = _key.password2;
        cmd.password3 = _key.password3;
        cmd.password4 = _key.password4;
        cmd.password5 = _key.password5;
        cmd.password6 = _key.password6;
    }
    return cmd;
}

inline constexpr REFEREE::RadarAutonomousCmd_s makeRadarAutonomousCmd(
        const PcRxPacket::ProtoData_s &_radar,
        const REFEREE::RadarAutonomousCmd_s &_key)
{
    return makeRadarAutonomousCmd(_radar, _key, false);
}

inline constexpr REFEREE::RadarAutonomousCmd_s makeOpponentJammingKeyVerifyCmd(
        const PcRxPacket::ProtoData_s &_radar,
        const REFEREE::RadarAutonomousCmd_s &_key)
{
    auto cmd = makeRadarAutonomousCmd(_radar, _key, true);
    cmd.passwordCmd = OPPONENT_JAMMING_KEY_VERIFY_CMD;
    return cmd;
}

inline constexpr REFEREE::RadarAutonomousCmd_s makeOwnJammingKeyUpdateCmd(
        const PcRxPacket::ProtoData_s &_radar,
        const std::array<uint8_t, OWN_JAMMING_KEY_LEN> &_key)
{
    REFEREE::RadarAutonomousCmd_s cmd{};
    cmd.radarCmd = _radar.radarCmd;
    cmd.passwordCmd = OWN_JAMMING_KEY_UPDATE_CMD;
    cmd.password1 = _key[0];
    cmd.password2 = _key[1];
    cmd.password3 = _key[2];
    cmd.password4 = _key[3];
    cmd.password5 = _key[4];
    cmd.password6 = _key[5];
    return cmd;
}

inline REFEREE::RobotInteractionData_s makeRadarAutonomousInteractionData(
        uint16_t _senderId, const REFEREE::RadarAutonomousCmd_s &_cmd)
{
    REFEREE::RobotInteractionData_s interaction{};
    interaction.dataCmdId = REFEREE::RADAR_AUTONOMOUS_CMD_ID;
    interaction.senderId = _senderId;
    interaction.receiverId = REFEREE::REFEREE_SERVER_ID;
    std::memcpy(interaction.userData, &_cmd, sizeof(_cmd));
    return interaction;
}

inline RadioInfoRelayData_s makeRadioInfoRelayData(
        const RadioInfoWaveRxPacket::ProtoData_s &_info)
{
    RadioInfoRelayData_s relay{};

    if ((_info.validMask & RadioInfoWaveRxPacket::POSITION_VALID) != 0U) {
        relay.opponentHeroX = _info.opponentHeroX;
        relay.opponentHeroY = _info.opponentHeroY;
        relay.opponentEngineerX = _info.opponentEngineerX;
        relay.opponentEngineerY = _info.opponentEngineerY;
        relay.opponentInfantry3X = _info.opponentInfantry3X;
        relay.opponentInfantry3Y = _info.opponentInfantry3Y;
        relay.opponentInfantry4X = _info.opponentInfantry4X;
        relay.opponentInfantry4Y = _info.opponentInfantry4Y;
        relay.opponentAerialX = _info.opponentAerialX;
        relay.opponentAerialY = _info.opponentAerialY;
        relay.opponentSentryX = _info.opponentSentryX;
        relay.opponentSentryY = _info.opponentSentryY;
    }

    if ((_info.validMask & RadioInfoWaveRxPacket::HP_VALID) != 0U) {
        relay.opponentHeroHP = _info.opponentHeroHP;
        relay.opponentEngineerHP = _info.opponentEngineerHP;
        relay.opponentInfantry3HP = _info.opponentInfantry3HP;
        relay.opponentInfantry4HP = _info.opponentInfantry4HP;
        relay.reservedHP = _info.reservedHP;
        relay.opponentSentryHP = _info.opponentSentryHP;
    }

    if ((_info.validMask & RadioInfoWaveRxPacket::BULLET_REMAINING_VALID) != 0U) {
        relay.opponentHeroBulletRemaining = _info.opponentHeroBulletRemaining;
        relay.opponentInfantry3BulletRemaining =
                _info.opponentInfantry3BulletRemaining;
        relay.opponentInfantry4BulletRemaining =
                _info.opponentInfantry4BulletRemaining;
        relay.opponentAerialBulletRemaining =
                _info.opponentAerialBulletRemaining;
        relay.opponentSentryBulletRemaining =
                _info.opponentSentryBulletRemaining;
    }

    if ((_info.validMask & RadioInfoWaveRxPacket::MACRO_STATUS_VALID) != 0U) {
        relay.opponentCoinRemain = _info.opponentCoinRemain;
        relay.opponentCumulativeCoin = _info.opponentCumulativeCoin;
        relay.opponentMacroStatus = _info.opponentMacroStatus;
    }

    if ((_info.validMask & RadioInfoWaveRxPacket::BUFF_VALID) != 0U) {
        relay.opponentHeroRegenerationBuff = _info.opponentHeroRegenerationBuff;
        relay.opponentHeroHeatCoolingBuff = _info.opponentHeroHeatCoolingBuff;
        relay.opponentHeroPositiveDefenceBuff =
                _info.opponentHeroPositiveDefenceBuff;
        relay.opponentHeroNegativeDefenceBuff =
                _info.opponentHeroNegativeDefenceBuff;
        relay.opponentHeroAttackBuff = _info.opponentHeroAttackBuff;

        relay.opponentEngineerRegenerationBuff =
                _info.opponentEngineerRegenerationBuff;
        relay.opponentEngineerHeatCoolingBuff =
                _info.opponentEngineerHeatCoolingBuff;
        relay.opponentEngineerPositiveDefenceBuff =
                _info.opponentEngineerPositiveDefenceBuff;
        relay.opponentEngineerNegativeDefenceBuff =
                _info.opponentEngineerNegativeDefenceBuff;
        relay.opponentEngineerAttackBuff = _info.opponentEngineerAttackBuff;

        relay.opponentInfantry3RegenerationBuff =
                _info.opponentInfantry3RegenerationBuff;
        relay.opponentInfantry3HeatCoolingBuff =
                _info.opponentInfantry3HeatCoolingBuff;
        relay.opponentInfantry3PositiveDefenceBuff =
                _info.opponentInfantry3PositiveDefenceBuff;
        relay.opponentInfantry3NegativeDefenceBuff =
                _info.opponentInfantry3NegativeDefenceBuff;
        relay.opponentInfantry3AttackBuff = _info.opponentInfantry3AttackBuff;

        relay.opponentInfantry4RegenerationBuff =
                _info.opponentInfantry4RegenerationBuff;
        relay.opponentInfantry4HeatCoolingBuff =
                _info.opponentInfantry4HeatCoolingBuff;
        relay.opponentInfantry4PositiveDefenceBuff =
                _info.opponentInfantry4PositiveDefenceBuff;
        relay.opponentInfantry4NegativeDefenceBuff =
                _info.opponentInfantry4NegativeDefenceBuff;
        relay.opponentInfantry4AttackBuff = _info.opponentInfantry4AttackBuff;

        relay.opponentSentryRegenerationBuff =
                _info.opponentSentryRegenerationBuff;
        relay.opponentSentryHeatCoolingBuff =
                _info.opponentSentryHeatCoolingBuff;
        relay.opponentSentryPositiveDefenceBuff =
                _info.opponentSentryPositiveDefenceBuff;
        relay.opponentSentryNegativeDefenceBuff =
                _info.opponentSentryNegativeDefenceBuff;
        relay.opponentSentryAttackBuff = _info.opponentSentryAttackBuff;
        relay.opponentSentryPosture = _info.opponentSentryPosture;
    }
    return relay;
}

inline REFEREE::RobotInteractionData_s makeRadioInfoInteractionData(
        uint16_t _senderId, uint16_t _receiverId,
        const RadioInfoRelayData_s &_relay)
{
    REFEREE::RobotInteractionData_s interaction{};
    interaction.dataCmdId = RADIO_INFO_RELAY_CMD_ID;
    interaction.senderId = _senderId;
    interaction.receiverId = _receiverId;
    std::memcpy(interaction.userData, &_relay, sizeof(_relay));
    return interaction;
}

class RadarLink : public COMM::TxPacket<PcTxPacket>,
                  public COMM::RxPacket<PcRxPacket, 3> {
public:
    enum class LinkState_e : uint8_t {
        OFFLINE = 0U,
        ONLINE,
    } txState = LinkState_e::OFFLINE;

    explicit RadarLink(float _txFreqHz = 5.0f);
    bool receiverOnline(float _minFreqHz, uint32_t _timeoutMs = 200U) const;

private:
    void transmit(uint8_t *_buf, uint16_t _len) final;
    void registerCallback() final;

    COMM::PacketStreamAssembler<PcRxPacket> rxAssembler_{};
};

class RadioLink : public COMM::TxPacket<RadioModeTxPacket> {
public:
    enum class LinkState_e : uint8_t {
        OFFLINE = 0U,
        ONLINE,
    } txState = LinkState_e::OFFLINE;

    explicit RadioLink(float _txFreqHz = 5.0f);

    bool snapshotRadarAutonomousCmd(REFEREE::RadarAutonomousCmd_s &_data,
                                    uint32_t &_updateCount) const;
    bool snapshotInfoWave(RadioInfoWaveRxPacket::ProtoData_s &_data,
                          uint32_t &_updateCount,
                          uint32_t &_lastTick) const;
    bool snapshotRawRefereeFrame(RefereeRawFrame_s &_frame,
                                 uint32_t &_updateCount) const;
    bool infoWaveOnlineWithin(uint32_t _timeoutMs) const;
    bool consumeRadarAutonomousCmdUpdate(
            REFEREE::RadarAutonomousCmd_s &_data);
    bool consumeRawRefereeFrame(RefereeRawFrame_s &_frame);

private:
    void transmit(uint8_t *_buf, uint16_t _len) final;
    void registerCallback();

    COMM::PacketStreamAssembler<RadioJammingKeyRxPacket>
            radarAutonomousCmdAssembler_{};
    COMM::PacketStreamAssembler<RadioInfoWaveRxPacket> infoWaveAssembler_{};
    RefereeRawFrameStreamAssembler rawRefereeAssembler_{};
    REFEREE::RadarAutonomousCmd_s radarAutonomousCmdData_{};
    RadioInfoWaveRxPacket::ProtoData_s infoWaveData_{};
    RefereeRawFrame_s rawRefereeFrame_{};
    RadioJammingKeyRxPacket::Data_u rxKeyFrame_{};
    RadioInfoWaveRxPacket::Data_u rxInfoFrame_{};
    RefereeRawFrame_s rxRawFrame_{};
    REFEREE::RadarAutonomousCmd_s rxParsedCmd_{};
    RadioInfoWaveRxPacket::ProtoData_s rxParsedInfo_{};
    uint32_t lastInfoWaveTick_ = 0U;
    uint32_t radarAutonomousCmdUpdateCount_ = 0U;
    uint32_t consumedRadarAutonomousCmdUpdateCount_ = 0U;
    uint32_t infoWaveUpdateCount_ = 0U;
    uint32_t rawRefereeFrameUpdateCount_ = 0U;
    uint32_t consumedRawRefereeFrameUpdateCount_ = 0U;
};

class RadarConfigLink : public COMM::TxPacket<RadarConfigTxPacket> {
public:
    enum class LinkState_e : uint8_t {
        OFFLINE = 0U,
        ONLINE,
    } txState = LinkState_e::OFFLINE;

    explicit RadarConfigLink(float _txFreqHz = 2.0f);

private:
    void transmit(uint8_t *_buf, uint16_t _len) final;
};

class RefereeStatusLink : public COMM::TxPacket<RefereeStatusTxPacket> {
public:
    enum class LinkState_e : uint8_t {
        OFFLINE = 0U,
        ONLINE,
    } txState = LinkState_e::OFFLINE;

    explicit RefereeStatusLink(float _txFreqHz = 1.0f);

private:
    void transmit(uint8_t *_buf, uint16_t _len) final;
};

class RadarReferee {
public:
    RadarReferee() = default;

    void update();

    RadarLink radarLink;
    RadioLink radioLink;
    RadarConfigLink radarConfigLink;
    RefereeStatusLink refereeStatusLink;
};

namespace DebugData {
extern PcRxPacket::ProtoData_s radarRx;
extern PcTxPacket::ProtoData_s radarTx;
extern RadarConfigTxPacket::ProtoData_s radarConfigTx;
extern RefereeStatusTxPacket::ProtoData_s refereeStatusTx;
extern RadioModeTxPacket::ProtoData_s radioModeTx;
extern REFEREE::RadarAutonomousCmd_s radarAutonomousCmdRx;
extern RadioInfoWaveRxPacket::ProtoData_s radioInfoWaveRx;
extern UsbRxRawDebug_s usbRxRaw;
extern UpperTxDebug_s upperTx;
} // namespace DebugData

} // namespace RADAR_REFEREE
