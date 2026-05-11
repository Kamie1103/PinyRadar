#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "RadarPacketImpl.hpp"
#include "RadioPacketImpl.hpp"
#include "PacketStreamAssembler.hpp"
#include "RefereeProt.hpp"
#include "RxPacket.hpp"
#include "TxPacket.hpp"

namespace RADAR_REFEREE {

inline constexpr uint16_t RADIO_INFO_RELAY_CMD_ID = 0x0200U;
inline constexpr size_t FRIENDLY_ROBOT_RECEIVER_COUNT = 7U;
inline constexpr size_t USB_RAW_DEBUG_BYTES = 128U;
inline constexpr std::array<uint16_t, FRIENDLY_ROBOT_RECEIVER_COUNT>
        RED_FRIENDLY_ROBOT_RECEIVERS = { 1U, 2U, 3U, 4U, 5U, 6U, 7U };
inline constexpr std::array<uint16_t, FRIENDLY_ROBOT_RECEIVER_COUNT>
        BLUE_FRIENDLY_ROBOT_RECEIVERS = { 101U, 102U, 103U, 104U, 105U, 106U, 107U };

inline constexpr bool isRadarSenderId(uint16_t _senderId)
{
    return _senderId == 9U || _senderId == 109U;
}

#pragma pack(push, 1)
struct RadioInfoRelayData_s {
    uint8_t validMask = 0U;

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
};

static_assert(sizeof(RadioInfoRelayData_s) <=
              sizeof(REFEREE::RobotInteractionData_s::userData));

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

inline REFEREE::RadarAutonomousCmd_s makeRadarAutonomousCmd(
        const PcRxPacket::ProtoData_s &_radar,
        const RadioJammingKeyRxPacket::ProtoData_s &_key = {})
{
    REFEREE::RadarAutonomousCmd_s cmd{};
    cmd.radarCmd = _radar.radarCmd;
    cmd.passwordCmd = _key.passwordCmd;
    cmd.password1 = _key.password1;
    cmd.password2 = _key.password2;
    cmd.password3 = _key.password3;
    cmd.password4 = _key.password4;
    cmd.password5 = _key.password5;
    cmd.password6 = _key.password6;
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
    relay.validMask = static_cast<uint8_t>(
            _info.validMask & ~RadioInfoWaveRxPacket::POSITION_VALID);

    relay.opponentHeroHP = _info.opponentHeroHP;
    relay.opponentEngineerHP = _info.opponentEngineerHP;
    relay.opponentInfantry3HP = _info.opponentInfantry3HP;
    relay.opponentInfantry4HP = _info.opponentInfantry4HP;
    relay.reservedHP = _info.reservedHP;
    relay.opponentSentryHP = _info.opponentSentryHP;

    relay.opponentHeroBulletRemaining = _info.opponentHeroBulletRemaining;
    relay.opponentInfantry3BulletRemaining =
            _info.opponentInfantry3BulletRemaining;
    relay.opponentInfantry4BulletRemaining =
            _info.opponentInfantry4BulletRemaining;
    relay.opponentAerialBulletRemaining =
            _info.opponentAerialBulletRemaining;
    relay.opponentSentryBulletRemaining =
            _info.opponentSentryBulletRemaining;

    relay.opponentCoinRemain = _info.opponentCoinRemain;
    relay.opponentCumulativeCoin = _info.opponentCumulativeCoin;
    relay.opponentMacroStatus = _info.opponentMacroStatus;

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

    const RadioJammingKeyRxPacket::ProtoData_s &jammingKeyData() const
    {
        return jammingKeyData_;
    }
    const RadioInfoWaveRxPacket::ProtoData_s &infoWaveData() const
    {
        return infoWaveData_;
    }
    uint32_t jammingKeyUpdateCount() const { return jammingKeyUpdateCount_; }
    uint32_t infoWaveUpdateCount() const { return infoWaveUpdateCount_; }
    bool infoWaveOnlineWithin(uint32_t _timeoutMs) const;
    bool consumeJammingKeyUpdate(RadioJammingKeyRxPacket::ProtoData_s &_data);

private:
    void transmit(uint8_t *_buf, uint16_t _len) final;
    void registerCallback();

    COMM::PacketStreamAssembler<RadioJammingKeyRxPacket> jammingKeyAssembler_{};
    COMM::PacketStreamAssembler<RadioInfoWaveRxPacket> infoWaveAssembler_{};
    RadioJammingKeyRxPacket::ProtoData_s jammingKeyData_{};
    RadioInfoWaveRxPacket::ProtoData_s infoWaveData_{};
    uint32_t lastInfoWaveTick_ = 0U;
    uint32_t jammingKeyUpdateCount_ = 0U;
    uint32_t consumedJammingKeyUpdateCount_ = 0U;
    uint32_t infoWaveUpdateCount_ = 0U;
};

class RadarReferee {
public:
    RadarReferee() = default;

    void update();

    RadarLink radarLink;
    RadioLink radioLink;
};

namespace DebugData {
extern PcRxPacket::ProtoData_s radarRx;
extern PcTxPacket::ProtoData_s radarTx;
extern RadioModeTxPacket::ProtoData_s radioModeTx;
extern RadioJammingKeyRxPacket::ProtoData_s radioJammingKeyRx;
extern RadioInfoWaveRxPacket::ProtoData_s radioInfoWaveRx;
extern UsbRxRawDebug_s usbRxRaw;
} // namespace DebugData

} // namespace RADAR_REFEREE
