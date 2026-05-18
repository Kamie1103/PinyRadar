#pragma once

#include <cstdint>
#include <cstring>

#include "Crc.hpp"
#include "RefereeProt.hpp"

class RadioModeTxPacket {
public:
    static constexpr uint8_t LEN = 8;
    static constexpr uint8_t ID = 0x5C;
    static constexpr uint8_t DEMOD_CONFIG_TYPE = 0x01U;

#pragma pack(push, 1)
    struct ProtoData_s {
        uint8_t type = DEMOD_CONFIG_TYPE;
        uint8_t team = 0;
        uint8_t jamLevel = 0;
        uint8_t robotId = 0;
        uint8_t radarInfo = 0;
    };

    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            uint8_t type;
            uint8_t team;
            uint8_t jamLevel;
            uint8_t robotId;
            uint8_t radarInfo;
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)

    static constexpr ProtoData_s fromRefereeData(uint8_t _robotId,
                                                 uint8_t _radarInfo)
    {
        return {
            DEMOD_CONFIG_TYPE,
            static_cast<uint8_t>(_robotId >= 100U ? 1U : 0U),
            static_cast<uint8_t>((_radarInfo >> 3U) & 0x03U),
            _robotId,
            _radarInfo,
        };
    }

    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        std::memcpy(&d.type, &_protoData, sizeof(ProtoData_s));
        d.checksum = Get_CRC16_Check_Sum(_data.bytes, LEN - 2, CRC16_INIT);
    }

    static bool validate(const Data_u &_data)
    {
        return _data.content.header == ID &&
               Verify_CRC16_Check_Sum(_data.bytes, LEN) != 0U;
    }

    static void decompress(const Data_u &_data, ProtoData_s &_protoData)
    {
        if (validate(_data)) {
            std::memcpy(&_protoData, &_data.content.type, sizeof(ProtoData_s));
        }
    }
};
static_assert(sizeof(RadioModeTxPacket::ProtoData_s) == RadioModeTxPacket::LEN - 3);
static_assert(RadioModeTxPacket::LEN == sizeof(RadioModeTxPacket::Data_u));
static_assert(RadioModeTxPacket::LEN == sizeof(RadioModeTxPacket));

class RadioJammingKeyRxPacket {
public:
    static constexpr uint8_t LEN = 9;
    static constexpr uint8_t ID = 0xC5;
    static constexpr uint8_t OPPONENT_KEY_FACT_PASSWORD_CMD = 0x02;
    using ProtoData_s = REFEREE::RadarAutonomousCmd_s;

#pragma pack(push, 1)
    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            uint8_t password1;
            uint8_t password2;
            uint8_t password3;
            uint8_t password4;
            uint8_t password5;
            uint8_t password6;
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)

    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        d.password1 = _protoData.password1;
        d.password2 = _protoData.password2;
        d.password3 = _protoData.password3;
        d.password4 = _protoData.password4;
        d.password5 = _protoData.password5;
        d.password6 = _protoData.password6;
        d.checksum = Get_CRC16_Check_Sum(_data.bytes, LEN - 2, CRC16_INIT);
    }

    static bool validate(const Data_u &_data)
    {
        return _data.content.header == ID &&
               Verify_CRC16_Check_Sum(_data.bytes, LEN) != 0U;
    }

    static void decompress(const Data_u &_data, ProtoData_s &_protoData)
    {
        if (validate(_data)) {
            _protoData = {};
            _protoData.passwordCmd = OPPONENT_KEY_FACT_PASSWORD_CMD;
            _protoData.password1 = _data.content.password1;
            _protoData.password2 = _data.content.password2;
            _protoData.password3 = _data.content.password3;
            _protoData.password4 = _data.content.password4;
            _protoData.password5 = _data.content.password5;
            _protoData.password6 = _data.content.password6;
        }
    }
};
static_assert(RadioJammingKeyRxPacket::LEN ==
              sizeof(RadioJammingKeyRxPacket::Data_u));
static_assert(RadioJammingKeyRxPacket::LEN == sizeof(RadioJammingKeyRxPacket));

class RadioInfoWaveRxPacket {
public:
    static constexpr uint8_t LEN = 94;
    static constexpr uint8_t ID = 0xD5;

    static constexpr uint8_t POSITION_VALID = 0x01U;
    static constexpr uint8_t HP_VALID = 0x02U;
    static constexpr uint8_t BULLET_REMAINING_VALID = 0x04U;
    static constexpr uint8_t MACRO_STATUS_VALID = 0x08U;
    static constexpr uint8_t BUFF_VALID = 0x10U;

#pragma pack(push, 1)
    struct ProtoData_s {
        uint8_t validMask = 0;

        uint16_t opponentHeroX = 0;
        uint16_t opponentHeroY = 0;
        uint16_t opponentEngineerX = 0;
        uint16_t opponentEngineerY = 0;
        uint16_t opponentInfantry3X = 0;
        uint16_t opponentInfantry3Y = 0;
        uint16_t opponentInfantry4X = 0;
        uint16_t opponentInfantry4Y = 0;
        uint16_t opponentAerialX = 0;
        uint16_t opponentAerialY = 0;
        uint16_t opponentSentryX = 0;
        uint16_t opponentSentryY = 0;

        uint16_t opponentHeroHP = 0;
        uint16_t opponentEngineerHP = 0;
        uint16_t opponentInfantry3HP = 0;
        uint16_t opponentInfantry4HP = 0;
        uint16_t reservedHP = 0;
        uint16_t opponentSentryHP = 0;

        uint16_t opponentHeroBulletRemaining = 0;
        uint16_t opponentInfantry3BulletRemaining = 0;
        uint16_t opponentInfantry4BulletRemaining = 0;
        uint16_t opponentAerialBulletRemaining = 0;
        uint16_t opponentSentryBulletRemaining = 0;

        uint16_t opponentCoinRemain = 0;
        uint16_t opponentCumulativeCoin = 0;
        uint32_t opponentMacroStatus = 0;

        uint8_t opponentHeroRegenerationBuff = 0;
        uint16_t opponentHeroHeatCoolingBuff = 0;
        uint8_t opponentHeroPositiveDefenceBuff = 0;
        uint8_t opponentHeroNegativeDefenceBuff = 0;
        uint16_t opponentHeroAttackBuff = 0;

        uint8_t opponentEngineerRegenerationBuff = 0;
        uint16_t opponentEngineerHeatCoolingBuff = 0;
        uint8_t opponentEngineerPositiveDefenceBuff = 0;
        uint8_t opponentEngineerNegativeDefenceBuff = 0;
        uint16_t opponentEngineerAttackBuff = 0;

        uint8_t opponentInfantry3RegenerationBuff = 0;
        uint16_t opponentInfantry3HeatCoolingBuff = 0;
        uint8_t opponentInfantry3PositiveDefenceBuff = 0;
        uint8_t opponentInfantry3NegativeDefenceBuff = 0;
        uint16_t opponentInfantry3AttackBuff = 0;

        uint8_t opponentInfantry4RegenerationBuff = 0;
        uint16_t opponentInfantry4HeatCoolingBuff = 0;
        uint8_t opponentInfantry4PositiveDefenceBuff = 0;
        uint8_t opponentInfantry4NegativeDefenceBuff = 0;
        uint16_t opponentInfantry4AttackBuff = 0;

        uint8_t opponentSentryRegenerationBuff = 0;
        uint16_t opponentSentryHeatCoolingBuff = 0;
        uint8_t opponentSentryPositiveDefenceBuff = 0;
        uint8_t opponentSentryNegativeDefenceBuff = 0;
        uint16_t opponentSentryAttackBuff = 0;
        uint8_t opponentSentryPosture = 0;
    };

    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            uint8_t validMask;

            uint16_t opponentHeroX;
            uint16_t opponentHeroY;
            uint16_t opponentEngineerX;
            uint16_t opponentEngineerY;
            uint16_t opponentInfantry3X;
            uint16_t opponentInfantry3Y;
            uint16_t opponentInfantry4X;
            uint16_t opponentInfantry4Y;
            uint16_t opponentAerialX;
            uint16_t opponentAerialY;
            uint16_t opponentSentryX;
            uint16_t opponentSentryY;

            uint16_t opponentHeroHP;
            uint16_t opponentEngineerHP;
            uint16_t opponentInfantry3HP;
            uint16_t opponentInfantry4HP;
            uint16_t reservedHP;
            uint16_t opponentSentryHP;

            uint16_t opponentHeroBulletRemaining;
            uint16_t opponentInfantry3BulletRemaining;
            uint16_t opponentInfantry4BulletRemaining;
            uint16_t opponentAerialBulletRemaining;
            uint16_t opponentSentryBulletRemaining;

            uint16_t opponentCoinRemain;
            uint16_t opponentCumulativeCoin;
            uint32_t opponentMacroStatus;

            uint8_t opponentHeroRegenerationBuff;
            uint16_t opponentHeroHeatCoolingBuff;
            uint8_t opponentHeroPositiveDefenceBuff;
            uint8_t opponentHeroNegativeDefenceBuff;
            uint16_t opponentHeroAttackBuff;

            uint8_t opponentEngineerRegenerationBuff;
            uint16_t opponentEngineerHeatCoolingBuff;
            uint8_t opponentEngineerPositiveDefenceBuff;
            uint8_t opponentEngineerNegativeDefenceBuff;
            uint16_t opponentEngineerAttackBuff;

            uint8_t opponentInfantry3RegenerationBuff;
            uint16_t opponentInfantry3HeatCoolingBuff;
            uint8_t opponentInfantry3PositiveDefenceBuff;
            uint8_t opponentInfantry3NegativeDefenceBuff;
            uint16_t opponentInfantry3AttackBuff;

            uint8_t opponentInfantry4RegenerationBuff;
            uint16_t opponentInfantry4HeatCoolingBuff;
            uint8_t opponentInfantry4PositiveDefenceBuff;
            uint8_t opponentInfantry4NegativeDefenceBuff;
            uint16_t opponentInfantry4AttackBuff;

            uint8_t opponentSentryRegenerationBuff;
            uint16_t opponentSentryHeatCoolingBuff;
            uint8_t opponentSentryPositiveDefenceBuff;
            uint8_t opponentSentryNegativeDefenceBuff;
            uint16_t opponentSentryAttackBuff;
            uint8_t opponentSentryPosture;

            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)

    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        std::memcpy(&d.validMask, &_protoData, sizeof(ProtoData_s));
        d.checksum = Get_CRC16_Check_Sum(_data.bytes, LEN - 2, CRC16_INIT);
    }

    static bool validate(const Data_u &_data)
    {
        return _data.content.header == ID &&
               Verify_CRC16_Check_Sum(_data.bytes, LEN) != 0U;
    }

    static void decompress(const Data_u &_data, ProtoData_s &_protoData)
    {
        if (validate(_data)) {
            std::memcpy(&_protoData, &_data.content.validMask,
                        sizeof(ProtoData_s));
        }
    }
};
static_assert(sizeof(RadioInfoWaveRxPacket::ProtoData_s) ==
              RadioInfoWaveRxPacket::LEN - 3);
static_assert(RadioInfoWaveRxPacket::LEN ==
              sizeof(RadioInfoWaveRxPacket::Data_u));
static_assert(RadioInfoWaveRxPacket::LEN == sizeof(RadioInfoWaveRxPacket));

namespace RADAR_REFEREE::DebugData {
extern RadioModeTxPacket::ProtoData_s radioModeTx;
extern REFEREE::RadarAutonomousCmd_s radarAutonomousCmdRx;
extern RadioInfoWaveRxPacket::ProtoData_s radioInfoWaveRx;
} // namespace RADAR_REFEREE::DebugData
