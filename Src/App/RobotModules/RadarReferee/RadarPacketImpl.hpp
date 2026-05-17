#pragma once

#include <cstdint>

#include "Crc.hpp"

class RadarTxPacket {
public:
    static constexpr uint8_t LEN = 30;
    static constexpr uint8_t ID = 0x5B;

    struct ProtoData_s {
        uint16_t stageRemainTime = 0;
        uint16_t ally1RobotHP = 0;
        uint16_t ally2RobotHP = 0;
        uint16_t ally3RobotHP = 0;
        uint16_t ally4RobotHP = 0;
        uint16_t ally7RobotHP = 0;
        uint16_t allyOutpostHP = 0;
        uint16_t allyBaseHP = 0;
        uint8_t dartRemainingTime = 0;
        uint8_t dartIsAttackTarget = 0;
        uint8_t opponentHeroIsMarked = 0;
        uint8_t opponentEngineerIsMarked = 0;
        uint8_t opponentInfantry3IsMarked = 0;
        uint8_t opponentInfantry4IsMarked = 0;
        uint8_t opponentSentryIsMarked = 0;
        uint16_t doubleVulnerabilityChance = 0;
        uint8_t doubleVulnerabilityActive = 0;
        uint8_t operatorRequest = 0;
    };
#pragma pack(push, 1)
    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            uint16_t stageRemainTime;
            uint16_t ally1RobotHP;
            uint16_t ally2RobotHP;
            uint16_t ally3RobotHP;
            uint16_t ally4RobotHP;
            uint16_t ally7RobotHP;
            uint16_t allyOutpostHP;
            uint16_t allyBaseHP;
            uint8_t dartRemainingTime;
            uint8_t dartIsAttackTarget;
            uint8_t opponentHeroIsMarked;
            uint8_t opponentEngineerIsMarked;
            uint8_t opponentInfantry3IsMarked;
            uint8_t opponentInfantry4IsMarked;
            uint8_t opponentSentryIsMarked;
            uint16_t doubleVulnerabilityChance;
            uint8_t doubleVulnerabilityActive;
            uint8_t operatorRequest;
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)

    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        d.stageRemainTime = _protoData.stageRemainTime;
        d.ally1RobotHP = _protoData.ally1RobotHP;
        d.ally2RobotHP = _protoData.ally2RobotHP;
        d.ally3RobotHP = _protoData.ally3RobotHP;
        d.ally4RobotHP = _protoData.ally4RobotHP;
        d.ally7RobotHP = _protoData.ally7RobotHP;
        d.allyOutpostHP = _protoData.allyOutpostHP;
        d.allyBaseHP = _protoData.allyBaseHP;
        d.dartRemainingTime = _protoData.dartRemainingTime;
        d.dartIsAttackTarget = _protoData.dartIsAttackTarget;
        d.opponentHeroIsMarked = _protoData.opponentHeroIsMarked;
        d.opponentEngineerIsMarked = _protoData.opponentEngineerIsMarked;
        d.opponentInfantry3IsMarked = _protoData.opponentInfantry3IsMarked;
        d.opponentInfantry4IsMarked = _protoData.opponentInfantry4IsMarked;
        d.opponentSentryIsMarked = _protoData.opponentSentryIsMarked;
        d.doubleVulnerabilityChance = _protoData.doubleVulnerabilityChance;
        d.doubleVulnerabilityActive = _protoData.doubleVulnerabilityActive;
        d.operatorRequest = _protoData.operatorRequest;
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
            _protoData.stageRemainTime = _data.content.stageRemainTime;
            _protoData.ally1RobotHP = _data.content.ally1RobotHP;
            _protoData.ally2RobotHP = _data.content.ally2RobotHP;
            _protoData.ally3RobotHP = _data.content.ally3RobotHP;
            _protoData.ally4RobotHP = _data.content.ally4RobotHP;
            _protoData.ally7RobotHP = _data.content.ally7RobotHP;
            _protoData.allyOutpostHP = _data.content.allyOutpostHP;
            _protoData.allyBaseHP = _data.content.allyBaseHP;
            _protoData.dartRemainingTime = _data.content.dartRemainingTime;
            _protoData.dartIsAttackTarget = _data.content.dartIsAttackTarget;
            _protoData.opponentHeroIsMarked = _data.content.opponentHeroIsMarked;
            _protoData.opponentEngineerIsMarked = _data.content.opponentEngineerIsMarked;
            _protoData.opponentInfantry3IsMarked = _data.content.opponentInfantry3IsMarked;
            _protoData.opponentInfantry4IsMarked = _data.content.opponentInfantry4IsMarked;
            _protoData.opponentSentryIsMarked = _data.content.opponentSentryIsMarked;
            _protoData.doubleVulnerabilityChance = _data.content.doubleVulnerabilityChance;
            _protoData.doubleVulnerabilityActive = _data.content.doubleVulnerabilityActive;
            _protoData.operatorRequest = _data.content.operatorRequest;
        }
    }
};
static_assert(RadarTxPacket::LEN == sizeof(RadarTxPacket::Data_u));
static_assert(RadarTxPacket::LEN == sizeof(RadarTxPacket));

class RadarConfigTxPacket {
public:
    static constexpr uint8_t LEN = 16;
    static constexpr uint8_t ID = 0x5D;
    static constexpr uint8_t PROTOCOL_VERSION = 1U;

    struct ProtoData_s {
        uint8_t protocolVersion = PROTOCOL_VERSION;
        uint16_t validMask = 0U;
        uint16_t seq = 0U;
        uint8_t team = 0U;
        uint8_t jamLevel = 0U;
        uint8_t robotId = 0U;
        uint8_t radarInfo = 0U;
        uint8_t gameType = 0U;
        uint8_t gameProgress = 0U;
        uint16_t stageRemainTime = 0U;
    };
#pragma pack(push, 1)
    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            uint8_t protocolVersion;
            uint16_t validMask;
            uint16_t seq;
            uint8_t team;
            uint8_t jamLevel;
            uint8_t robotId;
            uint8_t radarInfo;
            uint8_t gameType;
            uint8_t gameProgress;
            uint16_t stageRemainTime;
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)

    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        auto &d = _data.content;
        d.header = ID;
        d.protocolVersion = _protoData.protocolVersion;
        d.validMask = _protoData.validMask;
        d.seq = _protoData.seq;
        d.team = _protoData.team;
        d.jamLevel = _protoData.jamLevel;
        d.robotId = _protoData.robotId;
        d.radarInfo = _protoData.radarInfo;
        d.gameType = _protoData.gameType;
        d.gameProgress = _protoData.gameProgress;
        d.stageRemainTime = _protoData.stageRemainTime;
        d.checksum = Get_CRC16_Check_Sum(_data.bytes, LEN - 2, CRC16_INIT);
    }

    static bool validate(const Data_u &_data)
    {
        return _data.content.header == ID &&
               _data.content.protocolVersion == PROTOCOL_VERSION &&
               Verify_CRC16_Check_Sum(_data.bytes, LEN) != 0U;
    }

    static void decompress(const Data_u &_data, ProtoData_s &_protoData)
    {
        if (validate(_data)) {
            _protoData.protocolVersion = _data.content.protocolVersion;
            _protoData.validMask = _data.content.validMask;
            _protoData.seq = _data.content.seq;
            _protoData.team = _data.content.team;
            _protoData.jamLevel = _data.content.jamLevel;
            _protoData.robotId = _data.content.robotId;
            _protoData.radarInfo = _data.content.radarInfo;
            _protoData.gameType = _data.content.gameType;
            _protoData.gameProgress = _data.content.gameProgress;
            _protoData.stageRemainTime = _data.content.stageRemainTime;
        }
    }
};
static_assert(RadarConfigTxPacket::LEN ==
              sizeof(RadarConfigTxPacket::Data_u));
static_assert(RadarConfigTxPacket::LEN == sizeof(RadarConfigTxPacket));

class RefereeStatusTxPacket {
public:
    static constexpr uint8_t LEN = 38;
    static constexpr uint8_t ID = 0x5E;
    static constexpr uint8_t PROTOCOL_VERSION = 1U;

    struct ProtoData_s {
        uint8_t protocolVersion = PROTOCOL_VERSION;
        uint16_t seq = 0U;
        uint8_t refereeSerialConnected = 0U;
        uint32_t acceptedCount = 0U;
        uint32_t rejectedCount = 0U;
        uint8_t lastPacketType = 0U;
        uint16_t lastCmdId = 0U;
        uint8_t lastError = 0U;
        uint8_t queueDepth = 0U;
        uint32_t txCount = 0U;
        uint32_t dropCount = 0U;
        uint32_t serialWriteErrorCount = 0U;
        uint32_t rateLimitedCount = 0U;
        uint16_t lastTxLatencyMs = 0U;
    };
#pragma pack(push, 1)
    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            uint8_t protocolVersion;
            uint16_t seq;
            uint8_t refereeSerialConnected;
            uint32_t acceptedCount;
            uint32_t rejectedCount;
            uint8_t lastPacketType;
            uint16_t lastCmdId;
            uint8_t lastError;
            uint8_t queueDepth;
            uint32_t txCount;
            uint32_t dropCount;
            uint32_t serialWriteErrorCount;
            uint32_t rateLimitedCount;
            uint16_t lastTxLatencyMs;
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)

    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        auto &d = _data.content;
        d.header = ID;
        d.protocolVersion = _protoData.protocolVersion;
        d.seq = _protoData.seq;
        d.refereeSerialConnected = _protoData.refereeSerialConnected;
        d.acceptedCount = _protoData.acceptedCount;
        d.rejectedCount = _protoData.rejectedCount;
        d.lastPacketType = _protoData.lastPacketType;
        d.lastCmdId = _protoData.lastCmdId;
        d.lastError = _protoData.lastError;
        d.queueDepth = _protoData.queueDepth;
        d.txCount = _protoData.txCount;
        d.dropCount = _protoData.dropCount;
        d.serialWriteErrorCount = _protoData.serialWriteErrorCount;
        d.rateLimitedCount = _protoData.rateLimitedCount;
        d.lastTxLatencyMs = _protoData.lastTxLatencyMs;
        d.checksum = Get_CRC16_Check_Sum(_data.bytes, LEN - 2, CRC16_INIT);
    }

    static bool validate(const Data_u &_data)
    {
        return _data.content.header == ID &&
               _data.content.protocolVersion == PROTOCOL_VERSION &&
               Verify_CRC16_Check_Sum(_data.bytes, LEN) != 0U;
    }

    static void decompress(const Data_u &_data, ProtoData_s &_protoData)
    {
        if (validate(_data)) {
            _protoData.protocolVersion = _data.content.protocolVersion;
            _protoData.seq = _data.content.seq;
            _protoData.refereeSerialConnected =
                    _data.content.refereeSerialConnected;
            _protoData.acceptedCount = _data.content.acceptedCount;
            _protoData.rejectedCount = _data.content.rejectedCount;
            _protoData.lastPacketType = _data.content.lastPacketType;
            _protoData.lastCmdId = _data.content.lastCmdId;
            _protoData.lastError = _data.content.lastError;
            _protoData.queueDepth = _data.content.queueDepth;
            _protoData.txCount = _data.content.txCount;
            _protoData.dropCount = _data.content.dropCount;
            _protoData.serialWriteErrorCount =
                    _data.content.serialWriteErrorCount;
            _protoData.rateLimitedCount = _data.content.rateLimitedCount;
            _protoData.lastTxLatencyMs = _data.content.lastTxLatencyMs;
        }
    }
};
static_assert(RefereeStatusTxPacket::LEN ==
              sizeof(RefereeStatusTxPacket::Data_u));
static_assert(RefereeStatusTxPacket::LEN == sizeof(RefereeStatusTxPacket));

class RadarRxPacket {
public:
    static constexpr uint8_t LEN = 52;
    static constexpr uint8_t ID = 0xB5;

    struct ProtoData_s {
        uint8_t radarCmd = 0;
        uint16_t enemyHeroPositionX = 0;
        uint16_t enemyHeroPositionY = 0;
        uint16_t enemyEngineerPositionX = 0;
        uint16_t enemyEngineerPositionY = 0;
        uint16_t enemyInfantry3PositionX = 0;
        uint16_t enemyInfantry3PositionY = 0;
        uint16_t enemyInfantry4PositionX = 0;
        uint16_t enemyInfantry4PositionY = 0;
        uint16_t enemyDronePositionX = 0;
        uint16_t enemyDronePositionY = 0;
        uint16_t enemySentryPositionX = 0;
        uint16_t enemySentryPositionY = 0;
        uint16_t allyHeroPositionX = 0;
        uint16_t allyHeroPositionY = 0;
        uint16_t allyEngineerPositionX = 0;
        uint16_t allyEngineerPositionY = 0;
        uint16_t allyInfantry3PositionX = 0;
        uint16_t allyInfantry3PositionY = 0;
        uint16_t allyInfantry4PositionX = 0;
        uint16_t allyInfantry4PositionY = 0;
        uint16_t allyDronePositionX = 0;
        uint16_t allyDronePositionY = 0;
        uint16_t allySentryPositionX = 0;
        uint16_t allySentryPositionY = 0;
    };
#pragma pack(push, 1)
    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            uint8_t radarCmd;
            uint16_t enemyHeroPositionX;
            uint16_t enemyHeroPositionY;
            uint16_t enemyEngineerPositionX;
            uint16_t enemyEngineerPositionY;
            uint16_t enemyInfantry3PositionX;
            uint16_t enemyInfantry3PositionY;
            uint16_t enemyInfantry4PositionX;
            uint16_t enemyInfantry4PositionY;
            uint16_t enemyDronePositionX;
            uint16_t enemyDronePositionY;
            uint16_t enemySentryPositionX;
            uint16_t enemySentryPositionY;
            uint16_t allyHeroPositionX;
            uint16_t allyHeroPositionY;
            uint16_t allyEngineerPositionX;
            uint16_t allyEngineerPositionY;
            uint16_t allyInfantry3PositionX;
            uint16_t allyInfantry3PositionY;
            uint16_t allyInfantry4PositionX;
            uint16_t allyInfantry4PositionY;
            uint16_t allyDronePositionX;
            uint16_t allyDronePositionY;
            uint16_t allySentryPositionX;
            uint16_t allySentryPositionY;
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)

    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        d.radarCmd = _protoData.radarCmd;
        d.enemyHeroPositionX = _protoData.enemyHeroPositionX;
        d.enemyHeroPositionY = _protoData.enemyHeroPositionY;
        d.enemyEngineerPositionX = _protoData.enemyEngineerPositionX;
        d.enemyEngineerPositionY = _protoData.enemyEngineerPositionY;
        d.enemyInfantry3PositionX = _protoData.enemyInfantry3PositionX;
        d.enemyInfantry3PositionY = _protoData.enemyInfantry3PositionY;
        d.enemyInfantry4PositionX = _protoData.enemyInfantry4PositionX;
        d.enemyInfantry4PositionY = _protoData.enemyInfantry4PositionY;
        d.enemyDronePositionX = _protoData.enemyDronePositionX;
        d.enemyDronePositionY = _protoData.enemyDronePositionY;
        d.enemySentryPositionX = _protoData.enemySentryPositionX;
        d.enemySentryPositionY = _protoData.enemySentryPositionY;
        d.allyHeroPositionX = _protoData.allyHeroPositionX;
        d.allyHeroPositionY = _protoData.allyHeroPositionY;
        d.allyEngineerPositionX = _protoData.allyEngineerPositionX;
        d.allyEngineerPositionY = _protoData.allyEngineerPositionY;
        d.allyInfantry3PositionX = _protoData.allyInfantry3PositionX;
        d.allyInfantry3PositionY = _protoData.allyInfantry3PositionY;
        d.allyInfantry4PositionX = _protoData.allyInfantry4PositionX;
        d.allyInfantry4PositionY = _protoData.allyInfantry4PositionY;
        d.allyDronePositionX = _protoData.allyDronePositionX;
        d.allyDronePositionY = _protoData.allyDronePositionY;
        d.allySentryPositionX = _protoData.allySentryPositionX;
        d.allySentryPositionY = _protoData.allySentryPositionY;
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
            _protoData.radarCmd = _data.content.radarCmd;
            _protoData.enemyHeroPositionX = _data.content.enemyHeroPositionX;
            _protoData.enemyHeroPositionY = _data.content.enemyHeroPositionY;
            _protoData.enemyEngineerPositionX = _data.content.enemyEngineerPositionX;
            _protoData.enemyEngineerPositionY = _data.content.enemyEngineerPositionY;
            _protoData.enemyInfantry3PositionX = _data.content.enemyInfantry3PositionX;
            _protoData.enemyInfantry3PositionY = _data.content.enemyInfantry3PositionY;
            _protoData.enemyInfantry4PositionX = _data.content.enemyInfantry4PositionX;
            _protoData.enemyInfantry4PositionY = _data.content.enemyInfantry4PositionY;
            _protoData.enemyDronePositionX = _data.content.enemyDronePositionX;
            _protoData.enemyDronePositionY = _data.content.enemyDronePositionY;
            _protoData.enemySentryPositionX = _data.content.enemySentryPositionX;
            _protoData.enemySentryPositionY = _data.content.enemySentryPositionY;
            _protoData.allyHeroPositionX = _data.content.allyHeroPositionX;
            _protoData.allyHeroPositionY = _data.content.allyHeroPositionY;
            _protoData.allyEngineerPositionX = _data.content.allyEngineerPositionX;
            _protoData.allyEngineerPositionY = _data.content.allyEngineerPositionY;
            _protoData.allyInfantry3PositionX = _data.content.allyInfantry3PositionX;
            _protoData.allyInfantry3PositionY = _data.content.allyInfantry3PositionY;
            _protoData.allyInfantry4PositionX = _data.content.allyInfantry4PositionX;
            _protoData.allyInfantry4PositionY = _data.content.allyInfantry4PositionY;
            _protoData.allyDronePositionX = _data.content.allyDronePositionX;
            _protoData.allyDronePositionY = _data.content.allyDronePositionY;
            _protoData.allySentryPositionX = _data.content.allySentryPositionX;
            _protoData.allySentryPositionY = _data.content.allySentryPositionY;
        }
    }
};
static_assert(RadarRxPacket::LEN == sizeof(RadarRxPacket::Data_u));
static_assert(RadarRxPacket::LEN == sizeof(RadarRxPacket));

using PcTxPacket = RadarTxPacket;
using PcRxPacket = RadarRxPacket;

namespace RADAR_REFEREE::DebugData {
extern PcRxPacket::ProtoData_s radarRx;
extern PcTxPacket::ProtoData_s radarTx;
extern RadarConfigTxPacket::ProtoData_s radarConfigTx;
extern RefereeStatusTxPacket::ProtoData_s refereeStatusTx;
} // namespace RADAR_REFEREE::DebugData
