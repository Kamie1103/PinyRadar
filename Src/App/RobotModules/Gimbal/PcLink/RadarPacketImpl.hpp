#pragma once

#include <cstdint>

#include "Crc.hpp"

class RadarTxPacket {
public:
    static constexpr uint8_t LEN = 50;
    static constexpr uint8_t ID = 0xA5;

    struct ProtoData_s {
        int stage_remain_time = 0;
        int ally_1_robot_HP = 0;
        int ally_2_robot_HP = 0;
        int ally_3_robot_HP = 0;
        int ally_4_robot_HP = 0;
        int ally_7_robot_HP = 0;
        int ally_outpost_HP = 0;
        int ally_base_HP = 0;
        int dart_remaining_time = 0;
        bool dart_is_attack_target = false;
        bool opponent_hero_is_marked = false;
        bool opponent_engineer_is_marked = false;
        bool opponent_infantry_3_is_marked = false;
        bool opponent_infantry_4_is_marked = false;
        bool opponent_sentry_is_marked = false;
        int double_vulnerability_chance = 0;
        bool double_vulnerability_active = false;
    };
#pragma pack(push, 1)
    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            int stage_remain_time;
            int ally_1_robot_HP;
            int ally_2_robot_HP;
            int ally_3_robot_HP;
            int ally_4_robot_HP;
            int ally_7_robot_HP;
            int ally_outpost_HP;
            int ally_base_HP;
            int dart_remaining_time;
            bool dart_is_attack_target;
            bool opponent_hero_is_marked;
            bool opponent_engineer_is_marked;
            bool opponent_infantry_3_is_marked;
            bool opponent_infantry_4_is_marked;
            bool opponent_sentry_is_marked;
            int double_vulnerability_chance;
            bool double_vulnerability_active;
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)

    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        d.stage_remain_time = _protoData.stage_remain_time;
        d.ally_1_robot_HP = _protoData.ally_1_robot_HP;
        d.ally_2_robot_HP = _protoData.ally_2_robot_HP;
        d.ally_3_robot_HP = _protoData.ally_3_robot_HP;
        d.ally_4_robot_HP = _protoData.ally_4_robot_HP;
        d.ally_7_robot_HP = _protoData.ally_7_robot_HP;
        d.ally_outpost_HP = _protoData.ally_outpost_HP;
        d.ally_base_HP = _protoData.ally_base_HP;
        d.dart_remaining_time = _protoData.dart_remaining_time;
        d.dart_is_attack_target = _protoData.dart_is_attack_target;
        d.opponent_hero_is_marked = _protoData.opponent_hero_is_marked;
        d.opponent_engineer_is_marked = _protoData.opponent_engineer_is_marked;
        d.opponent_infantry_3_is_marked = _protoData.opponent_infantry_3_is_marked;
        d.opponent_infantry_4_is_marked = _protoData.opponent_infantry_4_is_marked;
        d.opponent_sentry_is_marked = _protoData.opponent_sentry_is_marked;
        d.double_vulnerability_chance = _protoData.double_vulnerability_chance;
        d.double_vulnerability_active = _protoData.double_vulnerability_active;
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
            _protoData.stage_remain_time = _data.content.stage_remain_time;
            _protoData.ally_1_robot_HP = _data.content.ally_1_robot_HP;
            _protoData.ally_2_robot_HP = _data.content.ally_2_robot_HP;
            _protoData.ally_3_robot_HP = _data.content.ally_3_robot_HP;
            _protoData.ally_4_robot_HP = _data.content.ally_4_robot_HP;
            _protoData.ally_7_robot_HP = _data.content.ally_7_robot_HP;
            _protoData.ally_outpost_HP = _data.content.ally_outpost_HP;
            _protoData.ally_base_HP = _data.content.ally_base_HP;
            _protoData.dart_remaining_time = _data.content.dart_remaining_time;
            _protoData.dart_is_attack_target = _data.content.dart_is_attack_target;
            _protoData.opponent_hero_is_marked = _data.content.opponent_hero_is_marked;
            _protoData.opponent_engineer_is_marked = _data.content.opponent_engineer_is_marked;
            _protoData.opponent_infantry_3_is_marked =
                    _data.content.opponent_infantry_3_is_marked;
            _protoData.opponent_infantry_4_is_marked =
                    _data.content.opponent_infantry_4_is_marked;
            _protoData.opponent_sentry_is_marked = _data.content.opponent_sentry_is_marked;
            _protoData.double_vulnerability_chance =
                    _data.content.double_vulnerability_chance;
            _protoData.double_vulnerability_active =
                    _data.content.double_vulnerability_active;
        }
    }
};
static_assert(sizeof(bool) == 1, "Packet wire format expects 1-byte bool fields.");
static_assert(RadarTxPacket::LEN == sizeof(RadarTxPacket::Data_u));
static_assert(RadarTxPacket::LEN == sizeof(RadarTxPacket));

class RadarRxPacket {
public:
    static constexpr uint8_t LEN = 100;
    static constexpr uint8_t ID = 0x5A;

    struct ProtoData_s {
        bool radar_cmd = false;
        int opponent_hero_position_x = 0;
        int opponent_hero_position_y = 0;
        int opponent_engineer_position_x = 0;
        int opponent_engineer_position_y = 0;
        int opponent_infantry_3_position_x = 0;
        int opponent_infantry_3_position_y = 0;
        int opponent_infantry_4_position_x = 0;
        int opponent_infantry_4_position_y = 0;
        int opponent_aerial_position_x = 0;
        int opponent_aerial_position_y = 0;
        int opponent_sentry_position_x = 0;
        int opponent_sentry_position_y = 0;
        int ally_hero_position_x = 0;
        int ally_hero_position_y = 0;
        int ally_engineer_position_x = 0;
        int ally_engineer_position_y = 0;
        int ally_infantry_3_position_x = 0;
        int ally_infantry_3_position_y = 0;
        int ally_infantry_4_position_x = 0;
        int ally_infantry_4_position_y = 0;
        int ally_aerial_position_x = 0;
        int ally_aerial_position_y = 0;
        int ally_sentry_position_x = 0;
        int ally_sentry_position_y = 0;
    };
#pragma pack(push, 1)
    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            bool radar_cmd;
            int opponent_hero_position_x;
            int opponent_hero_position_y;
            int opponent_engineer_position_x;
            int opponent_engineer_position_y;
            int opponent_infantry_3_position_x;
            int opponent_infantry_3_position_y;
            int opponent_infantry_4_position_x;
            int opponent_infantry_4_position_y;
            int opponent_aerial_position_x;
            int opponent_aerial_position_y;
            int opponent_sentry_position_x;
            int opponent_sentry_position_y;
            int ally_hero_position_x;
            int ally_hero_position_y;
            int ally_engineer_position_x;
            int ally_engineer_position_y;
            int ally_infantry_3_position_x;
            int ally_infantry_3_position_y;
            int ally_infantry_4_position_x;
            int ally_infantry_4_position_y;
            int ally_aerial_position_x;
            int ally_aerial_position_y;
            int ally_sentry_position_x;
            int ally_sentry_position_y;
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)

    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        d.radar_cmd = _protoData.radar_cmd;
        d.opponent_hero_position_x = _protoData.opponent_hero_position_x;
        d.opponent_hero_position_y = _protoData.opponent_hero_position_y;
        d.opponent_engineer_position_x = _protoData.opponent_engineer_position_x;
        d.opponent_engineer_position_y = _protoData.opponent_engineer_position_y;
        d.opponent_infantry_3_position_x = _protoData.opponent_infantry_3_position_x;
        d.opponent_infantry_3_position_y = _protoData.opponent_infantry_3_position_y;
        d.opponent_infantry_4_position_x = _protoData.opponent_infantry_4_position_x;
        d.opponent_infantry_4_position_y = _protoData.opponent_infantry_4_position_y;
        d.opponent_aerial_position_x = _protoData.opponent_aerial_position_x;
        d.opponent_aerial_position_y = _protoData.opponent_aerial_position_y;
        d.opponent_sentry_position_x = _protoData.opponent_sentry_position_x;
        d.opponent_sentry_position_y = _protoData.opponent_sentry_position_y;
        d.ally_hero_position_x = _protoData.ally_hero_position_x;
        d.ally_hero_position_y = _protoData.ally_hero_position_y;
        d.ally_engineer_position_x = _protoData.ally_engineer_position_x;
        d.ally_engineer_position_y = _protoData.ally_engineer_position_y;
        d.ally_infantry_3_position_x = _protoData.ally_infantry_3_position_x;
        d.ally_infantry_3_position_y = _protoData.ally_infantry_3_position_y;
        d.ally_infantry_4_position_x = _protoData.ally_infantry_4_position_x;
        d.ally_infantry_4_position_y = _protoData.ally_infantry_4_position_y;
        d.ally_aerial_position_x = _protoData.ally_aerial_position_x;
        d.ally_aerial_position_y = _protoData.ally_aerial_position_y;
        d.ally_sentry_position_x = _protoData.ally_sentry_position_x;
        d.ally_sentry_position_y = _protoData.ally_sentry_position_y;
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
            _protoData.radar_cmd = _data.content.radar_cmd;
            _protoData.opponent_hero_position_x = _data.content.opponent_hero_position_x;
            _protoData.opponent_hero_position_y = _data.content.opponent_hero_position_y;
            _protoData.opponent_engineer_position_x =
                    _data.content.opponent_engineer_position_x;
            _protoData.opponent_engineer_position_y =
                    _data.content.opponent_engineer_position_y;
            _protoData.opponent_infantry_3_position_x =
                    _data.content.opponent_infantry_3_position_x;
            _protoData.opponent_infantry_3_position_y =
                    _data.content.opponent_infantry_3_position_y;
            _protoData.opponent_infantry_4_position_x =
                    _data.content.opponent_infantry_4_position_x;
            _protoData.opponent_infantry_4_position_y =
                    _data.content.opponent_infantry_4_position_y;
            _protoData.opponent_aerial_position_x =
                    _data.content.opponent_aerial_position_x;
            _protoData.opponent_aerial_position_y =
                    _data.content.opponent_aerial_position_y;
            _protoData.opponent_sentry_position_x =
                    _data.content.opponent_sentry_position_x;
            _protoData.opponent_sentry_position_y =
                    _data.content.opponent_sentry_position_y;
            _protoData.ally_hero_position_x = _data.content.ally_hero_position_x;
            _protoData.ally_hero_position_y = _data.content.ally_hero_position_y;
            _protoData.ally_engineer_position_x = _data.content.ally_engineer_position_x;
            _protoData.ally_engineer_position_y = _data.content.ally_engineer_position_y;
            _protoData.ally_infantry_3_position_x =
                    _data.content.ally_infantry_3_position_x;
            _protoData.ally_infantry_3_position_y =
                    _data.content.ally_infantry_3_position_y;
            _protoData.ally_infantry_4_position_x =
                    _data.content.ally_infantry_4_position_x;
            _protoData.ally_infantry_4_position_y =
                    _data.content.ally_infantry_4_position_y;
            _protoData.ally_aerial_position_x = _data.content.ally_aerial_position_x;
            _protoData.ally_aerial_position_y = _data.content.ally_aerial_position_y;
            _protoData.ally_sentry_position_x = _data.content.ally_sentry_position_x;
            _protoData.ally_sentry_position_y = _data.content.ally_sentry_position_y;
        }
    }
};
static_assert(RadarRxPacket::LEN == sizeof(RadarRxPacket::Data_u));
static_assert(RadarRxPacket::LEN == sizeof(RadarRxPacket));

using PcTxPacket = RadarTxPacket;
using PcRxPacket = RadarRxPacket;

namespace GIMBAL::DebugData {
extern PcRxPacket::ProtoData_s radarRx;
extern PcTxPacket::ProtoData_s radarTx;
} // namespace GIMBAL::DebugData
