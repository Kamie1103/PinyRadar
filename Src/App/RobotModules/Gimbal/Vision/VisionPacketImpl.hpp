#pragma once

#include <cstdint>

#include "Crc.hpp"
#include "StmLog.hpp"

class VisionTxPacket {
public:
    static constexpr uint8_t LEN = 12;
    static constexpr uint16_t ID = 0x5A;
    struct ProtoData_s {
        float yaw;
        float pitch;
    };
#pragma pack(push, 1)
    union Data_u {
        struct Data_s {
            uint8_t header;
            uint8_t reserved;
            float yaw;
            float pitch;
            uint16_t checksum;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)
    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        d.reserved = 0;
        d.yaw = _protoData.yaw;
        d.pitch = _protoData.pitch;
        d.checksum = Get_CRC16_Check_Sum(_data.bytes, LEN - 2, CRC16_INIT);
    }
    static void decompress(const Data_u &_data, ProtoData_s &_protoData)
    {
        (void)_data;
        (void)_protoData;
    }
};

class VisionRxPacket {
public:
    static constexpr uint8_t LEN = 20;
    static constexpr uint16_t ID = 0xA5;
    struct ProtoData_s {
        uint8_t detect;
        float x;
        float y;
        float vx;
        float vy;
    };
#pragma pack(push, 1)
    union Data_u {
        struct Data_s {
            uint8_t header;
            uint8_t detect;
            float x;
            float y;
            float vx;
            float vy;
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)
    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        (void)_protoData;
        (void)_data;
    }
    static void decompress(const Data_u &_data, ProtoData_s &_protoData)
    {
        if (_data.content.header == ID && Verify_CRC16_Check_Sum(_data.bytes, LEN)) {
            _protoData.detect = _data.content.detect;
            _protoData.x = _data.content.x;
            _protoData.y = _data.content.y;
            _protoData.vx = _data.content.vx;
            _protoData.vy = _data.content.vy;
        } else {
            LOG::warn("Vision", "wrong SOF or CRC!");
        }
    }
};