#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <cmath>

#include "Crc.hpp"
#include "Projdefs.hpp"

namespace GIMBAL {
enum class FSMState_e : uint8_t;
}

class VisionTxPacket {
public:
    static constexpr uint8_t LEN = 15;
    static constexpr uint8_t ID = 0x5A;
    struct ProtoData_s {
        float anglePitch;
        float angleYaw;
        uint32_t timestamp;
    };
#pragma pack(push, 1)
    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            float anglePitch;
            float angleYaw;
            uint32_t timestamp; //ms
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)
    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        d.anglePitch = _protoData.anglePitch;
        d.angleYaw = _protoData.angleYaw;
        d.timestamp = _protoData.timestamp;
        d.checksum = Get_CRC16_Check_Sum(_data.bytes, LEN - 2, CRC16_INIT);
    }
    static void decompress(const Data_u &_data, ProtoData_s &_protoData)
    {
        if (validate(_data)) {
            _protoData.anglePitch = _data.content.anglePitch;
            _protoData.angleYaw = _data.content.angleYaw;
            _protoData.timestamp = _data.content.timestamp;
        }
    }
    static bool validate(const Data_u &_data)
    {
        return _data.content.header == ID &&
               Verify_CRC16_Check_Sum(_data.bytes, LEN) != 0U;
    }
};
static_assert(VisionTxPacket::LEN == sizeof(VisionTxPacket::Data_u));

class VisionRxPacket {
public:
    static constexpr uint8_t LEN = 16;
    static constexpr uint8_t ID = 0xA5;
    struct ProtoData_s {
        uint8_t setzero:1;
        uint8_t enable:1;
        uint8_t motorReset:1;
        uint8_t reserved:5;
        float pitch;
        float yaw;
        uint32_t timestamp;
    };
#pragma pack(push, 1)
    union Data_u {
        Data_u() : bytes{} {}
        struct Data_s {
            uint8_t header;
            uint8_t setzero:1;
            uint8_t enable:1;
            uint8_t motorReset:1;
            uint8_t reserved:5;
            float pitch;
            float yaw;
            uint32_t timestamp; //ms
            uint16_t checksum = 0;
        } content;
        uint8_t bytes[LEN];
    } data;
#pragma pack(pop)
    static void compress(const ProtoData_s &_protoData, Data_u &_data)
    {
        Data_u::Data_s &d = _data.content;
        d.header = ID;
        d.setzero = _protoData.setzero ? 1U : 0U;
        d.enable = _protoData.enable ? 1U : 0U;
        d.motorReset = _protoData.motorReset ? 1U : 0U;
        d.reserved = _protoData.reserved;
        d.pitch = _protoData.pitch;
        d.yaw = _protoData.yaw;
        d.timestamp = _protoData.timestamp;
        d.checksum = Get_CRC16_Check_Sum(_data.bytes, LEN - 2, CRC16_INIT);
    }
    static bool validate(const Data_u &_data)
    {
        return _data.content.header == ID && Verify_CRC16_Check_Sum(_data.bytes, LEN) != 0U;
    }
    static void decompress(const Data_u &_data, ProtoData_s &_protoData)
    {
        if (validate(_data)) {
            _protoData.setzero = _data.content.setzero;
            _protoData.enable = _data.content.enable;
            _protoData.motorReset = _data.content.motorReset;
            _protoData.reserved = _data.content.reserved;
            _protoData.pitch = _data.content.pitch;
            _protoData.yaw = _data.content.yaw;
            _protoData.timestamp = _data.content.timestamp;
        }
    }
};
static_assert(VisionRxPacket::LEN == sizeof(VisionRxPacket::Data_u));

namespace GIMBAL {

inline constexpr float VISION_DEG_TO_RAD = 0.017453292519943295769f;
inline constexpr float VISION_RAD_TO_DEG = 57.295779513082320876f;

inline constexpr uint32_t VISION_TARGET_REASON_NONE = 0U;
inline constexpr uint32_t VISION_TARGET_REASON_NON_FINITE = 1U << 0U;
inline constexpr uint32_t VISION_TARGET_REASON_CLAMPED = 1U << 1U;

struct VisionTargetCommand_s {
    bool accepted = false;
    bool rejected = true;
    bool clamped = false;
    uint32_t reasonFlags = VISION_TARGET_REASON_NONE;
    float yawRad = 0.0f;
    float pitchRad = 0.0f;
};

inline constexpr float degreesToRadians(float _deg)
{
    return _deg * VISION_DEG_TO_RAD;
}

inline constexpr float radiansToDegrees(float _rad)
{
    return _rad * VISION_RAD_TO_DEG;
}

inline VisionTargetCommand_s resolveVisionTargetCommand(float _yawDeg,
                                                        float _pitchDeg,
                                                        float _yawMinRad,
                                                        float _yawMaxRad,
                                                        float _pitchMinRad,
                                                        float _pitchMaxRad)
{
    VisionTargetCommand_s result{};

    if (!std::isfinite(_yawDeg) || !std::isfinite(_pitchDeg)) {
        result.reasonFlags |= VISION_TARGET_REASON_NON_FINITE;
        return result;
    }

    const float yawRad = degreesToRadians(_yawDeg);
    const float pitchRad = degreesToRadians(_pitchDeg);
    const float yawLower = std::min(_yawMinRad, _yawMaxRad);
    const float yawUpper = std::max(_yawMinRad, _yawMaxRad);
    const float pitchLower = std::min(_pitchMinRad, _pitchMaxRad);
    const float pitchUpper = std::max(_pitchMinRad, _pitchMaxRad);

    result.yawRad = std::clamp(yawRad, yawLower, yawUpper);
    result.pitchRad = std::clamp(pitchRad, pitchLower, pitchUpper);
    result.clamped = result.yawRad != yawRad || result.pitchRad != pitchRad;
    if (result.clamped) {
        result.reasonFlags |= VISION_TARGET_REASON_CLAMPED;
    }

    result.accepted = true;
    result.rejected = false;
    return result;
}

inline bool consumeVisionMotorResetRequest(bool _receiverRecent,
                                           uint8_t _motorReset,
                                           bool &_lastMotorReset)
{
    if (!_receiverRecent) {
        _lastMotorReset = false;
        return false;
    }

    const bool requested = _motorReset != 0U;
    const bool triggered = requested && !_lastMotorReset;
    _lastMotorReset = requested;
    return triggered;
}

struct VisionTarget_s {
    bool online = false;
    bool detected = false;
    bool locked = false;
    float visionFreqHz = 0.0f;

    float measuredYawRad = 0.0f;
    float measuredPitchRad = 0.0f;
    float rawYawCorrectionRad = 0.0f;
    float rawPitchCorrectionRad = 0.0f;
    float yawCorrectionRad = 0.0f;
    float pitchCorrectionRad = 0.0f;
    float yawRad = 0.0f;
    float pitchRad = 0.0f;
};

struct MotorPidDebug_s {
    float currentKp = 0.0f;
    float currentKi = 0.0f;
    float speedKp = 0.0f;
    float speedKi = 0.0f;
    float positionKp = 0.0f;
    float positionKi = 0.0f;
    float positionKd = 0.0f;
};

struct MotorErrorDebug_s {
    uint16_t errorState = 0;
    uint8_t alertLevel = 0;
    uint8_t beepCount = 0;
    bool requestFailed = false;
    uint32_t timestamp = 0;
};

struct GimbalErrorDebug_s {
    MotorErrorDebug_s pitch{};
    MotorErrorDebug_s yaw{};
};

namespace DebugData {
// extern VisionTxPacket::ProtoData_s visionTx;
// extern VisionRxPacket::ProtoData_s visionRx;
extern PINYMOTOR::Data_s yawMotor;
extern PINYMOTOR::Data_s pitchMotor;
extern GimbalErrorDebug_s gimbalError;
extern bool manualMotorEnable;
extern float manualYawRad;
extern float manualPitchRad;
extern float visionCtrlMaxSpeedRadps;
extern bool overrideStateEnable;
extern FSMState_e overrideState;
extern MotorPidDebug_s pitchPid;
extern MotorPidDebug_s yawPid;
extern volatile bool yawMotorResetRequest;
extern volatile bool pitchMotorResetRequest;
} // namespace DebugData

} // namespace GIMBAL
