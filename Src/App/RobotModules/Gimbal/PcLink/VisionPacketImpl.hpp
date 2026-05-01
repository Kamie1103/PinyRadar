#pragma once

#include <cstdint>
#include <cstring>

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
        uint8_t reserved:6;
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
            uint8_t reserved:6;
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

inline constexpr float degreesToRadians(float _deg)
{
    return _deg * VISION_DEG_TO_RAD;
}

inline constexpr float radiansToDegrees(float _rad)
{
    return _rad * VISION_RAD_TO_DEG;
}

template <typename PacketT> class PacketStreamAssembler {
public:
    using Data = typename PacketT::Data_u;

    bool push(uint8_t _byte, Data &_frame)
    {
        lastRejected_ = false;
        if (offset_ == 0U && _byte != PacketT::ID) {
            return false;
        }

        buffer_.bytes[offset_++] = _byte;
        if (offset_ < PacketT::LEN) {
            return false;
        }

        const bool valid = PacketT::validate(buffer_);
        if (valid) {
            std::memcpy(_frame.bytes, buffer_.bytes, PacketT::LEN);
        } else {
            lastRejected_ = true;
        }
        reset();
        return valid;
    }

    void reset() { offset_ = 0U; }
    bool lastRejected() const { return lastRejected_; }

private:
    Data buffer_{};
    uint16_t offset_ = 0U;
    bool lastRejected_ = false;
};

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

inline constexpr uint8_t MOTOR_PID_DEBUG_COUNT = 7;
inline constexpr uint8_t MOTOR_PID_AXIS_NONE = 0;
inline constexpr uint8_t MOTOR_PID_AXIS_PITCH = 1;
inline constexpr uint8_t MOTOR_PID_AXIS_YAW = 2;
inline constexpr uint8_t MOTOR_PID_INDEX_NONE = 0;

struct MotorPidDebug_s {
    float currentKp = 0.0f;
    float currentKi = 0.0f;
    float speedKp = 0.0f;
    float speedKi = 0.0f;
    float positionKp = 0.0f;
    float positionKi = 0.0f;
    float positionKd = 0.0f;
    uint8_t validMask = 0;
};

struct VisionTxFrameDebug_s {
    uint8_t header = 0;
    float anglePitch = 0.0f;
    float angleYaw = 0.0f;
    uint32_t timestamp = 0;
    uint16_t checksum = 0;
};

struct VisionRxFrameDebug_s {
    uint8_t header = 0;
    uint8_t flag = 0;
    uint8_t setzero = 0;
    uint8_t enable = 0;
    uint8_t reserved = 0;
    float pitch = 0.0f;
    float yaw = 0.0f;
    uint32_t timestamp = 0;
    uint16_t checksum = 0;
};

inline constexpr uint8_t VISION_COMM_RAW_SNAPSHOT_LEN = 32;

struct VisionCommTxStats_s {
    uint32_t attemptCnt = 0;
    uint32_t okCnt = 0;
    uint32_t failCnt = 0;
    uint32_t lastLen = 0;
};

struct VisionCommRxUsbStats_s {
    uint32_t cbCnt = 0;
    uint32_t byteCnt = 0;
    uint32_t lenMatchCnt = 0;
    uint32_t lenMismatchCnt = 0;
    uint32_t lastLen = 0;
    uint32_t expectedLen = 0;
    uint32_t firstByte = 0;
};

struct VisionCommRxFrameStats_s {
    uint32_t okCnt = 0;
    uint32_t rejectCnt = 0;
    uint32_t queueOkCnt = 0;
    uint32_t queueFailCnt = 0;
    uint32_t lastCrcOk = 0;
    uint32_t lastQueueResult = 0;
};

struct VisionCommLastRxFrame_s {
    uint32_t rawLen = 0;
    uint8_t header = 0;
    uint8_t flag = 0;
    uint8_t setzero = 0;
    uint8_t enable = 0;
    uint8_t reserved = 0;
    float pitch = 0.0f;
    float yaw = 0.0f;
    uint32_t timestamp = 0;
    uint16_t checksum = 0;
    uint8_t raw[VISION_COMM_RAW_SNAPSHOT_LEN] = {};
};

struct VisionCommStats_s {
    VisionCommTxStats_s tx{};
    VisionCommRxUsbStats_s rxUsb{};
    VisionCommRxFrameStats_s rxFrame{};
    VisionCommLastRxFrame_s lastRxFrame{};
};

namespace DebugData {
extern VisionRxFrameDebug_s visionRx;
extern VisionTxFrameDebug_s visionTx;
extern volatile VisionCommStats_s visionCommStats;
extern PINYMOTOR::Data_s yawMotor;
extern PINYMOTOR::Data_s pitchMotor;
extern bool manualMotorEnable;
extern float manualYawRad;
extern float manualPitchRad;
extern float manualMaxSpeedRadps;
extern float ctrlMaxSpeedRadps;
extern float inspectYawSpeedRadps;
extern float inspectPitchSpeedRadps;
extern bool overrideStateEnable;
extern FSMState_e overrideState;
extern volatile bool readMotorPidRequest;
extern volatile bool motorPidReadBusy;
extern volatile bool motorPidReadDone;
extern volatile bool motorPidReadFailed;
extern uint8_t motorPidReadFailAxis;
extern uint8_t motorPidReadFailIndex;
extern uint32_t motorPidReadTimestamp;
extern MotorPidDebug_s pitchPid;
extern MotorPidDebug_s yawPid;
extern volatile bool motorPidAutoSyncEnable;
extern volatile bool motorPidSyncBusy;
extern volatile bool motorPidSyncFailed;
extern uint8_t motorPidSyncAxis;
extern uint8_t motorPidSyncIndex;
extern uint32_t motorPidSyncTimestamp;
extern volatile bool yawMotorResetRequest;
extern volatile bool pitchMotorResetRequest;
} // namespace DebugData

} // namespace GIMBAL
