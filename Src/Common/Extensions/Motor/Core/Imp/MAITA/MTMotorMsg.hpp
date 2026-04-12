#pragma once

#include <cstdint>

namespace PINYMOTOR::MTMOTOR {

enum class Command_e : uint8_t {
    READ_PID = 0x30,
    WRITE_PID_RAM = 0x31,
    WRITE_PID_ROM = 0x32,
    READ_ACCELERATION = 0x42,
    WRITE_ACCELERATION = 0x43,
    READ_MULTI_POSITION = 0x60,
    READ_RAW_POSITION = 0x61,
    READ_POSITION_OFFSET = 0x62,
    WRITE_ZERO_POINT = 0x63,
    SET_CURRENT_AS_ZERO = 0x64,
    READ_SINGLE_ENCODER = 0x90,
    READ_MULTI_ANGLE = 0x92,
    READ_SINGLE_ANGLE = 0x94,
    READ_STATUS_1 = 0x9A,
    READ_STATUS_2 = 0x9C,
    READ_STATUS_3 = 0x9D,
    MOTOR_OFF = 0x80,
    MOTOR_STOP = 0x81,
    TORQUE_CONTROL = 0xA1,
    SPEED_CONTROL = 0xA2,
    POSITION_CONTROL = 0xA4,
    SINGLE_CIRCLE_POSITION = 0xA6,
    INCREMENTAL_POSITION = 0xA8,
    FORCE_POSITION_CONTROL = 0xA9,
    SYSTEM_MODE = 0x70,
    SYSTEM_RESET = 0x76,
    BRAKE_RELEASE = 0x77,
    BRAKE_LOCK = 0x78,
    READ_RUNTIME = 0xB1,
    READ_VERSION = 0xB2,
    SET_TIMEOUT = 0xB3,
    SET_BAUDRATE = 0xB4,
    READ_MODEL = 0xB5,
    ACTIVE_REPLY = 0xB6,
    FUNCTION_CONTROL = 0x20
};

enum class PIDIndex_e : uint8_t {
    CURRENT_KP = 0x01,
    CURRENT_KI = 0x02,
    SPEED_KP = 0x04,
    SPEED_KI = 0x05,
    POSITION_KP = 0x07,
    POSITION_KI = 0x08,
    POSITION_KD = 0x09
};

inline constexpr PIDIndex_e allPIDIndices[] = {
    PIDIndex_e::CURRENT_KP,
    PIDIndex_e::CURRENT_KI,
    PIDIndex_e::SPEED_KP,
    PIDIndex_e::SPEED_KI,
    PIDIndex_e::POSITION_KP,
    PIDIndex_e::POSITION_KI,
    PIDIndex_e::POSITION_KD,
};

enum class AccelIndex_e : uint8_t {
    POSITION_ACCEL = 0x00,
    POSITION_DECEL = 0x01,
    SPEED_ACCEL = 0x02,
    SPEED_DECEL = 0x03
};

struct MotorStatus_s {
    int8_t temperature = 0;
    int16_t torque_current = 0;
    int16_t speed = 0;
    int16_t angle = 0;
    uint16_t voltage = 0;
    uint16_t error_state = 0;
};

enum class ErrorFlag_e : uint16_t {
    MOTOR_STALL = 0x0002,
    LOW_VOLTAGE = 0x0004,
    OVER_VOLTAGE = 0x0008,
    OVER_CURRENT = 0x0010,
    POWER_LIMIT = 0x0040,
    OVER_SPEED = 0x0100,
    OVER_TEMP = 0x0800,
    MOTOR_TEMP = 0x1000,
    ENCODER_CALIB_ERROR = 0x2000,
    ENCODER_DATA_ERROR = 0x4000,
};

#pragma pack(push, 1)


//  ━━━━━━━━━━━━━━━━━━━ can - 绝对位置闭环控制指令 0xa4 ━━━━━━━━━━━━━━━━━━━
struct TransmitMsg_s {
    uint8_t head = 0xa4; // 命令0xa4              1  Byte
    uint8_t none;        // 保留位                1  Byte
    uint16_t maxspeed;   // 期望关节最大速度      2  Byte
    int32_t pos;         // 期望关节输出位置      4  Byte
}; // 电机控制命令数据包 8 Byte

struct Feedback_s {
    uint8_t head;        // 命令0xa4              1  Byte
    uint8_t temperature; // 温度                  1  Byte
    int16_t iq;          // 转矩电流              2  Byte
    int16_t speed;       // 输出轴转速            2  Byte
    int16_t pos;         // 输出轴角度            2  Byte
}; // 电机反馈数据包 8 Byte

struct FeedbackState2_s {
    uint8_t head;        // 命令 0x9c               1  Byte
    uint8_t temperature; // 温度 1C/LSB             1  Byte
    int16_t iq;          // 转矩电流 0.01A/LSB      2  Byte
    int16_t speed;       // 输出轴转速 1dps/LSB     2  Byte
    int16_t pos;         // 输出轴角度 1degree/LSB  2  Byte
}; // 电机读取状态2

#pragma pack(pop)

} // namespace PINYMOTOR::MTMOTOR
