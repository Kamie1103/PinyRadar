#pragma once

#include <array>

#include "IMotor.hpp"
#include "FreeRTOS.h"
#include "MTMotorMsg.hpp"
#include "message_buffer.h"

namespace PINYMOTOR::MTMOTOR {

struct Status_s {
    uint16_t speedMaxDps = 0;
    float currentMaxA = 0.0f;
    float torqueMaxNm = 0.0f;
    uint8_t polePairs = 0;
    float innerReductionRatio = 1.0f;
    float torqueConstantNmPerA = 0.0f;

    constexpr Status_s() = default;

    constexpr Status_s(uint16_t _speedMaxDps, float _currentMaxA,
                       float _torqueMaxNm, uint8_t _polePairs,
                       float _innerReductionRatio,
                       float _torqueConstantNmPerA)
            : speedMaxDps(_speedMaxDps),
              currentMaxA(_currentMaxA),
              torqueMaxNm(_torqueMaxNm),
              polePairs(_polePairs),
              innerReductionRatio(_innerReductionRatio),
              torqueConstantNmPerA(_torqueConstantNmPerA)
    {
    }
};

class MTMotor : public IMotor {
public:
    struct SingleEncoderData_s {
        uint16_t encoder = 0;
        uint16_t encoderRaw = 0;
        uint16_t encoderOffset = 0;
    };

    struct PidDebugSnapshot_s {
        float currentKp = 0.0f;
        float currentKi = 0.0f;
        float speedKp = 0.0f;
        float speedKi = 0.0f;
        float positionKp = 0.0f;
        float positionKi = 0.0f;
        float positionKd = 0.0f;
        uint8_t validMask = 0;
        bool busy = false;
        bool done = false;
        bool failed = false;
        uint8_t failIndex = 0;
        uint32_t timestamp = 0;
    };

    MTMotor(const char _name[16], InitConfig_s _config);
    ~MTMotor() override;
    MotorTypeDef_e update() final;

    void overrideStats(const Status_s &_newStats);
    const Status_s &status() const { return status_; }

    bool isEnable() const;
    void overrideReductionRatio(float _newReductionRatio) final;

    bool motorOff();
    bool motorStop();
    bool resetMotor();
    bool readStatus(MotorStatus_s &_status);

    bool positionControlAsync(int32_t _angleCentiDeg,
                              uint16_t _maxSpeedDps);
    bool positionControlAsync(float _degree, uint16_t _maxSpeedDps);

    bool readPID(PIDIndex_e _index);
    bool readPIDs();
    bool writePIDToRam(PIDIndex_e _index, float _value);
    bool writePIDToRom(PIDIndex_e _index, float _value);
    float pid(PIDIndex_e _index) const;
    bool requestPidDebugRead();
    const PidDebugSnapshot_s &pidDebugSnapshot() const;

    bool readMultiTurnPosition(int32_t &_position);
    bool requestMultiTurnPosition();
    bool readRawPosition(int32_t &_rawPosition);
    bool readPositionOffset(int32_t &_offset);
    bool readSingleEncoder(SingleEncoderData_s &_data);

    bool readMultiTurnAngle(double &_angleDeg);
    bool requestMultiTurnAngle();
    bool readSingleCircleAngle(double &_angleDeg);

    bool writeEncoderZeroToRom(uint32_t _offset);
    bool setCurrentAsEncoderZero();
    bool setActiveReplyAngle(bool _enable, uint16_t _cycle10Ms = 1);

    const MotorStatus_s &motorStatus() const { return motorStatus_; }
    uint8_t runMode() const { return runMode_; }

protected:
    void registerRecvCallback(uint16_t _rxId);
    void updateCtrlMode();
    void initModel(int32_t _measureMin, int32_t _measureMax,
                   const Status_s &_stats);

    Status_s status_;

private:
    MotorTypeDef_e ctrl();
    MotorTypeDef_e send(uint16_t _sendId, std::array<uint8_t, 8> _txBuf, uint8_t _len);
    bool sendCommand(Command_e _cmd, std::array<uint8_t, 8> &_txBuf);
    bool sendCommandAndWait(Command_e _cmd, std::array<uint8_t, 8> &_txBuf,
                            uint32_t _timeoutMs = 500);
    bool waitResponse(Command_e _cmd, uint32_t _timeoutMs);
    bool parse(const uint8_t *_rxBuf);
    void parseStatus2(const uint8_t *_rxBuf);
    void updateKinematicState(float _speedDps, float _angleDeg);
    void handlePidDebugReadRequest();


    void disable(std::array<uint8_t, 8> &_txBuf);
    void readState2(std::array<uint8_t, 8> &_txBuf);
    void absPosCtrl(std::array<uint8_t, 8> &_txBuf);
    void speedCtrl(std::array<uint8_t, 8> &_txBuf, int32_t _speedDps,
                   uint8_t _maxTorque = 0);
    void torqueCtrl(std::array<uint8_t, 8> &_txBuf,
                    int16_t _currentCentiAmp);

    MessageBufferHandle_t rxStream_;
    uint16_t ctrlId_ = 0XFFFF;

    std::array<float, 10> pids_{};
    volatile bool pidDebugReadRequested_ = false;
    PidDebugSnapshot_s pidDebugSnapshot_{};
    MotorStatus_s motorStatus_{};
    uint8_t runMode_ = 0;

    int32_t multiPosition_ = 0;
    int32_t rawPosition_ = 0;
    int32_t positionOffset_ = 0;
    SingleEncoderData_s singleEncoder_{};
    double multiAngleDeg_ = 0.0;
    double singleAngleDeg_ = 0.0;
};
} // namespace PINYMOTOR::MTMOTOR
