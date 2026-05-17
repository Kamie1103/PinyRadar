#pragma once

#include <array>

#include "IMotor.hpp"
#include "FreeRTOS.h"
#include "MTMotorMsg.hpp"
#include "message_buffer.h"
#include "semphr.h"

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
    enum class ErrorAlertLevel_e : uint8_t {
        NONE = 0,
        LEVEL1 = 1,
        LEVEL2 = 2,
    };

    struct SingleEncoderData_s {
        uint16_t encoder = 0;
        uint16_t encoderRaw = 0;
        uint16_t encoderOffset = 0;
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
    bool readErrorState(uint16_t &_errorState);
    bool requestErrorState();

    bool positionControlAsync(int32_t _angleCentiDeg,
                              uint16_t _maxSpeedDps);
    bool positionControlAsync(float _degree, uint16_t _maxSpeedDps);

    bool readPID(PIDIndex_e _index);
    bool readPIDs();
    bool requestWritePIDToRam(PIDIndex_e _index, float _value);
    bool writePIDToRam(PIDIndex_e _index, float _value);
    bool writePIDToRom(PIDIndex_e _index, float _value);
    float pid(PIDIndex_e _index) const;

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
    uint32_t txFailCount() const { return txFailCount_; }
    uint32_t lastTxStatus() const { return lastTxStatus_; }
    static constexpr double multiTurnAngleRawToDegrees(int32_t _angleRaw);
    static constexpr bool activeAngleReplyRefreshDue(uint32_t _now,
                                                     uint32_t _lastRefreshTick,
                                                     uint32_t _refreshTicks);
    static constexpr bool multiTurnAngleFeedbackExpired(uint32_t _now,
                                                       uint32_t _lastFeedbackTick,
                                                       uint32_t _timeoutTicks);
    static constexpr ErrorAlertLevel_e classifyErrorState(uint16_t _errorState);
    static constexpr uint8_t beepCountForAlert(ErrorAlertLevel_e _level);

    static constexpr uint32_t ACTIVE_ANGLE_REPLY_REFRESH_MS = 500U;
    static constexpr uint32_t MULTI_TURN_ANGLE_FEEDBACK_TIMEOUT_MS = 200U;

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
                            uint32_t _timeoutMs = 50);
    bool waitResponse(Command_e _cmd, uint32_t _timeoutMs);
    bool parse(const uint8_t *_rxBuf);
    void parseStatus2(const uint8_t *_rxBuf);
    void refreshActiveAngleReply(uint32_t _now);
    void refreshMultiTurnAngleFeedbackState(uint32_t _now);
    void noteMultiTurnAngleFeedback(uint32_t _now);
    void updateKinematicState(float _speedDps, float _angleDeg);
    void updateVelocityState(float _speedDps);
    void updateSingleTurnPositionState(float _angleDeg);
    void updateMultiTurnPositionState(float _angleDeg);


    void disable(std::array<uint8_t, 8> &_txBuf);
    void readState2(std::array<uint8_t, 8> &_txBuf);
    void absPosCtrl(std::array<uint8_t, 8> &_txBuf);
    void speedCtrl(std::array<uint8_t, 8> &_txBuf, int32_t _speedDps,
                   uint8_t _maxTorque = 0);
    void torqueCtrl(std::array<uint8_t, 8> &_txBuf,
                    int16_t _currentCentiAmp);

    MessageBufferHandle_t rxStream_;
    SemaphoreHandle_t rxMutex_ = nullptr;
    uint16_t ctrlId_ = 0XFFFF;

    std::array<float, 10> pids_{};
    MotorStatus_s motorStatus_{};
    uint8_t runMode_ = 0;
    uint32_t txFailCount_ = 0U;
    uint32_t lastTxStatus_ = 0U;

    int32_t multiPosition_ = 0;
    int32_t rawPosition_ = 0;
    int32_t positionOffset_ = 0;
    SingleEncoderData_s singleEncoder_{};
    double multiAngleDeg_ = 0.0;
    double singleAngleDeg_ = 0.0;
    uint32_t lastActiveAngleReplyTick_ = 0U;
    uint32_t lastMultiTurnAngleFeedbackTick_ = 0U;
    bool activeAngleReplyDesired_ = false;
    bool preferMultiTurnAngleFeedback_ = false;
    bool multiTurnAngleFeedbackReady_ = false;
};

constexpr double MTMotor::multiTurnAngleRawToDegrees(int32_t _angleRaw)
{
    return static_cast<double>(_angleRaw) * 0.01;
}

constexpr bool MTMotor::activeAngleReplyRefreshDue(uint32_t _now,
                                                   uint32_t _lastRefreshTick,
                                                   uint32_t _refreshTicks)
{
    return _refreshTicks > 0U && (_now - _lastRefreshTick) >= _refreshTicks;
}

constexpr bool MTMotor::multiTurnAngleFeedbackExpired(uint32_t _now,
                                                      uint32_t _lastFeedbackTick,
                                                      uint32_t _timeoutTicks)
{
    return _timeoutTicks > 0U && (_now - _lastFeedbackTick) >= _timeoutTicks;
}

constexpr MTMotor::ErrorAlertLevel_e MTMotor::classifyErrorState(uint16_t _errorState)
{
    constexpr uint16_t level1Mask =
            static_cast<uint16_t>(ErrorFlag_e::LOW_VOLTAGE) |
            static_cast<uint16_t>(ErrorFlag_e::POWER_LIMIT) |
            static_cast<uint16_t>(ErrorFlag_e::OVER_SPEED);
    constexpr uint16_t level2Mask =
            static_cast<uint16_t>(ErrorFlag_e::MOTOR_STALL) |
            static_cast<uint16_t>(ErrorFlag_e::OVER_VOLTAGE) |
            static_cast<uint16_t>(ErrorFlag_e::OVER_CURRENT) |
            static_cast<uint16_t>(ErrorFlag_e::OVER_TEMP) |
            static_cast<uint16_t>(ErrorFlag_e::MOTOR_TEMP) |
            static_cast<uint16_t>(ErrorFlag_e::ENCODER_CALIB_ERROR) |
            static_cast<uint16_t>(ErrorFlag_e::ENCODER_DATA_ERROR);

    if ((_errorState & level2Mask) != 0U) {
        return ErrorAlertLevel_e::LEVEL2;
    }
    if ((_errorState & level1Mask) != 0U) {
        return ErrorAlertLevel_e::LEVEL1;
    }
    return ErrorAlertLevel_e::NONE;
}

constexpr uint8_t MTMotor::beepCountForAlert(ErrorAlertLevel_e _level)
{
    return static_cast<uint8_t>(_level);
}
} // namespace PINYMOTOR::MTMOTOR
