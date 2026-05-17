#pragma once

#include <algorithm>
#include <cstdint>

#include "Gimbal.hpp"

#include "IMotor.hpp"

#include "Vision.hpp"

namespace PINYMOTOR::MTMOTOR {
class MTMotor;
}

namespace GIMBAL {

inline constexpr float PITCH_MOTOR_FREQ = 500.0f;
inline constexpr float YAW_MOTOR_FREQ = 500.0f;

// "REVERSE flag" is true when imu and motor have different direction.
inline constexpr bool PITCH_REVERSE = false;
inline constexpr bool YAW_REVERSE = false;

inline constexpr float PITCH_LIMIT_MIN_RAD = -0.03f;
inline constexpr float PITCH_LIMIT_MAX_RAD = 0.03f;
inline constexpr float YAW_LIMIT_RIGHT_RAD = -0.4f;
inline constexpr float YAW_LIMIT_LEFT_RAD = 0.0f;

inline constexpr float CTRL_MAX_SPEED_RADPS = 12.0f;
inline constexpr float VISION_MIN_FREQ_HZ = 1.0f;
inline constexpr uint32_t VISION_RX_TIMEOUT_MS = 200U;
inline constexpr float VISION_SAFETY_YAW_MAX_SLEW_RADPS = 3.0f;
inline constexpr float VISION_SAFETY_PITCH_MAX_SLEW_RADPS = 2.0f;
inline constexpr uint32_t VISION_TIMESTAMP_REPEAT_LIMIT = 50U;
inline constexpr uint32_t VISION_SETZERO_DEBOUNCE_MS = 50U;
inline constexpr uint32_t VISION_MOTOR_RESET_DEBOUNCE_MS = 50U;
inline constexpr uint32_t VISION_COMMAND_COOLDOWN_MS = 1000U;

inline constexpr float INSPECT_YAW_SPEED_RADPS = 0.8f;
inline constexpr float INSPECT_PITCH_SPEED_RADPS = INSPECT_YAW_SPEED_RADPS;
inline constexpr float INSPECT_ARRIVE_TOL_RAD = 0.02f;

inline constexpr float RC_MAX_SPEED_RADPS = 2.0f;

struct InspectAxisEndpointTarget_s {
    float targetRad = 0.0f;
    bool toUpper = true;
};

constexpr float clampInspectAxisTarget(float _targetRad, float _lowerLimitRad,
                                       float _upperLimitRad)
{
    const float minRad = std::min(_lowerLimitRad, _upperLimitRad);
    const float maxRad = std::max(_lowerLimitRad, _upperLimitRad);
    return std::clamp(_targetRad, minRad, maxRad);
}

constexpr bool inspectEndpointReached(bool _toUpper, float _measuredRad, float _targetRad,
                                      float _arriveTolRad)
{
    const float arriveTolRad = std::max(_arriveTolRad, 0.0f);
    return _toUpper ? _measuredRad >= (_targetRad - arriveTolRad) :
                      _measuredRad <= (_targetRad + arriveTolRad);
}

constexpr InspectAxisEndpointTarget_s resolveInspectAxisEndpointTarget(bool _toUpper,
                                                                       float _measuredRad,
                                                                       float _lowerLimitRad,
                                                                       float _upperLimitRad,
                                                                       float _arriveTolRad)
{
    const float minRad = std::min(_lowerLimitRad, _upperLimitRad);
    const float maxRad = std::max(_lowerLimitRad, _upperLimitRad);
    InspectAxisEndpointTarget_s result{
        .targetRad = _toUpper ? maxRad : minRad,
        .toUpper = _toUpper,
    };

    if (inspectEndpointReached(result.toUpper, _measuredRad, result.targetRad,
                               _arriveTolRad)) {
        result.toUpper = !result.toUpper;
        result.targetRad = result.toUpper ? maxRad : minRad;
    }

    return result;
}

constexpr float mapRcKnobToTarget(uint16_t _rawValue, uint16_t _rawMin,
                                  uint16_t _rawMax, float _targetMin,
                                  float _targetMax)
{
    if (_rawMax <= _rawMin) {
        return _targetMin;
    }

    const uint16_t raw = std::clamp(_rawValue, _rawMin, _rawMax);
    const float ratio = static_cast<float>(raw - _rawMin) /
                        static_cast<float>(_rawMax - _rawMin);
    return _targetMin + (_targetMax - _targetMin) * ratio;
}

constexpr FSMState_e resolveVisionControlState(bool _receiverRecent,
                                               uint8_t _setzero,
                                               uint8_t _enable)
{
    if (!_receiverRecent || _setzero != 0U || _enable == 0U) {
        return FSMState_e::STOP;
    }
    return FSMState_e::AUTO;
}

constexpr FSMState_e resolveVisionPromotedState(FSMState_e _currentState,
                                                bool _receiverRecent,
                                                uint8_t _setzero,
                                                uint8_t _enable)
{
    const FSMState_e visionState =
            resolveVisionControlState(_receiverRecent, _setzero, _enable);
    if (visionState == FSMState_e::AUTO) {
        return FSMState_e::AUTO;
    }
    if (_currentState == FSMState_e::AUTO) {
        return FSMState_e::STOP;
    }
    return _currentState;
}

struct VisionSafetyDebug_s {
    uint32_t lastUpdateTick = 0U;
    uint32_t lastReasonFlags = 0U;
    uint32_t lastVisionRxTick = 0U;
    uint32_t lastPcTimestamp = 0U;
    uint32_t timestampRepeatFrames = 0U;
    uint32_t timestampAnomalyCount = 0U;
    uint32_t targetSlewLimitedCount = 0U;
    uint32_t commandCooldownCount = 0U;
    uint32_t setzeroDebounceCount = 0U;
    uint32_t setzeroExecuteCount = 0U;
    uint32_t motorResetDebounceCount = 0U;
    uint32_t motorResetExecuteCount = 0U;
    uint32_t motorErrorStopCount = 0U;
    uint32_t cooldownUntilTick = 0U;
    float rawYawRad = 0.0f;
    float rawPitchRad = 0.0f;
    float limitedYawRad = 0.0f;
    float limitedPitchRad = 0.0f;
    float maxYawStepRad = 0.0f;
    float maxPitchStepRad = 0.0f;
    uint16_t yawErrorState = 0U;
    uint16_t pitchErrorState = 0U;
    bool targetLimited = false;
    bool timestampOk = true;
    bool commandCooldownActive = false;
    bool setzeroDebouncing = false;
    bool motorResetDebouncing = false;
};

namespace DebugData {
extern VisionSafetyDebug_s visionSafety;
}

class Standard : public Gimbal {
    struct Motors_s {
        PINYMOTOR::MTMOTOR::MTMotor *pitch = nullptr;
        PINYMOTOR::MTMOTOR::MTMotor *yaw = nullptr;
    };

    struct GimbalFeedback_s {
        float yawRad = 0.0f;
        float pitchRad = 0.0f;
    };


public:
    Standard();

    Vision vision;

    PINYMOTOR::IMotor *pitch() const;
    PINYMOTOR::IMotor *yaw() const;
    const VisionTarget_s &visionTargetDebug() const;

    void stop();
    void enter();
    void update(void *_param);
    void runPositionControl();
    void runInspectControl();
    FSMState_e controlState() const;

private:
    // Position-control path (0xA4 absolute position command).
    void clampTargets();
    void refreshDebugMotorData() const;
    void pullControlState(void *_param);
    GimbalFeedback_s gimbalFeedback() const;
    void applyVisionControl();
    bool applyVisionSafety(const VisionRxPacket::ProtoData_s &_pcCtrl,
                           uint32_t _now);
    bool updateVisionTimestampSafety(const VisionRxPacket::ProtoData_s &_pcCtrl,
                                     uint32_t _now);
    bool handleVisionSetzeroCommand(const VisionRxPacket::ProtoData_s &_pcCtrl,
                                    uint32_t _now);
    bool handleVisionMotorResetCommand(const VisionRxPacket::ProtoData_s &_pcCtrl,
                                       uint32_t _now);
    bool visionCommandCooldownActive(uint32_t _now) const;
    bool stopOnMotorError();
    float slewLimitTarget(float _current, float _target, float _maxStep,
                          bool &_limited) const;
    void resolveVisionTargets();
    void ctrlPitch(float _targetPitchRad);
    void ctrlYaw(float _targetYawRad);
    void noteFaultEvent(uint32_t _reasonFlags);
    uint32_t consumeFaultEvents();
    void recordFaultSnapshot(uint32_t _reasonFlags);

    // Feedback path (plant -> vision tx)
    void updateVisionFeedback();

    Motors_s motors_;

    float targetPitchRad_ = 0.0f;
    float targetYawRad_ = 0.0f;
    FSMState_e controlStateCmd_ = FSMState_e::STOP;

    // RC absolute position target from LD/RD knobs.
    float rcYawTargetRad_ = 0.0f;
    float rcPitchTargetRad_ = 0.0f;

    uint32_t lastControlTick_ = 0;
    bool lastVisionSetzero_ = false;
    bool lastVisionMotorReset_ = false;
    bool visionSafetyTargetValid_ = false;
    bool setzeroCommandLatched_ = false;
    bool motorResetCommandLatched_ = false;
    bool setzeroDebounceActive_ = false;
    bool motorResetDebounceActive_ = false;
    bool timestampAnomalyLatched_ = false;
    bool commandCooldownLatched_ = false;
    bool motorErrorStopLatched_ = false;
    bool targetSlewLimitLatched_ = false;
    bool inspectYawToLeft_ = true;
    bool inspectPitchToHigh_ = true;
    uint32_t pendingFaultEvents_ = 0U;
    uint32_t lastVisionRxTick_ = 0U;
    uint32_t lastVisionPcTimestamp_ = 0U;
    uint32_t timestampRepeatFrames_ = 0U;
    uint32_t lastVisionSafetyTick_ = 0U;
    uint32_t visionCommandCooldownUntilTick_ = 0U;
    uint32_t setzeroDebounceStartTick_ = 0U;
    uint32_t motorResetDebounceStartTick_ = 0U;
    VisionTarget_s visionTargetDebug_{};
};

} // namespace GIMBAL
