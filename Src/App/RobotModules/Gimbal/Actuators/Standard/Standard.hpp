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

inline constexpr float INSPECT_YAW_SPEED_RADPS = 0.8f;
inline constexpr float INSPECT_PITCH_SPEED_RADPS = INSPECT_YAW_SPEED_RADPS;
inline constexpr float INSPECT_ARRIVE_TOL_RAD = 0.02f;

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

constexpr FSMState_e resolveVisionControlState(bool _receiverRecent,
                                               uint8_t _setzero,
                                               uint8_t _enable)
{
    if (!_receiverRecent || _setzero != 0U || _enable == 0U) {
        return FSMState_e::STOP;
    }
    return FSMState_e::AUTO;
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
#if GIMBAL_ENABLE_RADAR_LINK
    PcLink radarLink;
#endif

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
    void resolveVisionTargets();
    void ctrlPitch(float _targetPitchRad);
    void ctrlYaw(float _targetYawRad);

    // Feedback path (plant -> vision tx)
    void updateVisionFeedback();

    Motors_s motors_;

    float targetPitchRad_ = 0.0f;
    float targetYawRad_ = 0.0f;
    FSMState_e controlStateCmd_ = FSMState_e::STOP;

    uint32_t lastControlTick_ = 0;
    bool lastVisionSetzero_ = false;
    bool lastVisionMotorReset_ = false;
    bool inspectYawToLeft_ = true;
    bool inspectPitchToHigh_ = true;
    VisionTarget_s visionTargetDebug_{};
};

} // namespace GIMBAL
