#pragma once

#include <cstdint>

#include "Gimbal.hpp"

#include "IMotor.hpp"

#include "Vision.hpp"

namespace PINYMOTOR::MTMOTOR {
class MTMotor;
}

namespace GIMBAL {

class Standard : public Gimbal {
    struct Motors_s {
        PINYMOTOR::MTMOTOR::MTMotor *pitch = nullptr;
        PINYMOTOR::MTMOTOR::MTMotor *yaw = nullptr;
    };


public:
    static constexpr float PITCH_LAUNCH_ANG = 2.08033204f;
    static constexpr float YAW_LAUNCH_ANG = 4.44295073f;

    static constexpr float PITCH_MOTOR_FREQ = 500.f;
    static constexpr float YAW_MOTOR_FREQ = 500.f;

    static constexpr float YAW_INERTIA = 0.0195103455f;
    static constexpr float YAW_FRICTION = 0.00570616219f;
    static constexpr float YAW_COULOMB = 0.0173312854f;

    // "REVERSE flag" is true when imu and motor have different direction
    static constexpr bool PITCH_REVERSE = false;
    static constexpr bool YAW_REVERSE = false;

    Standard();

    Vision vision;

    PINYMOTOR::IMotor *pitch() const;
    PINYMOTOR::IMotor *yaw() const;

    void stop();
    void enter();
    void update(void *_param);
    void runPositionControl();
    FSMState_e controlState() const;

private:
    // Position-control path (0xA4 absolute position command).
    void clampTargets();
    void pullControlState(void *_param);
    bool hasVisionLock() const;
    void resolveVisionTargets();
    void ctrlPitch(float _targetPitchRad);
    void ctrlYaw(float _targetYawRad);

    // Feedback path (plant -> vision tx)
    void updateVisionFeedback();

    Motors_s motors_;

    static constexpr float CTRL_DT_S = 0.002f;
    static constexpr float CTRL_MAX_SPEED_RADPS = 12.0f;

    static constexpr float PITCH_LIMIT_MIN_RAD = -3.14f;
    static constexpr float PITCH_LIMIT_MAX_RAD = 3.14f;
    static constexpr float YAW_LIMIT_MIN_RAD = -3.14f;
    static constexpr float YAW_LIMIT_MAX_RAD = 3.14f;

    static constexpr float TRACK_LEAD_TIME_S = 0.02f;
    static constexpr float TRACK_X_GAIN = 1.0f;
    static constexpr float TRACK_Y_GAIN = 1.0f;
    static constexpr float TRACK_VX_GAIN = 1.0f;
    static constexpr float TRACK_VY_GAIN = 1.0f;

    float targetPitchRad_ = 0.0f;
    float targetYawRad_ = 0.0f;
    FSMState_e controlStateCmd_ = FSMState_e::STOP;

    uint32_t lastControlTick_ = 0;
};

} // namespace GIMBAL
