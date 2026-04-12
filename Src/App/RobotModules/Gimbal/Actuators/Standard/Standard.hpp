#pragma once

#include "Gimbal.hpp"

#include "IMotor.hpp"
#include "PidBasic.hpp"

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
    void runControl();
    void update(void *_param);

    void setZeroPoints(float _pitchZeroRad, float _yawZeroRad);
    void setLimits(float _pitchMinRad, float _pitchMaxRad,
                   float _yawMinRad, float _yawMaxRad);

private:
    Motors_s motors_;

    static constexpr float CTRL_DT_S = 0.002f;
    static constexpr float CTRL_MAX_SPEED_RADPS = 0.8726646259f;

    static constexpr float PITCH_LIMIT_MIN_RAD = -0.5235987756f;
    static constexpr float PITCH_LIMIT_MAX_RAD = 0.5235987756f;
    static constexpr float YAW_LIMIT_MIN_RAD = -3.1415926536f;
    static constexpr float YAW_LIMIT_MAX_RAD = 3.1415926536f;

    static constexpr float TRACK_LEAD_TIME_S = 0.02f;
    static constexpr float TRACK_X_GAIN = 1.0f;
    static constexpr float TRACK_Y_GAIN = 1.0f;
    static constexpr float TRACK_VX_GAIN = 1.0f;
    static constexpr float TRACK_VY_GAIN = 1.0f;

    static constexpr float PITCH_PID_KP = 4.0f;
    static constexpr float PITCH_PID_KI = 0.0f;
    static constexpr float PITCH_PID_KD = 0.0f;
    static constexpr float YAW_PID_KP = 4.0f;
    static constexpr float YAW_PID_KI = 0.0f;
    static constexpr float YAW_PID_KD = 0.0f;

    PositionalPid pitchPosPid_{ PITCH_PID_KP, PITCH_PID_KI, PITCH_PID_KD, CTRL_DT_S, 0.0f, CTRL_MAX_SPEED_RADPS,
                                0.0f };
    PositionalPid yawPosPid_{ YAW_PID_KP, YAW_PID_KI, YAW_PID_KD, CTRL_DT_S, 0.0f, CTRL_MAX_SPEED_RADPS, 0.0f };

    float pitchLimitMinRad_ = PITCH_LIMIT_MIN_RAD;
    float pitchLimitMaxRad_ = PITCH_LIMIT_MAX_RAD;
    float yawLimitMinRad_ = YAW_LIMIT_MIN_RAD;
    float yawLimitMaxRad_ = YAW_LIMIT_MAX_RAD;

    float targetPitchRad_ = 0.0f;
    float targetYawRad_ = 0.0f;

    uint32_t lastControlTick_ = 0;
};

} // namespace GIMBAL
