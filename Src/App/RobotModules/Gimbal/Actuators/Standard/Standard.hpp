#pragma once

#include "Gimbal.hpp"

#include "sdkconfig.h"

#include "IMotor.hpp"

#include "LPF.hpp"

#include "Vision.hpp"

namespace GIMBAL {

class Standard : public Gimbal {
    struct Motors_s {
        PINYMOTOR::IMotor *pitch;
        PINYMOTOR::IMotor *yaw;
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

private:
    Motors_s motors_;
};

} // namespace GIMBAL
