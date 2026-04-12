#include "Standard.hpp"

#include <algorithm>

#include "FreeRTOS.h"
#include "queue.h"

#include "RMD-X2-7.hpp"
#include "RMD-X4-36.hpp"

#include "Bsp_can.hpp"
#include "StmLog.hpp"

#include "./State/State.hpp"

using namespace GIMBAL;
using namespace PINYMOTOR;
using namespace PINYMOTOR::MTMOTOR;

Standard::Standard()
{
    InitConfig_s pitchConfig = {
        .pComHandle = reinterpret_cast<uint32_t *>(&HCAN1),
        .comType = ComType_e::CAN,
        .workMode = WorkMode_e::PDESVDES,
        .offsetId = 1,
        .txFreq = PITCH_MOTOR_FREQ,
        .posPID = nullptr,
        .velPID = nullptr,
        .isReverse = PITCH_REVERSE,
    };
    motors_.pitch = new RMDX436("Pitch", pitchConfig);

    InitConfig_s yawConfig = {
        .pComHandle = reinterpret_cast<uint32_t *>(&HCAN1),
        .comType = ComType_e::CAN,
        .workMode = WorkMode_e::PDESVDES,
        .offsetId = 2,
        .txFreq = YAW_MOTOR_FREQ,
        .posPID = nullptr,
        .velPID = nullptr,
        .isReverse = YAW_REVERSE,
    };
    motors_.yaw = new RMDX27("Yaw", yawConfig);

    setZeroPoints(PITCH_LAUNCH_ANG, YAW_LAUNCH_ANG);
    setLimits(PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD, YAW_LIMIT_MIN_RAD,
              YAW_LIMIT_MAX_RAD);

    msg.state = FSMState_e::STOP;
    msg.roll = 0.0f;
    msg.pitch = 0.0f;
    msg.yaw = 0.0f;

    this->stateFactory_.addState(FSMState_e::STOP, std::make_unique<StopState>(this));
    this->stateFactory_.addState(FSMState_e::RUN, std::make_unique<RunState>(this));
    this->stateFactory_.init(this->stateFactory_.getNextState(FSMState_e::STOP));
}

void Standard::setZeroPoints(float _pitchZeroRad, float _yawZeroRad)
{
    if (motors_.pitch != nullptr) {
        motors_.pitch->setZeroAng(_pitchZeroRad);
        LOG::info("Gimbal", "Pitch zero set to %f rad", motors_.pitch->data().zeroAng);
    }

    if (motors_.yaw != nullptr) {
        motors_.yaw->setZeroAng(_yawZeroRad);
        LOG::info("Gimbal", "Yaw zero set to %f rad", motors_.yaw->data().zeroAng);
    }
}

void Standard::setLimits(float _pitchMinRad, float _pitchMaxRad,
                         float _yawMinRad, float _yawMaxRad)
{
    const auto [pitchMin, pitchMax] = std::minmax(_pitchMinRad, _pitchMaxRad);
    const auto [yawMin, yawMax] = std::minmax(_yawMinRad, _yawMaxRad);

    pitchLimitMinRad_ = pitchMin;
    pitchLimitMaxRad_ = pitchMax;
    yawLimitMinRad_ = yawMin;
    yawLimitMaxRad_ = yawMax;

    targetPitchRad_ = std::clamp(targetPitchRad_, pitchLimitMinRad_, pitchLimitMaxRad_);
    targetYawRad_ = std::clamp(targetYawRad_, yawLimitMinRad_, yawLimitMaxRad_);
}

void Standard::stop()
{
    if (motors_.pitch != nullptr) {
        motors_.pitch->cmd(PINYMOTOR::MotorCmdType_e::OFF);
        motors_.pitch->motorOff();
    }
    if (motors_.yaw != nullptr) {
        motors_.yaw->cmd(PINYMOTOR::MotorCmdType_e::OFF);
        motors_.yaw->motorOff();
    }

    pitchPosPid_.reset();
    yawPosPid_.reset();
}

void Standard::enter()
{
    if (motors_.pitch != nullptr) {
        motors_.pitch->cmd(PINYMOTOR::MotorCmdType_e::ON);
    }
    if (motors_.yaw != nullptr) {
        motors_.yaw->cmd(PINYMOTOR::MotorCmdType_e::ON);
    }

    pitchPosPid_.reset();
    yawPosPid_.reset();

    if (motors_.pitch != nullptr) {
        targetPitchRad_ = std::clamp(motors_.pitch->pos(), pitchLimitMinRad_, pitchLimitMaxRad_);
    }
    if (motors_.yaw != nullptr) {
        targetYawRad_ = std::clamp(motors_.yaw->pos(), yawLimitMinRad_, yawLimitMaxRad_);
    }

    lastControlTick_ = xTaskGetTickCount();
}

void Standard::runControl()
{
    if (motors_.pitch == nullptr || motors_.yaw == nullptr) {
        return;
    }

    const uint32_t now = xTaskGetTickCount();
    if ((now - lastControlTick_) >= pdMS_TO_TICKS(2)) {
        const float targetPitchRad = std::clamp(targetPitchRad_, pitchLimitMinRad_, pitchLimitMaxRad_);
        const float targetYawRad = std::clamp(targetYawRad_, yawLimitMinRad_, yawLimitMaxRad_);

        const float pitchNowRad = motors_.pitch->pos();
        const float yawNowRad = motors_.yaw->pos();

        const float pitchSpeedCmdRadps = pitchPosPid_.calc(targetPitchRad, pitchNowRad);
        const float yawSpeedCmdRadps = yawPosPid_.calc(targetYawRad, yawNowRad);

        motors_.pitch->cmdVel(pitchSpeedCmdRadps);
        motors_.yaw->cmdVel(yawSpeedCmdRadps);

        lastControlTick_ = now;
    }
}

void Standard::update(void *_param)
{
    if (_param != nullptr) {
        MsgBus_s *msgBus = static_cast<MsgBus_s *>(_param);
        GimbalMsg_s latestMsg = msg;
        bool hasNewMsg = false;

        while (xQueueReceive(msgBus->gimbalQueue, &latestMsg, 0) == pdTRUE) {
            hasNewMsg = true;
        }

        if (hasNewMsg) {
            msg = latestMsg;
            targetPitchRad_ = std::clamp(msg.pitch, pitchLimitMinRad_, pitchLimitMaxRad_);
            targetYawRad_ = std::clamp(msg.yaw, yawLimitMinRad_, yawLimitMaxRad_);
        }
    }

    if (vision.pcState == Vision::PCState_e::ONLINE && vision.freq() > 1.0f) {
        const auto &pcCtrl = vision.data();

        if (pcCtrl.detect != 0U) {
            const float yawBase = motors_.yaw != nullptr ? motors_.yaw->pos() : targetYawRad_;
            const float pitchBase = motors_.pitch != nullptr ? motors_.pitch->pos() : targetPitchRad_;

            targetYawRad_ = std::clamp(
                    yawBase + (TRACK_X_GAIN * pcCtrl.x) + (TRACK_VX_GAIN * pcCtrl.vx * TRACK_LEAD_TIME_S),
                    yawLimitMinRad_, yawLimitMaxRad_);
            targetPitchRad_ = std::clamp(
                    pitchBase + (TRACK_Y_GAIN * pcCtrl.y) + (TRACK_VY_GAIN * pcCtrl.vy * TRACK_LEAD_TIME_S),
                    pitchLimitMinRad_, pitchLimitMaxRad_);
            msg.state = FSMState_e::RUN;
        } else {
            if (motors_.pitch != nullptr) {
                targetPitchRad_ = std::clamp(motors_.pitch->pos(), pitchLimitMinRad_, pitchLimitMaxRad_);
            }
            if (motors_.yaw != nullptr) {
                targetYawRad_ = std::clamp(motors_.yaw->pos(), yawLimitMinRad_, yawLimitMaxRad_);
            }
            msg.state = FSMState_e::RUN;
        }
    }

    if (motors_.yaw != nullptr) {
        vision.setData().yaw = motors_.yaw->pos();
    }
    if (motors_.pitch != nullptr) {
        vision.setData().pitch = motors_.pitch->pos();
    }

    this->stateFactory_.update();
}

PINYMOTOR::IMotor *Standard::pitch() const { return motors_.pitch; }
PINYMOTOR::IMotor *Standard::yaw() const { return motors_.yaw; }
