#include "Standard.hpp"

#include <algorithm>

#include "FreeRTOS.h"
#include "queue.h"

#include "RMD-X4-36.hpp"
#include "Bsp_can.hpp"

#include "./State/State.hpp"

using namespace GIMBAL;
using namespace PINYMOTOR;
using namespace PINYMOTOR::MTMOTOR;

Standard::Standard()
{
    Power_OUT1_ON();
    Power_OUT2_ON();
    InitConfig_s pitchConfig = {
        .pComHandle = reinterpret_cast<uint32_t *>(&HCAN1),
        .comType = ComType_e::CAN,
        .workMode = WorkMode_e::PDESVDES,
        .offsetId = 0x001,
        .txFreq = PITCH_MOTOR_FREQ,
        .posPID = nullptr,
        .velPID = nullptr,
        .isReverse = PITCH_REVERSE,
    };
    motors_.pitch = new RMDX436("Pitch", pitchConfig);

    InitConfig_s yawConfig = {
        .pComHandle = reinterpret_cast<uint32_t *>(&HCAN2),
        .comType = ComType_e::CAN,
        .workMode = WorkMode_e::PDESVDES,
        .offsetId = 0x002,
        .txFreq = YAW_MOTOR_FREQ,
        .posPID = nullptr,
        .velPID = nullptr,
        .isReverse = YAW_REVERSE,
    };
    motors_.yaw = new RMDX436("Yaw", yawConfig);

    msg.state = FSMState_e::STOP;

    this->stateFactory_.addState(FSMState_e::AUTO, std::make_unique<AutoState>(this));
    this->stateFactory_.addState(FSMState_e::STOP, std::make_unique<StopState>(this));
    this->stateFactory_.addState(FSMState_e::RUN, std::make_unique<RunState>(this));
    this->stateFactory_.init(this->stateFactory_.getNextState(FSMState_e::STOP));
}

void Standard::clampTargets()
{
    targetPitchRad_ = std::clamp(targetPitchRad_, PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD);
    targetYawRad_ = std::clamp(targetYawRad_, YAW_LIMIT_MIN_RAD, YAW_LIMIT_MAX_RAD);
}

FSMState_e Standard::controlState() const { return controlStateCmd_; }

void Standard::pullControlState(void *_param)
{
    if (_param == nullptr) {
        msg.state = controlStateCmd_;
        return;
    }

    auto *msgBus = static_cast<MsgBus_s *>(_param);
    GimbalMsg_s latestMsg{};
    bool hasNewMsg = false;
    while (xQueueReceive(msgBus->gimbalQueue, &latestMsg, 0) == pdTRUE) {
        hasNewMsg = true;
    }

    if (hasNewMsg) {
        controlStateCmd_ = latestMsg.state;
    }
    msg.state = controlStateCmd_;
}

bool Standard::hasVisionLock() const
{
    return vision.pcState == Vision::PCState_e::ONLINE &&
           vision.freq() > 1.0f;
        //    && vision.data().detect != 0U;
}

void Standard::resolveVisionTargets()
{
    if (hasVisionLock()) {
        const auto &pcCtrl = vision.data();
        const float yawBase = motors_.yaw->pos();
        const float pitchBase = motors_.pitch->pos();
        targetYawRad_ = yawBase + (TRACK_X_GAIN * pcCtrl.x) +
                        (TRACK_VX_GAIN * pcCtrl.vx * TRACK_LEAD_TIME_S);
        targetPitchRad_ = pitchBase + (TRACK_Y_GAIN * pcCtrl.y) +
                          (TRACK_VY_GAIN * pcCtrl.vy * TRACK_LEAD_TIME_S);
        controlStateCmd_ = FSMState_e::AUTO;
        return;
    }

    targetPitchRad_ = motors_.pitch->pos();
    targetYawRad_ = motors_.yaw->pos();
}

void Standard::ctrlPitch(float _targetPitchRad)
{
    if (motors_.pitch == nullptr) {
        return;
    }

    motors_.pitch->cmdPosVel(_targetPitchRad, CTRL_MAX_SPEED_RADPS,
                             PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD);
}

void Standard::ctrlYaw(float _targetYawRad)
{
    if (motors_.yaw == nullptr) {
        return;
    }

    motors_.yaw->cmdPosVel(_targetYawRad, CTRL_MAX_SPEED_RADPS,
                           YAW_LIMIT_MIN_RAD, YAW_LIMIT_MAX_RAD);
}

void Standard::updateVisionFeedback()
{
    auto &txData = vision.setData();
    if (motors_.yaw != nullptr) {
        txData.yaw = motors_.yaw->pos();
    }
    if (motors_.pitch != nullptr) {
        txData.pitch = motors_.pitch->pos();
    }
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
}

void Standard::enter()
{
    if (motors_.pitch != nullptr) {
        motors_.pitch->cmd(PINYMOTOR::MotorCmdType_e::ON);
    }
    if (motors_.yaw != nullptr) {
        motors_.yaw->cmd(PINYMOTOR::MotorCmdType_e::ON);
    }

    if (motors_.pitch != nullptr) {
        targetPitchRad_ = motors_.pitch->pos();
    }
    if (motors_.yaw != nullptr) {
        targetYawRad_ = motors_.yaw->pos();
    }
    clampTargets();

    lastControlTick_ = xTaskGetTickCount();
}

void Standard::runPositionControl()
{
    if (motors_.pitch == nullptr || motors_.yaw == nullptr) {
        return;
    }

    const uint32_t now = xTaskGetTickCount();
    if ((now - lastControlTick_) < pdMS_TO_TICKS(2)) {
        return;
    }

    resolveVisionTargets();

    clampTargets();
    ctrlPitch(targetPitchRad_);
    ctrlYaw(targetYawRad_);
    lastControlTick_ = now;
}


void Standard::update(void *_param)
{
    pullControlState(_param);
    updateVisionFeedback();
    this->stateFactory_.update();
}

PINYMOTOR::IMotor *Standard::pitch() const { return motors_.pitch; }
PINYMOTOR::IMotor *Standard::yaw() const { return motors_.yaw; }
