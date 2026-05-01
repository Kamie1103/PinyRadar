#include "Standard.hpp"

#include <algorithm>
#include <cmath>
#include "FreeRTOS.h"
#include "queue.h"

#include "RMD-X4-36.hpp"
#include "RMD-X2-7.hpp"
#include "Bsp_can.hpp"

#include "./State/State.hpp"

using namespace GIMBAL;
using namespace PINYMOTOR;
using namespace PINYMOTOR::MTMOTOR;

namespace {

void copyPidDebugSnapshot(const MTMotor::PidDebugSnapshot_s &_source,
                          MotorPidDebug_s &_target)
{
    _target.currentKp = _source.currentKp;
    _target.currentKi = _source.currentKi;
    _target.speedKp = _source.speedKp;
    _target.speedKi = _source.speedKi;
    _target.positionKp = _source.positionKp;
    _target.positionKi = _source.positionKi;
    _target.positionKd = _source.positionKd;
    _target.validMask = _source.validMask;
}

struct PidSyncChange_s {
    uint8_t axis = MOTOR_PID_AXIS_NONE;
    uint8_t index = MOTOR_PID_INDEX_NONE;
    float value = 0.0f;
};

MotorPidDebug_s syncedPitchPid{};
MotorPidDebug_s syncedYawPid{};
bool syncedPitchPidValid = false;
bool syncedYawPidValid = false;

constexpr float DEBUG_SPEED_MIN_RADPS = 0.1f;
constexpr float DEBUG_SPEED_MAX_RADPS = 30.0f;

float clampDebugSpeedRadps(float _speedRadps)
{
    if (!std::isfinite(_speedRadps)) {
        return DEBUG_SPEED_MIN_RADPS;
    }
    return std::clamp(_speedRadps, DEBUG_SPEED_MIN_RADPS, DEBUG_SPEED_MAX_RADPS);
}

float ctrlMaxSpeedRadps()
{
    return clampDebugSpeedRadps(DebugData::ctrlMaxSpeedRadps);
}

MTMotor *selectPidDebugMotor(uint8_t _axis, MTMotor *_pitch, MTMotor *_yaw)
{
    if (_axis == MOTOR_PID_AXIS_PITCH) {
        return _pitch;
    }
    if (_axis == MOTOR_PID_AXIS_YAW) {
        return _yaw;
    }
    return nullptr;
}

void resetPidSyncBaseline()
{
    syncedPitchPidValid = false;
    syncedYawPidValid = false;
}

void adoptPidSyncBaseline()
{
    syncedPitchPid = DebugData::pitchPid;
    syncedYawPid = DebugData::yawPid;
    syncedPitchPidValid = true;
    syncedYawPidValid = true;
}

void ensurePidSyncBaseline()
{
    if (!syncedPitchPidValid) {
        syncedPitchPid = DebugData::pitchPid;
        syncedPitchPidValid = true;
    }
    if (!syncedYawPidValid) {
        syncedYawPid = DebugData::yawPid;
        syncedYawPidValid = true;
    }
}

bool selectPidFieldChange(uint8_t _axis, const MotorPidDebug_s &_desired,
                          const MotorPidDebug_s &_synced, PidSyncChange_s &_change)
{
    if (_desired.currentKp != _synced.currentKp) {
        _change = {_axis, static_cast<uint8_t>(PIDIndex_e::CURRENT_KP),
                   _desired.currentKp};
        return true;
    }
    if (_desired.currentKi != _synced.currentKi) {
        _change = {_axis, static_cast<uint8_t>(PIDIndex_e::CURRENT_KI),
                   _desired.currentKi};
        return true;
    }
    if (_desired.speedKp != _synced.speedKp) {
        _change = {_axis, static_cast<uint8_t>(PIDIndex_e::SPEED_KP),
                   _desired.speedKp};
        return true;
    }
    if (_desired.speedKi != _synced.speedKi) {
        _change = {_axis, static_cast<uint8_t>(PIDIndex_e::SPEED_KI),
                   _desired.speedKi};
        return true;
    }
    if (_desired.positionKp != _synced.positionKp) {
        _change = {_axis, static_cast<uint8_t>(PIDIndex_e::POSITION_KP),
                   _desired.positionKp};
        return true;
    }
    if (_desired.positionKi != _synced.positionKi) {
        _change = {_axis, static_cast<uint8_t>(PIDIndex_e::POSITION_KI),
                   _desired.positionKi};
        return true;
    }
    if (_desired.positionKd != _synced.positionKd) {
        _change = {_axis, static_cast<uint8_t>(PIDIndex_e::POSITION_KD),
                   _desired.positionKd};
        return true;
    }
    return false;
}

void updatePidField(MotorPidDebug_s &_pid, uint8_t _index, float _value)
{
    switch (static_cast<PIDIndex_e>(_index)) {
    case PIDIndex_e::CURRENT_KP:
        _pid.currentKp = _value;
        break;
    case PIDIndex_e::CURRENT_KI:
        _pid.currentKi = _value;
        break;
    case PIDIndex_e::SPEED_KP:
        _pid.speedKp = _value;
        break;
    case PIDIndex_e::SPEED_KI:
        _pid.speedKi = _value;
        break;
    case PIDIndex_e::POSITION_KP:
        _pid.positionKp = _value;
        break;
    case PIDIndex_e::POSITION_KI:
        _pid.positionKi = _value;
        break;
    case PIDIndex_e::POSITION_KD:
        _pid.positionKd = _value;
        break;
    default:
        break;
    }
}

bool syncChangedPidToRam(MTMotor *_pitch, MTMotor *_yaw)
{
    if (!DebugData::motorPidAutoSyncEnable || DebugData::motorPidSyncBusy) {
        return false;
    }

    ensurePidSyncBaseline();

    PidSyncChange_s change{};
    const bool pitchChanged =
            _pitch != nullptr &&
            selectPidFieldChange(MOTOR_PID_AXIS_PITCH, DebugData::pitchPid,
                                 syncedPitchPid, change);
    const bool yawChanged =
            !pitchChanged && _yaw != nullptr &&
            selectPidFieldChange(MOTOR_PID_AXIS_YAW, DebugData::yawPid, syncedYawPid,
                                 change);
    if (!pitchChanged && !yawChanged) {
        return false;
    }

    MTMotor *motor = selectPidDebugMotor(change.axis, _pitch, _yaw);
    if (motor == nullptr) {
        return false;
    }

    DebugData::motorPidSyncBusy = true;
    DebugData::motorPidSyncFailed = false;
    DebugData::motorPidSyncAxis = change.axis;
    DebugData::motorPidSyncIndex = change.index;

    const bool writeOk =
            motor->writePIDToRam(static_cast<PIDIndex_e>(change.index), change.value);
    if (writeOk) {
        MotorPidDebug_s &syncedPid =
                change.axis == MOTOR_PID_AXIS_PITCH ? syncedPitchPid : syncedYawPid;
        updatePidField(syncedPid, change.index, change.value);
    } else {
        DebugData::motorPidSyncFailed = true;
        DebugData::motorPidAutoSyncEnable = false;
    }

    DebugData::motorPidSyncTimestamp = xTaskGetTickCount();
    DebugData::motorPidSyncBusy = false;
    return true;
}

bool resetRequestedMotor(volatile bool &_request, MTMotor *_motor)
{
    if (!_request) {
        return false;
    }

    _request = false;
    if (_motor != nullptr) {
        static_cast<void>(_motor->resetMotor());
    }
    return true;
}

} // namespace

Standard::Standard()
{
    Power_OUT1_ON();
    Power_OUT2_ON();
    InitConfig_s pitchConfig = {
        .pComHandle = reinterpret_cast<uint32_t *>(&HCAN2),
        .comType = ComType_e::CAN,
        .workMode = WorkMode_e::PDESVDES,
        .offsetId = 0x003,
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
        .offsetId = 0x005,
        .txFreq = YAW_MOTOR_FREQ,
        .posPID = nullptr,
        .velPID = nullptr,
        .isReverse = YAW_REVERSE,
    };
    motors_.yaw = new RMDX27("Yaw", yawConfig);

    if (motors_.yaw != nullptr) {
        targetYawRad_ = motors_.yaw->pos();
    }
    if (motors_.pitch != nullptr) {
        targetPitchRad_ = motors_.pitch->pos();
    }

    msg.state = FSMState_e::STOP;

    this->stateFactory_.addState(FSMState_e::AUTO, std::make_unique<AutoState>(this));
    this->stateFactory_.addState(FSMState_e::INSPECT, std::make_unique<InspectState>(this));
    this->stateFactory_.addState(FSMState_e::STOP, std::make_unique<StopState>(this));
    this->stateFactory_.addState(FSMState_e::RUN, std::make_unique<RunState>(this));
    this->stateFactory_.init(this->stateFactory_.getNextState(FSMState_e::STOP));
}

void Standard::clampTargets()
{
    targetPitchRad_ = std::clamp(targetPitchRad_, PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD);
    targetYawRad_ = clampInspectAxisTarget(targetYawRad_, YAW_LIMIT_RIGHT_RAD, YAW_LIMIT_LEFT_RAD);
}

FSMState_e Standard::controlState() const { return controlStateCmd_; }

const VisionTarget_s &Standard::visionTargetDebug() const { return visionTargetDebug_; }

void Standard::refreshDebugMotorData() const
{
    if (motors_.yaw != nullptr) {
        DebugData::yawMotor = motors_.yaw->data();
    }
    if (motors_.pitch != nullptr) {
        DebugData::pitchMotor = motors_.pitch->data();
    }
}

void Standard::pullControlState(void *_param)
{
    if (DebugData::overrideStateEnable) {
        controlStateCmd_ = DebugData::overrideState;
        msg.state = controlStateCmd_;
        return;
    }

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

Standard::GimbalFeedback_s Standard::gimbalFeedback() const
{
    GimbalFeedback_s feedback{};
    if (motors_.yaw != nullptr) {
        feedback.yawRad = motors_.yaw->pos();
    }
    if (motors_.pitch != nullptr) {
        feedback.pitchRad = motors_.pitch->pos();
    }
    return feedback;
}

void Standard::applyVisionControl()
{
    if (DebugData::overrideStateEnable) {
        return;
    }

    const auto &pcCtrl = vision.data();

    const bool receiverRecent = vision.onlineWithin(VISION_RX_TIMEOUT_MS);
    const FSMState_e visionState =
            resolveVisionControlState(receiverRecent, pcCtrl.setzero, pcCtrl.enable);
    if (!receiverRecent) {
        controlStateCmd_ = FSMState_e::STOP;
        lastVisionSetzero_ = false;
        return;
    }

    if (pcCtrl.setzero != 0U) {
        controlStateCmd_ = FSMState_e::STOP;
        if (!lastVisionSetzero_) {
            stop();
            if (motors_.yaw != nullptr) {
                static_cast<void>(motors_.yaw->setCurrentAsEncoderZero());
                targetYawRad_ = motors_.yaw->pos();
            }
            if (motors_.pitch != nullptr) {
                static_cast<void>(motors_.pitch->setCurrentAsEncoderZero());
                targetPitchRad_ = motors_.pitch->pos();
            }
        }
        lastVisionSetzero_ = true;
        return;
    }
    lastVisionSetzero_ = false;

    controlStateCmd_ = visionState;
    if (controlStateCmd_ != FSMState_e::AUTO) {
        return;
    }

    targetYawRad_ = degreesToRadians(pcCtrl.yaw);
    targetPitchRad_ = degreesToRadians(pcCtrl.pitch);
}

void Standard::resolveVisionTargets()
{
    const auto &pcCtrl = vision.data();

    visionTargetDebug_ = {};
    visionTargetDebug_.online = vision.onlineWithin(VISION_RX_TIMEOUT_MS);
    visionTargetDebug_.detected = visionTargetDebug_.online && pcCtrl.enable != 0U;
    visionTargetDebug_.locked = visionTargetDebug_.detected;
    visionTargetDebug_.visionFreqHz = vision.freq();

    const GimbalFeedback_s feedback = gimbalFeedback();
    visionTargetDebug_.measuredYawRad = feedback.yawRad;
    visionTargetDebug_.measuredPitchRad = feedback.pitchRad;

    if (!visionTargetDebug_.locked) {
        targetYawRad_ = feedback.yawRad;
        targetPitchRad_ = feedback.pitchRad;
        return;
    }

    visionTargetDebug_.yawRad = targetYawRad_;
    visionTargetDebug_.pitchRad = targetPitchRad_;
}

void Standard::ctrlPitch(float _targetPitchRad)
{
    if (motors_.pitch == nullptr) {
        return;
    }

    motors_.pitch->cmdPosVel(_targetPitchRad, ctrlMaxSpeedRadps(),
                             PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD);
}

void Standard::ctrlYaw(float _targetYawRad)
{
    if (motors_.yaw == nullptr) {
        return;
    }

    motors_.yaw->cmdPosVel(_targetYawRad, ctrlMaxSpeedRadps(),
                           YAW_LIMIT_RIGHT_RAD, YAW_LIMIT_LEFT_RAD);
}

void Standard::updateVisionFeedback()
{
    auto &txData = vision.setData();
    txData.timestamp = xTaskGetTickCount();
    if (motors_.yaw != nullptr) {
        txData.angleYaw = radiansToDegrees(motors_.yaw->pos());
    }
    if (motors_.pitch != nullptr) {
        txData.anglePitch = radiansToDegrees(motors_.pitch->pos());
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
        targetYawRad_ = clampInspectAxisTarget(motors_.yaw->pos(), YAW_LIMIT_RIGHT_RAD,
                                               YAW_LIMIT_LEFT_RAD);
    }
    targetPitchRad_ = std::clamp(targetPitchRad_, PITCH_LIMIT_MIN_RAD,
                                 PITCH_LIMIT_MAX_RAD);
    inspectYawToLeft_ = true;
    inspectPitchToHigh_ = true;
    if (controlStateCmd_ == FSMState_e::INSPECT) {
        targetPitchRad_ = PITCH_LIMIT_MAX_RAD;
    }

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

    if (DebugData::manualMotorEnable) {
        const float speedRadps = std::min(
                clampDebugSpeedRadps(DebugData::manualMaxSpeedRadps),
                ctrlMaxSpeedRadps());
        targetYawRad_ = DebugData::manualYawRad;
        targetPitchRad_ = DebugData::manualPitchRad;
        clampTargets();
        motors_.pitch->cmdPosVel(targetPitchRad_, speedRadps,
                                 PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD);
        motors_.yaw->cmdPosVel(targetYawRad_, speedRadps,
                               YAW_LIMIT_RIGHT_RAD, YAW_LIMIT_LEFT_RAD);
        lastControlTick_ = now;
        return;
    }

    applyVisionControl();
    if (controlStateCmd_ == FSMState_e::STOP) {
        stop();
        lastControlTick_ = now;
        return;
    }

    resolveVisionTargets();

    clampTargets();
    ctrlPitch(targetPitchRad_);
    ctrlYaw(targetYawRad_);
    lastControlTick_ = now;
}

void Standard::runInspectControl()
{
    if (motors_.pitch == nullptr || motors_.yaw == nullptr) {
        return;
    }

    const uint32_t now = xTaskGetTickCount();
    if ((now - lastControlTick_) < pdMS_TO_TICKS(2)) {
        return;
    }

    const InspectAxisEndpointTarget_s yawTarget = resolveInspectAxisEndpointTarget(
            inspectYawToLeft_, motors_.yaw->pos(), YAW_LIMIT_RIGHT_RAD,
            YAW_LIMIT_LEFT_RAD, INSPECT_ARRIVE_TOL_RAD);
    targetYawRad_ = yawTarget.targetRad;
    inspectYawToLeft_ = yawTarget.toUpper;

    const InspectAxisEndpointTarget_s pitchTarget = resolveInspectAxisEndpointTarget(
            inspectPitchToHigh_, motors_.pitch->pos(), PITCH_LIMIT_MIN_RAD,
            PITCH_LIMIT_MAX_RAD, INSPECT_ARRIVE_TOL_RAD);
    targetPitchRad_ = pitchTarget.targetRad;
    inspectPitchToHigh_ = pitchTarget.toUpper;

    motors_.pitch->cmdPosVel(targetPitchRad_,
                             clampDebugSpeedRadps(DebugData::inspectPitchSpeedRadps),
                             PITCH_LIMIT_MIN_RAD,
                             PITCH_LIMIT_MAX_RAD);
    motors_.yaw->cmdPosVel(targetYawRad_,
                           clampDebugSpeedRadps(DebugData::inspectYawSpeedRadps),
                           YAW_LIMIT_RIGHT_RAD, YAW_LIMIT_LEFT_RAD);
    lastControlTick_ = now;
}


void Standard::update(void *_param)
{
    const bool yawResetRequested =
            resetRequestedMotor(DebugData::yawMotorResetRequest, motors_.yaw);
    const bool pitchResetRequested =
            resetRequestedMotor(DebugData::pitchMotorResetRequest, motors_.pitch);
    if (yawResetRequested || pitchResetRequested) {
        refreshDebugMotorData();
        updateVisionFeedback();
        return;
    }

    if (DebugData::motorPidReadBusy) {
        stop();

        const auto &pitchSnapshot = motors_.pitch->pidDebugSnapshot();
        const auto &yawSnapshot = motors_.yaw->pidDebugSnapshot();
        copyPidDebugSnapshot(pitchSnapshot, DebugData::pitchPid);
        copyPidDebugSnapshot(yawSnapshot, DebugData::yawPid);

        if (pitchSnapshot.done && yawSnapshot.done) {
            DebugData::motorPidReadFailed = pitchSnapshot.failed || yawSnapshot.failed;
            if (pitchSnapshot.failed) {
                DebugData::motorPidReadFailAxis = MOTOR_PID_AXIS_PITCH;
                DebugData::motorPidReadFailIndex = pitchSnapshot.failIndex;
            } else if (yawSnapshot.failed) {
                DebugData::motorPidReadFailAxis = MOTOR_PID_AXIS_YAW;
                DebugData::motorPidReadFailIndex = yawSnapshot.failIndex;
            } else {
                DebugData::motorPidReadFailAxis = MOTOR_PID_AXIS_NONE;
                DebugData::motorPidReadFailIndex = MOTOR_PID_INDEX_NONE;
            }
            DebugData::motorPidReadTimestamp = xTaskGetTickCount();
            DebugData::motorPidReadDone = true;
            DebugData::motorPidReadBusy = false;
            if (!DebugData::motorPidReadFailed) {
                adoptPidSyncBaseline();
                DebugData::motorPidAutoSyncEnable = true;
            }
        }

        refreshDebugMotorData();
        updateVisionFeedback();
        return;
    }

    if (DebugData::readMotorPidRequest) {
        DebugData::readMotorPidRequest = false;
        DebugData::motorPidReadBusy = true;
        DebugData::motorPidReadDone = false;
        DebugData::motorPidReadFailed = false;
        DebugData::motorPidReadFailAxis = MOTOR_PID_AXIS_NONE;
        DebugData::motorPidReadFailIndex = MOTOR_PID_INDEX_NONE;
        DebugData::pitchPid = {};
        DebugData::yawPid = {};
        DebugData::motorPidAutoSyncEnable = false;
        DebugData::motorPidSyncFailed = false;
        DebugData::motorPidSyncAxis = MOTOR_PID_AXIS_NONE;
        DebugData::motorPidSyncIndex = MOTOR_PID_INDEX_NONE;
        resetPidSyncBaseline();

        stop();

        const bool pitchOk = motors_.pitch != nullptr && motors_.pitch->requestPidDebugRead();
        const bool yawOk = motors_.yaw != nullptr && motors_.yaw->requestPidDebugRead();
        if (!pitchOk || !yawOk) {
            DebugData::motorPidReadFailed = true;
            DebugData::motorPidReadFailAxis =
                    !pitchOk ? MOTOR_PID_AXIS_PITCH : MOTOR_PID_AXIS_YAW;
            DebugData::motorPidReadFailIndex = MOTOR_PID_INDEX_NONE;
            DebugData::motorPidReadTimestamp = xTaskGetTickCount();
            DebugData::motorPidReadDone = true;
            DebugData::motorPidReadBusy = false;
        }
        refreshDebugMotorData();
        updateVisionFeedback();
        return;
    }

    if (syncChangedPidToRam(motors_.pitch, motors_.yaw)) {
        refreshDebugMotorData();
        updateVisionFeedback();
        return;
    }

    refreshDebugMotorData();
    pullControlState(_param);
    applyVisionControl();
    updateVisionFeedback();
    this->stateFactory_.update();
}

PINYMOTOR::IMotor *Standard::pitch() const { return motors_.pitch; }
PINYMOTOR::IMotor *Standard::yaw() const { return motors_.yaw; }
