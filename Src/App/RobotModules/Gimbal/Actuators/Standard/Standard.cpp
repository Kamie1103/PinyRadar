#include "Standard.hpp"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <cmath>
#include "FreeRTOS.h"
#include "queue.h"

#include "GimbalFaultLogger.hpp"
#include "RMD-X4-36.hpp"
#include "RMD-X2-7.hpp"
#include "Bsp_can.hpp"

#include "./State/State.hpp"

using namespace GIMBAL;
using namespace PINYMOTOR;
using namespace PINYMOTOR::MTMOTOR;

namespace GIMBAL::DebugData {
VisionSafetyDebug_s visionSafety{};
}

namespace {

constexpr float MANUAL_MAX_SPEED_RADPS = 2.0f;
constexpr float VISION_CTRL_MIN_SPEED_RADPS = 0.1f;
constexpr float VISION_CTRL_MAX_SPEED_RADPS = 30.0f;
constexpr uint32_t ERROR_STATE_POLL_INTERVAL_MS = 100U;

MotorPidDebug_s syncedPitchPid{};
MotorPidDebug_s syncedYawPid{};
bool syncedPitchPidValid = false;
bool syncedYawPidValid = false;
uint32_t lastErrorStatePollTick = 0U;

float visionCtrlMaxSpeedRadps()
{
    const float speed = DebugData::visionCtrlMaxSpeedRadps;
    if (!std::isfinite(speed)) {
        return CTRL_MAX_SPEED_RADPS;
    }
    return std::clamp(speed, VISION_CTRL_MIN_SPEED_RADPS,
                      VISION_CTRL_MAX_SPEED_RADPS);
}

void adoptPidSyncBaseline()
{
    syncedPitchPid = DebugData::pitchPid;
    syncedYawPid = DebugData::yawPid;
    syncedPitchPidValid = true;
    syncedYawPidValid = true;
}

bool selectPidFieldChange(const MotorPidDebug_s &_desired,
                          const MotorPidDebug_s &_synced,
                          PIDIndex_e &_index, float &_value)
{
    if (_desired.currentKp != _synced.currentKp) {
        _index = PIDIndex_e::CURRENT_KP;
        _value = _desired.currentKp;
        return true;
    }
    if (_desired.currentKi != _synced.currentKi) {
        _index = PIDIndex_e::CURRENT_KI;
        _value = _desired.currentKi;
        return true;
    }
    if (_desired.speedKp != _synced.speedKp) {
        _index = PIDIndex_e::SPEED_KP;
        _value = _desired.speedKp;
        return true;
    }
    if (_desired.speedKi != _synced.speedKi) {
        _index = PIDIndex_e::SPEED_KI;
        _value = _desired.speedKi;
        return true;
    }
    if (_desired.positionKp != _synced.positionKp) {
        _index = PIDIndex_e::POSITION_KP;
        _value = _desired.positionKp;
        return true;
    }
    if (_desired.positionKi != _synced.positionKi) {
        _index = PIDIndex_e::POSITION_KI;
        _value = _desired.positionKi;
        return true;
    }
    if (_desired.positionKd != _synced.positionKd) {
        _index = PIDIndex_e::POSITION_KD;
        _value = _desired.positionKd;
        return true;
    }
    return false;
}

void updatePidField(MotorPidDebug_s &_pid, PIDIndex_e _index, float _value)
{
    switch (_index) {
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

bool syncPidTargetToRam(MTMotor *_motor, const MotorPidDebug_s &_desired,
                        MotorPidDebug_s &_synced, bool &_syncedValid)
{
    if (!_syncedValid) {
        _synced = _desired;
        _syncedValid = true;
        return false;
    }
    if (_motor == nullptr) {
        return false;
    }

    PIDIndex_e index = PIDIndex_e::CURRENT_KP;
    float value = 0.0f;
    if (!selectPidFieldChange(_desired, _synced, index, value)) {
        return false;
    }

    static_cast<void>(_motor->writePIDToRam(index, value));
    updatePidField(_synced, index, value);
    return true;
}

bool syncChangedPidToRam(MTMotor *_pitch, MTMotor *_yaw)
{
    if (syncPidTargetToRam(_pitch, DebugData::pitchPid, syncedPitchPid,
                           syncedPitchPidValid)) {
        return true;
    }
    return syncPidTargetToRam(_yaw, DebugData::yawPid, syncedYawPid,
                              syncedYawPidValid);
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

void resetMotor(MTMotor *_motor)
{
    if (_motor != nullptr) {
        static_cast<void>(_motor->resetMotor());
    }
}

void updateMotorErrorDebug(MotorErrorDebug_s &_debug, MTMotor *_motor,
                           uint32_t _timestamp)
{
    if (_motor == nullptr) {
        _debug = {};
        _debug.requestFailed = true;
        _debug.timestamp = _timestamp;
        return;
    }

    const bool requestOk = _motor->requestErrorState();
    const uint16_t errorState = _motor->motorStatus().error_state;
    const auto alertLevel = MTMotor::classifyErrorState(errorState);

    _debug.errorState = errorState;
    _debug.alertLevel = static_cast<uint8_t>(alertLevel);
    _debug.beepCount = MTMotor::beepCountForAlert(alertLevel);
    _debug.requestFailed = !requestOk;
    _debug.timestamp = _timestamp;
}

void updateGimbalErrorDebug(MTMotor *_pitch, MTMotor *_yaw)
{
    const uint32_t now = xTaskGetTickCount();
    if ((now - lastErrorStatePollTick) < pdMS_TO_TICKS(ERROR_STATE_POLL_INTERVAL_MS)) {
        return;
    }

    lastErrorStatePollTick = now;
    updateMotorErrorDebug(DebugData::gimbalError.pitch, _pitch, now);
    updateMotorErrorDebug(DebugData::gimbalError.yaw, _yaw, now);
}

bool tickBefore(uint32_t _now, uint32_t _future)
{
    return _future != 0U &&
           static_cast<int32_t>(_future - _now) > 0;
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

    adoptPidSyncBaseline();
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

void Standard::noteFaultEvent(uint32_t _reasonFlags)
{
    pendingFaultEvents_ |= _reasonFlags;
}

uint32_t Standard::consumeFaultEvents()
{
    const uint32_t flags = pendingFaultEvents_;
    pendingFaultEvents_ = 0U;
    return flags;
}

void Standard::recordFaultSnapshot(uint32_t _reasonFlags)
{
    const auto &pcCtrl = vision.data();
    GimbalFaultRuntime_s runtime{};
    runtime.tick = xTaskGetTickCount();
    runtime.pcTimestamp = pcCtrl.timestamp;
    runtime.pcYawDeg = pcCtrl.yaw;
    runtime.pcPitchDeg = pcCtrl.pitch;
    runtime.pcEnable = pcCtrl.enable;
    runtime.pcSetzero = pcCtrl.setzero;
    runtime.pcMotorReset = pcCtrl.motorReset;
    runtime.targetYawRad = targetYawRad_;
    runtime.targetPitchRad = targetPitchRad_;
    runtime.controlState = static_cast<uint8_t>(controlStateCmd_);
    runtime.visionRxDropCount = vision.dropCount();

    if (motors_.yaw != nullptr) {
        const auto &data = motors_.yaw->data();
        runtime.measuredYawRad = data.multipCirAng;
        runtime.yawVelocityRadps = data.spdRadps;
        runtime.yawCurrentA = data.curr;
        runtime.yawTemperatureC = data.tempture;
        runtime.yawErrorState = motors_.yaw->motorStatus().error_state;
        runtime.yawTxFailCount = motors_.yaw->txFailCount();
    }
    if (motors_.pitch != nullptr) {
        const auto &data = motors_.pitch->data();
        runtime.measuredPitchRad = data.multipCirAng;
        runtime.pitchVelocityRadps = data.spdRadps;
        runtime.pitchCurrentA = data.curr;
        runtime.pitchTemperatureC = data.tempture;
        runtime.pitchErrorState = motors_.pitch->motorStatus().error_state;
        runtime.pitchTxFailCount = motors_.pitch->txFailCount();
    }

    const auto canStats = Can::instance().stats(reinterpret_cast<canHandle *>(&HCAN2));
    runtime.canTxFailCount = canStats.txFailCount;
    runtime.canBusOffCount = canStats.busOffCount;
    runtime.canErrorStatusCount = canStats.errorStatusCount;
    runtime.lastCanErrorStatus = canStats.lastErrorStatus;

    GimbalFaultLogger::instance().observe(runtime, _reasonFlags);
}

void Standard::pullControlState(void *_param)
{
    if (DebugData::overrideStateEnable) {
        controlStateCmd_ = DebugData::overrideState;
        rcYawInput_ = 0.0f;
        rcPitchInput_ = 0.0f;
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
        // Store RC joystick input for RUN state manual control
        rcYawInput_ = latestMsg.yaw;
        rcPitchInput_ = latestMsg.pitch;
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
    const uint32_t now = xTaskGetTickCount();

    const bool receiverRecent = vision.onlineWithin(VISION_RX_TIMEOUT_MS);
    const FSMState_e visionState =
            resolveVisionControlState(receiverRecent, pcCtrl.setzero, pcCtrl.enable);
    if (!receiverRecent) {
        controlStateCmd_ = FSMState_e::STOP;
        lastVisionSetzero_ = false;
        lastVisionMotorReset_ = false;
        visionSafetyTargetValid_ = false;
        setzeroDebounceActive_ = false;
        motorResetDebounceActive_ = false;
        setzeroCommandLatched_ = false;
        motorResetCommandLatched_ = false;
        return;
    }

    if (!applyVisionSafety(pcCtrl, now)) {
        return;
    }

    controlStateCmd_ = visionState;
    if (controlStateCmd_ != FSMState_e::AUTO) {
        visionSafetyTargetValid_ = false;
        return;
    }

    const VisionTargetCommand_s target = resolveVisionTargetCommand(
            pcCtrl.yaw, pcCtrl.pitch, YAW_LIMIT_RIGHT_RAD,
            YAW_LIMIT_LEFT_RAD, PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD);
    if (target.rejected) {
        if ((target.reasonFlags & VISION_TARGET_REASON_NON_FINITE) != 0U) {
            noteFaultEvent(GIMBAL_FAULT_REASON_VISION_NON_FINITE);
        }
        controlStateCmd_ = FSMState_e::STOP;
        return;
    }

    DebugData::visionSafety.rawYawRad = target.yawRad;
    DebugData::visionSafety.rawPitchRad = target.pitchRad;

    if ((target.reasonFlags & VISION_TARGET_REASON_CLAMPED) != 0U) {
        noteFaultEvent(GIMBAL_FAULT_REASON_VISION_TARGET_CLAMPED);
    }

    const GimbalFeedback_s feedback = gimbalFeedback();
    if (!visionSafetyTargetValid_) {
        targetYawRad_ = feedback.yawRad;
        targetPitchRad_ = feedback.pitchRad;
        visionSafetyTargetValid_ = true;
        lastVisionSafetyTick_ = now;
    }

    const uint32_t elapsedTicks = now - lastVisionSafetyTick_;
    const float dtSec = static_cast<float>(elapsedTicks) / 1000.0f;
    const float maxYawStep = VISION_SAFETY_YAW_MAX_SLEW_RADPS * dtSec;
    const float maxPitchStep = VISION_SAFETY_PITCH_MAX_SLEW_RADPS * dtSec;
    bool yawLimited = false;
    bool pitchLimited = false;

    targetYawRad_ = slewLimitTarget(targetYawRad_, target.yawRad, maxYawStep,
                                    yawLimited);
    targetPitchRad_ = slewLimitTarget(targetPitchRad_, target.pitchRad,
                                      maxPitchStep, pitchLimited);
    lastVisionSafetyTick_ = now;

    DebugData::visionSafety.maxYawStepRad = maxYawStep;
    DebugData::visionSafety.maxPitchStepRad = maxPitchStep;
    DebugData::visionSafety.limitedYawRad = targetYawRad_;
    DebugData::visionSafety.limitedPitchRad = targetPitchRad_;
    DebugData::visionSafety.targetLimited = yawLimited || pitchLimited;

    if (yawLimited || pitchLimited) {
        DebugData::visionSafety.lastReasonFlags |=
                GIMBAL_FAULT_REASON_VISION_TARGET_SLEW_LIMITED;
        if (!targetSlewLimitLatched_) {
            ++DebugData::visionSafety.targetSlewLimitedCount;
            noteFaultEvent(GIMBAL_FAULT_REASON_VISION_TARGET_SLEW_LIMITED);
        }
        targetSlewLimitLatched_ = true;
    } else {
        targetSlewLimitLatched_ = false;
    }
}

bool Standard::applyVisionSafety(const VisionRxPacket::ProtoData_s &_pcCtrl,
                                 uint32_t _now)
{
    auto &debug = DebugData::visionSafety;
    debug.lastUpdateTick = _now;
    debug.lastReasonFlags = GIMBAL_FAULT_REASON_NONE;
    debug.commandCooldownActive = visionCommandCooldownActive(_now);
    debug.cooldownUntilTick = visionCommandCooldownUntilTick_;

    if (stopOnMotorError()) {
        controlStateCmd_ = FSMState_e::STOP;
        visionSafetyTargetValid_ = false;
        return false;
    }

    if (!updateVisionTimestampSafety(_pcCtrl, _now)) {
        controlStateCmd_ = FSMState_e::STOP;
        visionSafetyTargetValid_ = false;
        return false;
    }

    if (handleVisionMotorResetCommand(_pcCtrl, _now)) {
        controlStateCmd_ = FSMState_e::STOP;
        visionSafetyTargetValid_ = false;
        return false;
    }

    if (handleVisionSetzeroCommand(_pcCtrl, _now)) {
        controlStateCmd_ = FSMState_e::STOP;
        visionSafetyTargetValid_ = false;
        return false;
    }

    if (debug.commandCooldownActive) {
        debug.lastReasonFlags |= GIMBAL_FAULT_REASON_VISION_COMMAND_COOLDOWN;
        if (!commandCooldownLatched_) {
            ++debug.commandCooldownCount;
            noteFaultEvent(GIMBAL_FAULT_REASON_VISION_COMMAND_COOLDOWN);
        }
        commandCooldownLatched_ = true;
        controlStateCmd_ = FSMState_e::STOP;
        visionSafetyTargetValid_ = false;
        return false;
    }
    commandCooldownLatched_ = false;

    return true;
}

bool Standard::updateVisionTimestampSafety(
        const VisionRxPacket::ProtoData_s &_pcCtrl, uint32_t _now)
{
    auto &debug = DebugData::visionSafety;
    const uint32_t rxTick = vision.lastReceiveTick();
    debug.lastVisionRxTick = rxTick;
    debug.lastPcTimestamp = _pcCtrl.timestamp;

    if (rxTick == 0U || rxTick == lastVisionRxTick_) {
        debug.timestampOk = true;
        return true;
    }

    bool timestampOk = true;
    if (lastVisionRxTick_ != 0U) {
        if (_pcCtrl.timestamp < lastVisionPcTimestamp_) {
            timestampOk = false;
        } else if (_pcCtrl.timestamp == lastVisionPcTimestamp_) {
            ++timestampRepeatFrames_;
            if (timestampRepeatFrames_ > VISION_TIMESTAMP_REPEAT_LIMIT) {
                timestampOk = false;
            }
        } else {
            timestampRepeatFrames_ = 0U;
        }
    }

    lastVisionRxTick_ = rxTick;
    lastVisionPcTimestamp_ = _pcCtrl.timestamp;
    debug.timestampRepeatFrames = timestampRepeatFrames_;
    debug.timestampOk = timestampOk;

    if (!timestampOk) {
        debug.lastReasonFlags |= GIMBAL_FAULT_REASON_VISION_TIMESTAMP_ANOMALY;
        if (!timestampAnomalyLatched_) {
            ++debug.timestampAnomalyCount;
            noteFaultEvent(GIMBAL_FAULT_REASON_VISION_TIMESTAMP_ANOMALY);
        }
        timestampAnomalyLatched_ = true;
        return false;
    }

    timestampAnomalyLatched_ = false;
    (void)_now;
    return true;
}

bool Standard::handleVisionSetzeroCommand(
        const VisionRxPacket::ProtoData_s &_pcCtrl, uint32_t _now)
{
    auto &debug = DebugData::visionSafety;
    const bool requested = _pcCtrl.setzero != 0U;
    debug.setzeroDebouncing = false;

    if (!requested) {
        lastVisionSetzero_ = false;
        setzeroCommandLatched_ = false;
        setzeroDebounceActive_ = false;
        return false;
    }

    controlStateCmd_ = FSMState_e::STOP;
    if (setzeroCommandLatched_) {
        return true;
    }

    if (!setzeroDebounceActive_) {
        setzeroDebounceActive_ = true;
        setzeroDebounceStartTick_ = _now;
        ++debug.setzeroDebounceCount;
        debug.lastReasonFlags |= GIMBAL_FAULT_REASON_VISION_SETZERO_DEBOUNCE;
        noteFaultEvent(GIMBAL_FAULT_REASON_VISION_SETZERO_DEBOUNCE);
        return true;
    }

    debug.setzeroDebouncing =
            (_now - setzeroDebounceStartTick_) <
            pdMS_TO_TICKS(VISION_SETZERO_DEBOUNCE_MS);
    if (debug.setzeroDebouncing) {
        return true;
    }

    setzeroCommandLatched_ = true;
    lastVisionSetzero_ = true;
    setzeroDebounceActive_ = false;
    ++debug.setzeroExecuteCount;
    noteFaultEvent(GIMBAL_FAULT_REASON_VISION_SETZERO);
    stop();
    if (motors_.yaw != nullptr) {
        static_cast<void>(motors_.yaw->setCurrentAsEncoderZero());
        targetYawRad_ = motors_.yaw->pos();
    }
    if (motors_.pitch != nullptr) {
        static_cast<void>(motors_.pitch->setCurrentAsEncoderZero());
        targetPitchRad_ = motors_.pitch->pos();
    }
    visionCommandCooldownUntilTick_ =
            _now + pdMS_TO_TICKS(VISION_COMMAND_COOLDOWN_MS);
    debug.cooldownUntilTick = visionCommandCooldownUntilTick_;
    return true;
}

bool Standard::handleVisionMotorResetCommand(
        const VisionRxPacket::ProtoData_s &_pcCtrl, uint32_t _now)
{
    auto &debug = DebugData::visionSafety;
    const bool requested = _pcCtrl.motorReset != 0U;
    debug.motorResetDebouncing = false;

    if (!requested) {
        lastVisionMotorReset_ = false;
        motorResetCommandLatched_ = false;
        motorResetDebounceActive_ = false;
        return false;
    }

    controlStateCmd_ = FSMState_e::STOP;
    if (motorResetCommandLatched_) {
        return true;
    }

    if (!motorResetDebounceActive_) {
        motorResetDebounceActive_ = true;
        motorResetDebounceStartTick_ = _now;
        ++debug.motorResetDebounceCount;
        debug.lastReasonFlags |=
                GIMBAL_FAULT_REASON_VISION_MOTOR_RESET_DEBOUNCE;
        noteFaultEvent(GIMBAL_FAULT_REASON_VISION_MOTOR_RESET_DEBOUNCE);
        return true;
    }

    debug.motorResetDebouncing =
            (_now - motorResetDebounceStartTick_) <
            pdMS_TO_TICKS(VISION_MOTOR_RESET_DEBOUNCE_MS);
    if (debug.motorResetDebouncing) {
        return true;
    }

    motorResetCommandLatched_ = true;
    lastVisionMotorReset_ = true;
    motorResetDebounceActive_ = false;
    ++debug.motorResetExecuteCount;
    noteFaultEvent(GIMBAL_FAULT_REASON_VISION_MOTOR_RESET);
    resetMotor(motors_.yaw);
    resetMotor(motors_.pitch);
    visionCommandCooldownUntilTick_ =
            _now + pdMS_TO_TICKS(VISION_COMMAND_COOLDOWN_MS);
    debug.cooldownUntilTick = visionCommandCooldownUntilTick_;
    return true;
}

bool Standard::visionCommandCooldownActive(uint32_t _now) const
{
    return tickBefore(_now, visionCommandCooldownUntilTick_);
}

bool Standard::stopOnMotorError()
{
    auto &debug = DebugData::visionSafety;
    const uint16_t yawError = motors_.yaw != nullptr ?
                                      motors_.yaw->motorStatus().error_state :
                                      0U;
    const uint16_t pitchError = motors_.pitch != nullptr ?
                                        motors_.pitch->motorStatus().error_state :
                                        0U;
    debug.yawErrorState = yawError;
    debug.pitchErrorState = pitchError;

    if (yawError == 0U && pitchError == 0U) {
        motorErrorStopLatched_ = false;
        return false;
    }

    debug.lastReasonFlags |= GIMBAL_FAULT_REASON_MOTOR_ERROR_STOP;
    if (!motorErrorStopLatched_) {
        ++debug.motorErrorStopCount;
        noteFaultEvent(GIMBAL_FAULT_REASON_MOTOR_ERROR_STOP);
    }
    motorErrorStopLatched_ = true;
    stop();
    return true;
}

float Standard::slewLimitTarget(float _current, float _target, float _maxStep,
                                bool &_limited) const
{
    const float delta = _target - _current;
    if (_maxStep <= 0.0f || std::fabs(delta) <= _maxStep) {
        return _target;
    }

    _limited = true;
    return _current + std::copysign(_maxStep, delta);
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

    motors_.pitch->cmdPosVel(_targetPitchRad, visionCtrlMaxSpeedRadps(),
                             PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD);
}

void Standard::ctrlYaw(float _targetYawRad)
{
    if (motors_.yaw == nullptr) {
        return;
    }

    motors_.yaw->cmdPosVel(_targetYawRad, visionCtrlMaxSpeedRadps(),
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
        targetYawRad_ = DebugData::manualYawRad;
        targetPitchRad_ = DebugData::manualPitchRad;
        clampTargets();
        motors_.pitch->cmdPosVel(targetPitchRad_, MANUAL_MAX_SPEED_RADPS,
                                 PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD);
        motors_.yaw->cmdPosVel(targetYawRad_, MANUAL_MAX_SPEED_RADPS,
                               YAW_LIMIT_RIGHT_RAD, YAW_LIMIT_LEFT_RAD);
        lastControlTick_ = now;
        return;
    }

    // RC manual control path: joystick increments position target
    if (controlStateCmd_ == FSMState_e::RUN) {
        const uint32_t elapsedTicks = now - lastControlTick_;
        const float dtSec = static_cast<float>(elapsedTicks) / 1000.0f;

        // Apply RC joystick as position increment (velocity-style control)
        targetYawRad_ += rcYawInput_ * RC_YAW_SENSITIVITY_RADPS * dtSec;
        targetPitchRad_ += rcPitchInput_ * RC_PITCH_SENSITIVITY_RADPS * dtSec;

        clampTargets();
        motors_.pitch->cmdPosVel(targetPitchRad_, RC_MAX_SPEED_RADPS,
                                 PITCH_LIMIT_MIN_RAD, PITCH_LIMIT_MAX_RAD);
        motors_.yaw->cmdPosVel(targetYawRad_, RC_MAX_SPEED_RADPS,
                               YAW_LIMIT_RIGHT_RAD, YAW_LIMIT_LEFT_RAD);
        lastControlTick_ = now;
        return;
    }

    // AUTO state: vision-driven control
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

    motors_.pitch->cmdPosVel(targetPitchRad_, INSPECT_PITCH_SPEED_RADPS,
                             PITCH_LIMIT_MIN_RAD,
                             PITCH_LIMIT_MAX_RAD);
    motors_.yaw->cmdPosVel(targetYawRad_, INSPECT_YAW_SPEED_RADPS,
                           YAW_LIMIT_RIGHT_RAD, YAW_LIMIT_LEFT_RAD);
    lastControlTick_ = now;
}


void Standard::update(void *_param)
{
    updateGimbalErrorDebug(motors_.pitch, motors_.yaw);

    const bool yawResetRequested =
            resetRequestedMotor(DebugData::yawMotorResetRequest, motors_.yaw);
    const bool pitchResetRequested =
            resetRequestedMotor(DebugData::pitchMotorResetRequest, motors_.pitch);
    if (yawResetRequested || pitchResetRequested) {
        noteFaultEvent(GIMBAL_FAULT_REASON_VISION_MOTOR_RESET);
        refreshDebugMotorData();
        updateVisionFeedback();
        recordFaultSnapshot(consumeFaultEvents());
        return;
    }

    if (syncChangedPidToRam(motors_.pitch, motors_.yaw)) {
        refreshDebugMotorData();
        updateVisionFeedback();
        recordFaultSnapshot(consumeFaultEvents());
        return;
    }

    refreshDebugMotorData();
    pullControlState(_param);

    // Auto-promote to AUTO when vision is online, unless RC forces STOP
    if (controlStateCmd_ != FSMState_e::STOP &&
        vision.onlineWithin(VISION_RX_TIMEOUT_MS)) {
        controlStateCmd_ = FSMState_e::AUTO;
        msg.state = controlStateCmd_;
    }

    // Only apply vision control in AUTO state; in RUN/INSPECT state, RC controls
    if (controlStateCmd_ == FSMState_e::AUTO) {
        applyVisionControl();
    }
    updateVisionFeedback();
    this->stateFactory_.update();
    recordFaultSnapshot(consumeFaultEvents());
}

PINYMOTOR::IMotor *Standard::pitch() const { return motors_.pitch; }
PINYMOTOR::IMotor *Standard::yaw() const { return motors_.yaw; }
