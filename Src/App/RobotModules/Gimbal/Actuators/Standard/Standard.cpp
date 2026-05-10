#include "Standard.hpp"

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <cmath>
#include "FreeRTOS.h"
#include "queue.h"

#include "RMD-X4-36.hpp"
#include "RMD-X2-7.hpp"
#include "Bsp_can.hpp"

#include "./State/State.hpp"

#if EXTENSION_REFEREE
#include "Referee.hpp"
#endif

using namespace GIMBAL;
using namespace PINYMOTOR;
using namespace PINYMOTOR::MTMOTOR;

namespace {

constexpr float MANUAL_MAX_SPEED_RADPS = 2.0f;
constexpr float VISION_CTRL_MIN_SPEED_RADPS = 0.1f;
constexpr float VISION_CTRL_MAX_SPEED_RADPS = 30.0f;
constexpr uint32_t ERROR_STATE_POLL_INTERVAL_MS = 100U;
#if GIMBAL_ENABLE_RADAR_LINK && EXTENSION_REFEREE
constexpr uint32_t RADAR_REFEREE_TX_PERIOD_MS = 200U;
constexpr uint32_t RADAR_LINK_RX_TIMEOUT_MS = 400U;
#endif

MotorPidDebug_s syncedPitchPid{};
MotorPidDebug_s syncedYawPid{};
bool syncedPitchPidValid = false;
bool syncedYawPidValid = false;
uint32_t lastErrorStatePollTick = 0U;
#if GIMBAL_ENABLE_RADAR_LINK && EXTENSION_REFEREE
uint32_t lastRadarRefereeTxTick = 0U;
uint8_t lastRadarCmd = 0U;
bool radarCmdSent = false;
#endif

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

#if GIMBAL_ENABLE_RADAR_LINK && EXTENSION_REFEREE
REFEREE::MapRobotData_s makeMapRobotData(const PcRxPacket::ProtoData_s &_radar)
{
    REFEREE::MapRobotData_s map{};
    map.enemyHeroPositionX = _radar.enemyHeroPositionX;
    map.enemyHeroPositionY = _radar.enemyHeroPositionY;
    map.enemyEngineerPositionX = _radar.enemyEngineerPositionX;
    map.enemyEngineerPositionY = _radar.enemyEngineerPositionY;
    map.enemyInfantry3PositionX = _radar.enemyInfantry3PositionX;
    map.enemyInfantry3PositionY = _radar.enemyInfantry3PositionY;
    map.enemyInfantry4PositionX = _radar.enemyInfantry4PositionX;
    map.enemyInfantry4PositionY = _radar.enemyInfantry4PositionY;
    map.enemyDronePositionX = _radar.enemyDronePositionX;
    map.enemyDronePositionY = _radar.enemyDronePositionY;
    map.enemySentryPositionX = _radar.enemySentryPositionX;
    map.enemySentryPositionY = _radar.enemySentryPositionY;
    map.allyHeroPositionX = _radar.allyHeroPositionX;
    map.allyHeroPositionY = _radar.allyHeroPositionY;
    map.allyEngineerPositionX = _radar.allyEngineerPositionX;
    map.allyEngineerPositionY = _radar.allyEngineerPositionY;
    map.allyInfantry3PositionX = _radar.allyInfantry3PositionX;
    map.allyInfantry3PositionY = _radar.allyInfantry3PositionY;
    map.allyInfantry4PositionX = _radar.allyInfantry4PositionX;
    map.allyInfantry4PositionY = _radar.allyInfantry4PositionY;
    map.allyDronePositionX = _radar.allyDronePositionX;
    map.allyDronePositionY = _radar.allyDronePositionY;
    map.allySentryPositionX = _radar.allySentryPositionX;
    map.allySentryPositionY = _radar.allySentryPositionY;
    return map;
}

REFEREE::RadarAutonomousCmd_s makeRadarAutonomousCmd(const PcRxPacket::ProtoData_s &_radar)
{
    REFEREE::RadarAutonomousCmd_s cmd{};
    cmd.radarCmd = _radar.radarCmd;
    return cmd;
}

REFEREE::RobotInteractionData_s makeRadarInteractionData(uint16_t _senderId,
                                                         const REFEREE::RadarAutonomousCmd_s &_cmd)
{
    REFEREE::RobotInteractionData_s interaction{};
    interaction.dataCmdId = REFEREE::RADAR_AUTONOMOUS_CMD_ID;
    interaction.senderId = _senderId;
    interaction.receiverId = REFEREE::REFEREE_SERVER_ID;
    std::memcpy(interaction.userData, &_cmd, sizeof(_cmd));
    return interaction;
}

void forwardRadarToReferee(PcLink &_radarLink)
{
    const uint32_t now = xTaskGetTickCount();
    if ((now - lastRadarRefereeTxTick) < pdMS_TO_TICKS(RADAR_REFEREE_TX_PERIOD_MS)) {
        return;
    }
    if (!_radarLink.onlineWithin(RADAR_LINK_RX_TIMEOUT_MS) || !referee) {
        return;
    }

    const auto &radar = _radarLink.data();
    const uint16_t senderId = referee->receiver.getRefereeData().gameRobotStatus.robotId;
    if (senderId == 0U) {
        return;
    }

    if (!radarCmdSent || radar.radarCmd != lastRadarCmd) {
        const auto cmd = makeRadarAutonomousCmd(radar);
        auto interaction = makeRadarInteractionData(senderId, cmd);
        const uint16_t dataLen = static_cast<uint16_t>(
                offsetof(REFEREE::RobotInteractionData_s, userData) + sizeof(cmd));
        static_cast<void>(referee->transmitter.sendData(
                static_cast<uint16_t>(REFEREE::CmdId_e::ROBOT_INTERACTION_DATA),
                reinterpret_cast<uint8_t *>(&interaction), dataLen));
        lastRadarCmd = radar.radarCmd;
        radarCmdSent = true;
        lastRadarRefereeTxTick = now;
        return;
    }

    auto map = makeMapRobotData(radar);
    static_cast<void>(referee->transmitter.sendData(
            static_cast<uint16_t>(REFEREE::CmdId_e::RADAR_TARGET_POSITIONX),
            reinterpret_cast<uint8_t *>(&map), sizeof(map)));
    lastRadarRefereeTxTick = now;
}
#endif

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

    if (consumeVisionMotorResetRequest(vision.onlineWithin(VISION_RX_TIMEOUT_MS),
                                       vision.data().motorReset,
                                       lastVisionMotorReset_)) {
        resetMotor(motors_.yaw);
        resetMotor(motors_.pitch);
        refreshDebugMotorData();
        updateVisionFeedback();
        return;
    }

    const bool yawResetRequested =
            resetRequestedMotor(DebugData::yawMotorResetRequest, motors_.yaw);
    const bool pitchResetRequested =
            resetRequestedMotor(DebugData::pitchMotorResetRequest, motors_.pitch);
    if (yawResetRequested || pitchResetRequested) {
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
#if GIMBAL_ENABLE_RADAR_LINK && EXTENSION_REFEREE
    forwardRadarToReferee(radarLink);
#endif
    this->stateFactory_.update();
}

PINYMOTOR::IMotor *Standard::pitch() const { return motors_.pitch; }
PINYMOTOR::IMotor *Standard::yaw() const { return motors_.yaw; }
