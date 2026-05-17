#include "MTMotor.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>

#include "Bsp_can.hpp"
#include "MotorCommonMacros.hpp"

using namespace PINYMOTOR;
using namespace MTMOTOR;

namespace {
constexpr uint16_t ACTIVE_ANGLE_REPLY_CYCLE_10MS = 1;
} // namespace

MTMotor::MTMotor(const char _name[16], InitConfig_s _config)
        : IMotor(_name, _config), rxStream_(xMessageBufferCreate(64))
{
    rxMutex_ = xSemaphoreCreateMutex();
    this->cmd_.clear();
}

MTMotor::~MTMotor()
{
    Can::instance().unregisterCallback(reinterpret_cast<canHandle *>(regInfo_.pComHandle),
                                       regInfo_.model.rxBaseId + regInfo_.offsetId);
    if (rxStream_ != nullptr) {
        vMessageBufferDelete(rxStream_);
        rxStream_ = nullptr;
    }
    if (rxMutex_ != nullptr) {
        vSemaphoreDelete(rxMutex_);
        rxMutex_ = nullptr;
    }
    this->cancelMotor();
}

void MTMotor::updateCtrlMode() { ctrlId_ = regInfo_.model.txBaseId + regInfo_.offsetId; }

void MTMotor::overrideStats(const Status_s &_stats) { status_ = _stats; }

bool MTMotor::isEnable() const { return this->cmd_.SW; }

void MTMotor::initModel(int32_t _measureMin, int32_t _measureMax,
                        const Status_s &_stats)
{
    regInfo_.model.measureMin = static_cast<uint16_t>(_measureMin);
    regInfo_.model.measureMax = static_cast<uint16_t>(_measureMax);
    regInfo_.model.reductionRatio = 1.0f;
    regInfo_.model.rxBaseId = 0x240;
    regInfo_.model.txBaseId = 0x140;

    overrideStats(_stats);
    registerRecvCallback(regInfo_.model.rxBaseId + regInfo_.offsetId);
    updateCtrlMode();
    static_cast<void>(setActiveReplyAngle(true, ACTIVE_ANGLE_REPLY_CYCLE_10MS));
}

void MTMotor::registerRecvCallback(uint16_t _rxId)
{
    Can::instance().registerCallback(reinterpret_cast<canHandle *>(regInfo_.pComHandle), _rxId,
                                     [this](const uint8_t *_rxBuf) {
                                         BaseType_t woken = pdFALSE;
                                         xMessageBufferSendFromISR(this->rxStream_, (void *)_rxBuf, 8, &woken);
                                         portYIELD_FROM_ISR(woken);
                                     });
}

MotorTypeDef_e MTMotor::send(uint16_t _sendId, std::array<uint8_t, 8> _txBuf, uint8_t _len)
{
    const HAL_StatusTypeDef status = Can::instance().transmitData(
            reinterpret_cast<canHandle *>(regInfo_.pComHandle), _sendId, _txBuf.data(), _len);
    lastTxStatus_ = static_cast<uint32_t>(status);
    if (status != HAL_OK) {
        ++txFailCount_;
    }
    return static_cast<MotorTypeDef_e>(status);
}

bool MTMotor::sendCommand(Command_e _cmd, std::array<uint8_t, 8> &_txBuf)
{
    _txBuf[0] = static_cast<uint8_t>(_cmd);
    return send(ctrlId_, _txBuf, 8) == static_cast<MotorTypeDef_e>(HAL_OK);
}

bool MTMotor::sendCommandAndWait(Command_e _cmd, std::array<uint8_t, 8> &_txBuf,
                                 uint32_t _timeoutMs)
{
    const TickType_t timeoutTicks = pdMS_TO_TICKS(_timeoutMs);
    if (rxMutex_ != nullptr && xSemaphoreTake(rxMutex_, timeoutTicks) != pdTRUE) {
        return false;
    }

    uint8_t staleData[8] = { 0 };
    while (xMessageBufferReceive(rxStream_, staleData, sizeof(staleData), 0) == sizeof(staleData)) {
        AUX_.recvCnt++;
        parse(staleData);
    }

    if (!sendCommand(_cmd, _txBuf)) {
        if (rxMutex_ != nullptr) {
            xSemaphoreGive(rxMutex_);
        }
        return false;
    }
    const bool result = waitResponse(_cmd, _timeoutMs);
    if (rxMutex_ != nullptr) {
        xSemaphoreGive(rxMutex_);
    }
    return result;
}

bool MTMotor::waitResponse(Command_e _cmd, uint32_t _timeoutMs)
{
    uint8_t rxData[8] = { 0 };
    const TickType_t timeoutTicks = pdMS_TO_TICKS(_timeoutMs);
    const TickType_t start = xTaskGetTickCount();

    while ((xTaskGetTickCount() - start) < timeoutTicks) {
        const TickType_t elapsed = xTaskGetTickCount() - start;
        const TickType_t remainingTicks = timeoutTicks > elapsed ? timeoutTicks - elapsed : 0;

        const size_t received = xMessageBufferReceive(rxStream_, rxData, sizeof(rxData), remainingTicks);
        if (received != sizeof(rxData)) {
            continue;
        }

        AUX_.recvCnt++;
        parse(rxData);

        if (rxData[0] == static_cast<uint8_t>(_cmd)) {
            return true;
        }

        if (_cmd == Command_e::READ_STATUS_2) {
            const uint8_t header = rxData[0];
            if (header == static_cast<uint8_t>(Command_e::TORQUE_CONTROL) ||
                header == static_cast<uint8_t>(Command_e::SPEED_CONTROL) ||
                header == static_cast<uint8_t>(Command_e::POSITION_CONTROL) ||
                header == static_cast<uint8_t>(Command_e::SINGLE_CIRCLE_POSITION) ||
                header == static_cast<uint8_t>(Command_e::INCREMENTAL_POSITION) ||
                header == static_cast<uint8_t>(Command_e::FORCE_POSITION_CONTROL)) {
                return true;
            }
        }
    }

    return false;
}

bool MTMotor::parse(const uint8_t *_rxBuf)
{
    const Command_e cmd = static_cast<Command_e>(_rxBuf[0]);
    switch (cmd) {
    case Command_e::TORQUE_CONTROL:
    case Command_e::SPEED_CONTROL:
    case Command_e::POSITION_CONTROL:
    case Command_e::SINGLE_CIRCLE_POSITION:
    case Command_e::INCREMENTAL_POSITION:
    case Command_e::FORCE_POSITION_CONTROL:
    case Command_e::READ_STATUS_2: {
        parseStatus2(_rxBuf);
        break;
    }
    case Command_e::READ_STATUS_1: {
        motorStatus_.temperature = static_cast<int8_t>(_rxBuf[1]);
        motorStatus_.voltage = static_cast<uint16_t>(_rxBuf[4] | (_rxBuf[5] << 8));
        motorStatus_.error_state = static_cast<uint16_t>(_rxBuf[6] | (_rxBuf[7] << 8));
        break;
    }
    case Command_e::READ_STATUS_3: {
        motorStatus_.temperature = static_cast<int8_t>(_rxBuf[1]);
        break;
    }
    case Command_e::READ_PID: {
        const auto pidIndex = static_cast<size_t>(_rxBuf[1]);
        uint32_t raw = static_cast<uint32_t>(_rxBuf[4]) |
                       (static_cast<uint32_t>(_rxBuf[5]) << 8) |
                       (static_cast<uint32_t>(_rxBuf[6]) << 16) |
                       (static_cast<uint32_t>(_rxBuf[7]) << 24);
        float value = 0.0f;
        std::memcpy(&value, &raw, sizeof(value));
        if (pidIndex < pids_.size()) {
            pids_[pidIndex] = value;
        }
        break;
    }
    case Command_e::READ_MULTI_POSITION: {
        multiPosition_ = static_cast<int32_t>(
                static_cast<uint32_t>(_rxBuf[4]) |
                (static_cast<uint32_t>(_rxBuf[5]) << 8) |
                (static_cast<uint32_t>(_rxBuf[6]) << 16) |
                (static_cast<uint32_t>(_rxBuf[7]) << 24));
        break;
    }
    case Command_e::READ_RAW_POSITION: {
        rawPosition_ = static_cast<int32_t>(
                static_cast<uint32_t>(_rxBuf[4]) |
                (static_cast<uint32_t>(_rxBuf[5]) << 8) |
                (static_cast<uint32_t>(_rxBuf[6]) << 16) |
                (static_cast<uint32_t>(_rxBuf[7]) << 24));
        break;
    }
    case Command_e::READ_POSITION_OFFSET: {
        positionOffset_ = static_cast<int32_t>(
                static_cast<uint32_t>(_rxBuf[4]) |
                (static_cast<uint32_t>(_rxBuf[5]) << 8) |
                (static_cast<uint32_t>(_rxBuf[6]) << 16) |
                (static_cast<uint32_t>(_rxBuf[7]) << 24));
        break;
    }
    case Command_e::READ_SINGLE_ENCODER: {
        singleEncoder_.encoder = static_cast<uint16_t>(_rxBuf[2] | (_rxBuf[3] << 8));
        singleEncoder_.encoderRaw = static_cast<uint16_t>(_rxBuf[4] | (_rxBuf[5] << 8));
        singleEncoder_.encoderOffset = static_cast<uint16_t>(_rxBuf[6] | (_rxBuf[7] << 8));
        break;
    }
    case Command_e::READ_MULTI_ANGLE: {
        const int32_t angleRaw = static_cast<int32_t>(
                static_cast<uint32_t>(_rxBuf[4]) |
                (static_cast<uint32_t>(_rxBuf[5]) << 8) |
                (static_cast<uint32_t>(_rxBuf[6]) << 16) |
                (static_cast<uint32_t>(_rxBuf[7]) << 24));
        multiAngleDeg_ = multiTurnAngleRawToDegrees(angleRaw);
        noteMultiTurnAngleFeedback(xTaskGetTickCount());
        updateMultiTurnPositionState(static_cast<float>(multiAngleDeg_));
        break;
    }
    case Command_e::READ_SINGLE_ANGLE: {
        const uint16_t angleRaw = static_cast<uint16_t>(_rxBuf[6] | (_rxBuf[7] << 8));
        singleAngleDeg_ = static_cast<double>(angleRaw) * 0.01;
        break;
    }
    case Command_e::SYSTEM_MODE: {
        runMode_ = _rxBuf[7];
        break;
    }
    default:
        break;
    }

    return true;
}

void MTMotor::parseStatus2(const uint8_t *_rxBuf)
{
    refreshMultiTurnAngleFeedbackState(xTaskGetTickCount());

    FeedbackState2_s fb{};
    std::memcpy(&fb, _rxBuf, sizeof(fb));

    motorStatus_.temperature = static_cast<int8_t>(fb.temperature);
    motorStatus_.torque_current = fb.iq;
    motorStatus_.speed = fb.speed;
    motorStatus_.angle = fb.pos;

    const float currentA = static_cast<float>(fb.iq) * 0.01f;
    this->data_.tempture = static_cast<float>(fb.temperature);
    this->data_.curr = regInfo_.isReverse ? -currentA : currentA;
    this->data_.torq = this->data_.curr * status_.torqueConstantNmPerA;

    updateVelocityState(static_cast<float>(fb.speed));
    if (!preferMultiTurnAngleFeedback_ || !multiTurnAngleFeedbackReady_) {
        updateSingleTurnPositionState(static_cast<float>(fb.pos));
    }
}

void MTMotor::refreshActiveAngleReply(uint32_t _now)
{
    if (!activeAngleReplyDesired_) {
        return;
    }

    if (!activeAngleReplyRefreshDue(
                _now, lastActiveAngleReplyTick_,
                pdMS_TO_TICKS(ACTIVE_ANGLE_REPLY_REFRESH_MS))) {
        return;
    }

    static_cast<void>(setActiveReplyAngle(true, ACTIVE_ANGLE_REPLY_CYCLE_10MS));
}

void MTMotor::refreshMultiTurnAngleFeedbackState(uint32_t _now)
{
    if (!multiTurnAngleFeedbackReady_) {
        return;
    }

    if (multiTurnAngleFeedbackExpired(
                _now, lastMultiTurnAngleFeedbackTick_,
                pdMS_TO_TICKS(MULTI_TURN_ANGLE_FEEDBACK_TIMEOUT_MS))) {
        multiTurnAngleFeedbackReady_ = false;
    }
}

void MTMotor::noteMultiTurnAngleFeedback(uint32_t _now)
{
    lastMultiTurnAngleFeedbackTick_ = _now;
    multiTurnAngleFeedbackReady_ = true;
}

void MTMotor::updateKinematicState(float _speedDps, float _angleDeg)
{
    updateVelocityState(_speedDps);
    updateSingleTurnPositionState(_angleDeg);
}

void MTMotor::updateVelocityState(float _speedDps)
{
    const float noumenaVel = deg2rad(_speedDps);
    this->data_.spdRadps = regInfo_.isReverse ? -noumenaVel : noumenaVel;
    this->data_.spdRpm = radps2rpm(this->data_.spdRadps);
}

void MTMotor::updateSingleTurnPositionState(float _angleDeg)
{
    const float noumenaAng = deg2rad(_angleDeg);
    const float rawAng = regInfo_.isReverse ? -noumenaAng : noumenaAng;
    this->data_.rawAng = rawAng;
    this->data_.ang = rawAng - this->data_.zeroAng;
    this->data_.singleCirAng = rangeMap(this->data_.ang / this->rr(), -PI, PI);

    if (this->globalState == GlobalState_e::OFFLINE || this->globalState == GlobalState_e::UNRECOGNIZED) {
        this->globalState = GlobalState_e::ONLINE;
        this->data_.angLast = this->data_.ang;
    }

    const float delta = this->data_.ang - this->data_.angLast;
    if (delta > PI) {
        this->data_.cirNum -= 1.f / this->rr();
    } else if (delta < -PI) {
        this->data_.cirNum += 1.f / this->rr();
    }

    this->data_.multipCirAng = this->data_.singleCirAng + (TWO_PI * this->data_.cirNum);
    this->data_.angLast = this->data_.ang;
}

void MTMotor::updateMultiTurnPositionState(float _angleDeg)
{
    const float noumenaAng = deg2rad(_angleDeg);
    const float rawAng = regInfo_.isReverse ? -noumenaAng : noumenaAng;
    this->data_.rawAng = rawAng;
    this->data_.ang = rawAng - this->data_.zeroAng;
    this->data_.multipCirAng = this->data_.ang / this->rr();
    this->data_.singleCirAng = rangeMap(this->data_.multipCirAng, -PI, PI);
    this->data_.cirNum = this->data_.multipCirAng / TWO_PI;
    this->data_.angLast = this->data_.ang;

    if (this->globalState == GlobalState_e::OFFLINE || this->globalState == GlobalState_e::UNRECOGNIZED) {
        this->globalState = GlobalState_e::ONLINE;
    }
}


MotorTypeDef_e MTMotor::ctrl()
{
    std::array<uint8_t, 8> txBuf{};

    if (this->cmd_.SW) {
        switch (this->cmd_.curCmdType) {
        case MotorCmdType_e::SET_ELEC: {
            const int16_t current = static_cast<int16_t>(std::round(this->cmd_.elec * 100.0f));
            torqueCtrl(txBuf, current);
            break;
        }
        case MotorCmdType_e::SET_TORQ: {
            const float targetCurrent = status_.torqueConstantNmPerA == 0.0f ?
                                                0.0f :
                                                (this->cmd_.torq / status_.torqueConstantNmPerA);
            const int16_t current = static_cast<int16_t>(std::round(targetCurrent * 100.0f));
            torqueCtrl(txBuf, current);
            break;
        }
        case MotorCmdType_e::SET_VEL: {
            const int32_t speedDps = static_cast<int32_t>(std::round(rad2deg(this->cmd_.vel)));
            speedCtrl(txBuf, speedDps);
            break;
        }
        default:
            absPosCtrl(txBuf);
            break;
        }
    } else if (!this->cmd_.SW && this->cmd_.prevSW) {
        if (this->posPID_ != nullptr)
            this->posPID_->reset();
        if (this->velPID_ != nullptr)
            this->velPID_->reset();
        disable(txBuf);
    } else if (!this->cmd_.SW && !this->cmd_.prevSW) {
        readState2(txBuf);
    }

    return send(ctrlId_, txBuf, 8);
}


void MTMotor::disable(std::array<uint8_t, 8> &_txBuf)
{
    this->cmd_.updateSW(false);
    _txBuf.fill(0);
    _txBuf[0] = static_cast<uint8_t>(Command_e::MOTOR_OFF);
}

void MTMotor::readState2(std::array<uint8_t, 8> &_txBuf)
{
    _txBuf.fill(0);
    _txBuf[0] = static_cast<uint8_t>(Command_e::READ_STATUS_2);
}

void MTMotor::absPosCtrl(std::array<uint8_t, 8> &_txBuf)
{
    TransmitMsg_s data{};

    uint16_t speedLimit = static_cast<uint16_t>(std::round(std::fabs(rad2deg(this->cmd_.vel))));
    if (speedLimit == 0) {
        speedLimit = status_.speedMaxDps;
    }
    data.maxspeed = std::min(speedLimit, status_.speedMaxDps);
    data.pos = regInfo_.isReverse ?
                       -static_cast<int32_t>(std::round(rad2deg(this->cmd_.pos) * 100.0f)) :
                       static_cast<int32_t>(std::round(rad2deg(this->cmd_.pos) * 100.0f));
    std::memcpy(_txBuf.data(), &data, sizeof(data));
}

void MTMotor::speedCtrl(std::array<uint8_t, 8> &_txBuf, int32_t _speedDps,
                        uint8_t _maxTorque)
{
    _txBuf.fill(0);
    _txBuf[0] = static_cast<uint8_t>(Command_e::SPEED_CONTROL);
    _txBuf[1] = _maxTorque;

    const int32_t speedDps = regInfo_.isReverse ? -_speedDps : _speedDps;
    _txBuf[4] = static_cast<uint8_t>(speedDps);
    _txBuf[5] = static_cast<uint8_t>(speedDps >> 8);
    _txBuf[6] = static_cast<uint8_t>(speedDps >> 16);
    _txBuf[7] = static_cast<uint8_t>(speedDps >> 24);
}

void MTMotor::torqueCtrl(std::array<uint8_t, 8> &_txBuf,
                         int16_t _currentCentiAmp)
{
    _txBuf.fill(0);
    _txBuf[0] = static_cast<uint8_t>(Command_e::TORQUE_CONTROL);

    const int16_t current = regInfo_.isReverse ?
                                    static_cast<int16_t>(-_currentCentiAmp) :
                                    _currentCentiAmp;
    _txBuf[4] = static_cast<uint8_t>(current);
    _txBuf[5] = static_cast<uint8_t>(current >> 8);
}


MotorTypeDef_e MTMotor::update()
{
    refreshMultiTurnAngleFeedbackState(xTaskGetTickCount());

    uint8_t rxData[8];
    const bool rxLocked = rxMutex_ != nullptr && xSemaphoreTake(rxMutex_, 0) == pdTRUE;
    if (rxLocked || rxMutex_ == nullptr) {
        while (xMessageBufferReceive(rxStream_, rxData, 8, 0) == 8) {
            AUX_.recvCnt++;
            parse(rxData);
        }
        if (rxLocked) {
            xSemaphoreGive(rxMutex_);
        }
    }
    calcRecvFreq();

    taskENTER_CRITICAL();
    this->parseCmd();
    taskEXIT_CRITICAL();

    const MotorTypeDef_e status = ctrl();
    refreshActiveAngleReply(xTaskGetTickCount());
    return status;
}

void MTMotor::overrideReductionRatio(float _newReductionRatio)
{
    regInfo_.model.reductionRatio = _newReductionRatio;
    status_.torqueMaxNm *= _newReductionRatio;
    status_.torqueConstantNmPerA *= _newReductionRatio;
}

bool MTMotor::motorOff()
{
    std::array<uint8_t, 8> tx{};
    return sendCommand(Command_e::MOTOR_OFF, tx);
}

bool MTMotor::motorStop()
{
    std::array<uint8_t, 8> tx{};
    return sendCommand(Command_e::MOTOR_STOP, tx);
}

bool MTMotor::resetMotor()
{
    std::array<uint8_t, 8> tx{};
    return sendCommand(Command_e::SYSTEM_RESET, tx);
}

bool MTMotor::readStatus(MotorStatus_s &_status)
{
    std::array<uint8_t, 8> tx{};
    if (!sendCommandAndWait(Command_e::READ_STATUS_2, tx)) {
        return false;
    }

    _status = motorStatus_;
    return true;
}

bool MTMotor::readErrorState(uint16_t &_errorState)
{
    std::array<uint8_t, 8> tx{};
    if (!sendCommandAndWait(Command_e::READ_STATUS_1, tx)) {
        return false;
    }

    _errorState = motorStatus_.error_state;
    return true;
}

bool MTMotor::requestErrorState()
{
    std::array<uint8_t, 8> tx{};
    return sendCommand(Command_e::READ_STATUS_1, tx);
}

bool MTMotor::positionControlAsync(int32_t _angleCentiDeg,
                                   uint16_t _maxSpeedDps)
{
    std::array<uint8_t, 8> tx{};

    const int32_t angle = regInfo_.isReverse ?
                                  -_angleCentiDeg :
                                  _angleCentiDeg;
    tx[2] = static_cast<uint8_t>(_maxSpeedDps);
    tx[3] = static_cast<uint8_t>(_maxSpeedDps >> 8);
    tx[4] = static_cast<uint8_t>(angle);
    tx[5] = static_cast<uint8_t>(angle >> 8);
    tx[6] = static_cast<uint8_t>(angle >> 16);
    tx[7] = static_cast<uint8_t>(angle >> 24);

    return sendCommand(Command_e::POSITION_CONTROL, tx);
}

bool MTMotor::positionControlAsync(float _degree,
                                   uint16_t _maxSpeedDps)
{
    const int32_t angle =
            static_cast<int32_t>(std::round(static_cast<double>(_degree) * 100.0));
    return positionControlAsync(angle, _maxSpeedDps);
}

bool MTMotor::readPID(PIDIndex_e _index)
{
    std::array<uint8_t, 8> tx{};
    tx[1] = static_cast<uint8_t>(_index);
    return sendCommandAndWait(Command_e::READ_PID, tx);
}

bool MTMotor::readPIDs()
{
    return std::ranges::all_of(allPIDIndices, [this](PIDIndex_e _pidIndex) {
        return readPID(_pidIndex);
    });
}

bool MTMotor::requestWritePIDToRam(PIDIndex_e _index, float _value)
{
    std::array<uint8_t, 8> tx{};
    tx[1] = static_cast<uint8_t>(_index);

    uint32_t raw = 0;
    std::memcpy(&raw, &_value, sizeof(raw));
    tx[4] = static_cast<uint8_t>(raw);
    tx[5] = static_cast<uint8_t>(raw >> 8);
    tx[6] = static_cast<uint8_t>(raw >> 16);
    tx[7] = static_cast<uint8_t>(raw >> 24);

    if (!sendCommand(Command_e::WRITE_PID_RAM, tx)) {
        return false;
    }

    const auto idx = static_cast<size_t>(_index);
    if (idx < pids_.size()) {
        pids_[idx] = _value;
    }
    return true;
}

bool MTMotor::writePIDToRam(PIDIndex_e _index, float _value)
{
    std::array<uint8_t, 8> tx{};
    tx[1] = static_cast<uint8_t>(_index);

    uint32_t raw = 0;
    std::memcpy(&raw, &_value, sizeof(raw));
    tx[4] = static_cast<uint8_t>(raw);
    tx[5] = static_cast<uint8_t>(raw >> 8);
    tx[6] = static_cast<uint8_t>(raw >> 16);
    tx[7] = static_cast<uint8_t>(raw >> 24);

    if (!sendCommandAndWait(Command_e::WRITE_PID_RAM, tx)) {
        return false;
    }

    const auto idx = static_cast<size_t>(_index);
    if (idx < pids_.size()) {
        pids_[idx] = _value;
    }
    return true;
}

bool MTMotor::writePIDToRom(PIDIndex_e _index, float _value)
{
    std::array<uint8_t, 8> tx{};
    tx[1] = static_cast<uint8_t>(_index);

    uint32_t raw = 0;
    std::memcpy(&raw, &_value, sizeof(raw));
    tx[4] = static_cast<uint8_t>(raw);
    tx[5] = static_cast<uint8_t>(raw >> 8);
    tx[6] = static_cast<uint8_t>(raw >> 16);
    tx[7] = static_cast<uint8_t>(raw >> 24);

    if (!sendCommandAndWait(Command_e::WRITE_PID_ROM, tx, 500)) {
        return false;
    }

    const auto idx = static_cast<size_t>(_index);
    if (idx < pids_.size()) {
        pids_[idx] = _value;
    }
    return true;
}

float MTMotor::pid(PIDIndex_e _index) const
{
    const auto idx = static_cast<size_t>(_index);
    return idx < pids_.size() ? pids_[idx] : 0.0f;
}

bool MTMotor::readMultiTurnPosition(int32_t &_position)
{
    std::array<uint8_t, 8> tx{};
    if (!sendCommandAndWait(Command_e::READ_MULTI_POSITION, tx)) {
        return false;
    }
    _position = multiPosition_;
    return true;
}

bool MTMotor::requestMultiTurnPosition()
{
    std::array<uint8_t, 8> tx{};
    return sendCommand(Command_e::READ_MULTI_POSITION, tx);
}

bool MTMotor::readRawPosition(int32_t &_rawPosition)
{
    std::array<uint8_t, 8> tx{};
    if (!sendCommandAndWait(Command_e::READ_RAW_POSITION, tx)) {
        return false;
    }
    _rawPosition = rawPosition_;
    return true;
}

bool MTMotor::readPositionOffset(int32_t &_offset)
{
    std::array<uint8_t, 8> tx{};
    if (!sendCommandAndWait(Command_e::READ_POSITION_OFFSET, tx)) {
        return false;
    }
    _offset = positionOffset_;
    return true;
}

bool MTMotor::readSingleEncoder(SingleEncoderData_s &_data)
{
    std::array<uint8_t, 8> tx{};
    if (!sendCommandAndWait(Command_e::READ_SINGLE_ENCODER, tx)) {
        return false;
    }
    _data = singleEncoder_;
    return true;
}

bool MTMotor::readMultiTurnAngle(double &_angleDeg)
{
    std::array<uint8_t, 8> tx{};
    if (!sendCommandAndWait(Command_e::READ_MULTI_ANGLE, tx)) {
        return false;
    }
    _angleDeg = multiAngleDeg_;
    return true;
}

bool MTMotor::requestMultiTurnAngle()
{
    std::array<uint8_t, 8> tx{};
    return sendCommand(Command_e::READ_MULTI_ANGLE, tx);
}

bool MTMotor::readSingleCircleAngle(double &_angleDeg)
{
    std::array<uint8_t, 8> tx{};
    if (!sendCommandAndWait(Command_e::READ_SINGLE_ANGLE, tx)) {
        return false;
    }
    _angleDeg = singleAngleDeg_;
    return true;
}

bool MTMotor::writeEncoderZeroToRom(uint32_t _offset)
{
    std::array<uint8_t, 8> tx{};
    tx[4] = static_cast<uint8_t>(_offset);
    tx[5] = static_cast<uint8_t>(_offset >> 8);
    tx[6] = static_cast<uint8_t>(_offset >> 16);
    tx[7] = static_cast<uint8_t>(_offset >> 24);
    return sendCommandAndWait(Command_e::WRITE_ZERO_POINT, tx, 500);
}

bool MTMotor::setCurrentAsEncoderZero()
{
    std::array<uint8_t, 8> tx{};
    return sendCommandAndWait(Command_e::SET_CURRENT_AS_ZERO, tx, 500);
}

bool MTMotor::setActiveReplyAngle(bool _enable, uint16_t _cycle10Ms)
{
    std::array<uint8_t, 8> tx{};
    tx[1] = static_cast<uint8_t>(Command_e::READ_MULTI_ANGLE);
    tx[2] = static_cast<uint8_t>(_enable ? 1 : 0);
    tx[3] = static_cast<uint8_t>(_cycle10Ms);
    tx[4] = static_cast<uint8_t>(_cycle10Ms >> 8);
    const bool sent = sendCommand(Command_e::ACTIVE_REPLY, tx);
    lastActiveAngleReplyTick_ = xTaskGetTickCount();
    activeAngleReplyDesired_ = _enable;
    preferMultiTurnAngleFeedback_ = _enable;
    if (!_enable) {
        multiTurnAngleFeedbackReady_ = false;
    }
    return sent;
}
