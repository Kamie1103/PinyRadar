
#include "RefereeHandler.hpp"
#include "sdkconfig.h"

#if APP_USE_UI
#include "UI/UIApp.hpp"
#endif

void RefereeHandler::init(MsgBus_s *_bus, EventGroupHandle_t _event)
{
    this->msgBus_ = _bus;
    this->event = _event;

    referee.init(&REFEREE_UART, _event, this->bit_);
}

void RefereeHandler::handle()
{
    auto &rx = referee->receiver;

    rx.readRefereeData();
    rx.rxFreqCalc();

    rx.snapshot(refereeData_, receivedMask_);
    (void)receivedMask_;

    msg_.robotId = refereeData_.gameRobotStatus.robotId;

#if APP_USE_UI
    UI::APP::instance().client().updateID(msg_.robotId);
#endif

    msg_.remainHeat = refereeData_.gameRobotStatus.shooterHeatLimit -
                      ((msg_.robotId % 100 == 1) ?
                               refereeData_.powerHeatData.shooter_42mmBarrelHeat :
                               refereeData_.powerHeatData.shooter_17mmBarrelHeat);
    msg_.chassisPowerLimit = refereeData_.gameRobotStatus.chassisPowerLimit;
    msg_.chassisPowerBuffer = refereeData_.powerHeatData.chassisPowerBuffer;
    msg_.bulletSpeed = refereeData_.shootData.bulletSpeed;
    msg_.currentHP = refereeData_.gameRobotStatus.currentHP;
    msg_.gameTime = refereeData_.gameStatus.stageRemainTime;
    msg_.isPlay = refereeData_.gameStatus.gameType == 0x01;
    msg_.rxFreq = rx.getRxFreq();

    notify(&msg_, msgBus_->refereeQueue);
}

void RefereeHandler::notify(Msg *_msg, QueueHandle_t _queue) { xQueueSend(_queue, _msg, 0); }
