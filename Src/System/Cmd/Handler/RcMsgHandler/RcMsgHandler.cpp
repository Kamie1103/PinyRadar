#include "RcMsgHandler.hpp"
#include "sdkconfig.h"

#include "RemoteControl.hpp"

#ifdef CHASSIS_TYPE
#include CHASSIS_FILE
#endif
#ifdef GIMBAL_TYPE
#include GIMBAL_FILE
#endif

#include "DT7.hpp"
#include "ET08A.hpp"
#include "VT13.hpp"

#include "Daemons.hpp"
#include "StmLog.hpp"

#include <cmath>
#include <cstring>

#include "magic_enum/magic_enum.hpp"

template <RCDevType_e DEV_TYPE>
RcMsgHandler<DEV_TYPE>::RcMsgHandler(UART_HandleTypeDef *_huart, EventGroupHandle_t &_event)
{
    createRcDev(_huart, _event);
};

template <RCDevType_e DEV_TYPE>
void RcMsgHandler<DEV_TYPE>::createRcDev(UART_HandleTypeDef *_huart, EventGroupHandle_t &_event)
{
    if constexpr (DEV_TYPE == RCDevType_e::DT7) {
        rc_ = std::make_unique<DT7>(_huart, _event, this->bit_);
    } else if constexpr (DEV_TYPE == RCDevType_e::ET08A) {
        rc_ = std::make_unique<ET08A>(_huart, _event, this->bit_);
    } else if constexpr (DEV_TYPE == RCDevType_e::VT13) {
        rc_ = std::make_unique<VT13>(_huart, _event, this->bit_);
    }
    scheduleDaemon();
}

template <RCDevType_e DEV_TYPE> void RcMsgHandler<DEV_TYPE>::scheduleDaemon()
{
#if APP_USE_DAEMONS
    Daemons::instance().schedule([this]() {
        static uint32_t updateCnt = 0;
        if (!this->rc_->isOnline()) {
            // Safety: send STOP to gimbal when RC is offline
            if (this->msgBus_ != nullptr && this->msgBus_->gimbalQueue != nullptr) {
                GimbalMsg_s stopMsg{};
                stopMsg.msgType = MsgType_e::GIMBAL;
                stopMsg.state = GIMBAL::FSMState_e::STOP;
                stopMsg.yaw = 0.0f;
                stopMsg.pitch = 0.0f;
                xQueueSend(this->msgBus_->gimbalQueue, &stopMsg, 0);
            }

            if (xTaskGetTickCount() - updateCnt >= 2000) {
                updateCnt = xTaskGetTickCount();
                LOG::warn("RcMsgHandler", "%s offline", magic_enum::enum_name(DEV_TYPE).data());
            }
        }
    });
#endif
}

template <RCDevType_e DEV_TYPE> void RcMsgHandler<DEV_TYPE>::init(MsgBus_s *_bus, EventGroupHandle_t _event)
{
    msgBus_ = _bus;
    this->event = _event;
}

template <RCDevType_e DEV_TYPE> void RcMsgHandler<DEV_TYPE>::handle()
{
    rc_->parse();

    masterHandle();
}

/**
 * @brief Master handler for processing remote controller messages
 * 
 * @details Since remote controllers vary widely in channel configurations and button mappings
 *          a universal processing method cannot be implemented. Users should acquire data from 
 *          their specific remote controller, normalize it as needed, and implement custom
 *          interaction logic based on the application requirements.
 */
template <RCDevType_e DEV_TYPE> void RcMsgHandler<DEV_TYPE>::masterHandle()
{
    // User-defined processing logic goes here ↓
    if constexpr (DEV_TYPE == RCDevType_e::DT7) {
        DT7::RcData_s *rcData = static_cast<DT7::RcData_s *>(rc_->getData());
        (void)rcData;
    } else if constexpr (DEV_TYPE == RCDevType_e::ET08A) {
        ET08A::RcData_s *rcData = static_cast<ET08A::RcData_s *>(rc_->getData());

        GimbalMsg_s gMsg{};
        gMsg.msgType = MsgType_e::GIMBAL;

        // Safety first: if RC offline, force STOP
        if (!rc_->isOnline()) {
            gMsg.state = GIMBAL::FSMState_e::STOP;
            gMsg.yaw = 0.0f;
            gMsg.pitch = 0.0f;
            notify(&gMsg, msgBus_->gimbalQueue);
            return;
        }

        // switchRight determines primary control mode
        // DOWN = STOP (highest priority, motor disable)
        // MID  = local control (STOP/RUN/INSPECT depending on switchLeft)
        // UP   = AUTO (vision/PC control)
        switch (rcData->switchRight) {
        case ET08A::Sw_e::DOWN:
            gMsg.state = GIMBAL::FSMState_e::STOP;
            gMsg.yaw = 0.0f;
            gMsg.pitch = 0.0f;
            break;

        case ET08A::Sw_e::MID:
            // switchLeft DOWN = RUN (manual joystick control)
            // switchLeft MID  = STOP (physical default)
            // switchLeft UP   = INSPECT (auto sweep)
            if (rcData->switchLeft == ET08A::Sw_e::UP) {
                gMsg.state = GIMBAL::FSMState_e::INSPECT;
                gMsg.yaw = 0.0f;
                gMsg.pitch = 0.0f;
            } else if (rcData->switchLeft == ET08A::Sw_e::DOWN) {
                gMsg.state = GIMBAL::FSMState_e::RUN;
                // Normalize joystick: ch range [353, 1694], center 1024
                // Output range [-1.0, 1.0]
                constexpr float chRange =
                        static_cast<float>(ET08A::CH_VALUE_MAX - ET08A::CH_VALUE_OFFSET);
                const float normYaw = static_cast<float>(rcData->ch0) / chRange;
                const float normPitch = static_cast<float>(rcData->ch1) / chRange;

                // Apply deadzone
                constexpr float DEADZONE = 0.05f;
                gMsg.yaw = (std::fabs(normYaw) < DEADZONE) ? 0.0f : -normYaw;
                gMsg.pitch = (std::fabs(normPitch) < DEADZONE) ? 0.0f : -normPitch;
            } else {
                gMsg.state = GIMBAL::FSMState_e::STOP;
                gMsg.yaw = 0.0f;
                gMsg.pitch = 0.0f;
            }
            break;

        case ET08A::Sw_e::UP:
            gMsg.state = GIMBAL::FSMState_e::AUTO;
            gMsg.yaw = 0.0f;
            gMsg.pitch = 0.0f;
            break;

        default:
            // Unknown switch position, safety fallback
            gMsg.state = GIMBAL::FSMState_e::STOP;
            gMsg.yaw = 0.0f;
            gMsg.pitch = 0.0f;
            break;
        }

        notify(&gMsg, msgBus_->gimbalQueue);

    } else if constexpr (DEV_TYPE == RCDevType_e::VT13) {
        VT13::RcData_s *rcData = static_cast<VT13::RcData_s *>(rc_->getData());
        (void)rcData;
    }
    // User-defined processing logic goes here ↑
}

template <RCDevType_e DEV_TYPE> void RcMsgHandler<DEV_TYPE>::notify(Msg *_msg, QueueHandle_t _queue)
{
    xQueueSend(_queue, _msg, 0);
}

// Explicit template instantiation
#if EXTENSION_DT7
template class RcMsgHandler<RCDevType_e::DT7>;
#elif EXTENSION_ET08A
template class RcMsgHandler<RCDevType_e::ET08A>;
#endif
#if EXTENSION_VT13
template class RcMsgHandler<RCDevType_e::VT13>;
#endif
