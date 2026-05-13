#include "AppManager.hpp"
#include "sdkconfig.h"
#if APP_USE_COMM
#include "CommManager.hpp"
#endif

// DAC/GalvoScanner disabled: SPI3 conflicts with UART5 (SBUS)
// #if APP_USE_GIMBAL && TARGET_STM32H723
// #include "Dac8563.hpp"
// #include "GalvoScanner.hpp"
// #endif

#if APP_USE_GIMBAL
#ifdef GIMBAL_TYPE
#include GIMBAL_FILE
#endif
#endif

#include "Cmd.hpp"
#include "Test/TestModule.hpp"
#include "Bsp.hpp"
#include "Lazy.hpp"

#ifndef APP_USE_RADAR_REFEREE
#define APP_USE_RADAR_REFEREE (APP_USE_COMM && APP_USE_GIMBAL && EXTENSION_REFEREE)
#endif

#if EXTENSION_BUZZER
#include "Buzzer.hpp"
#endif

#if APP_USE_DAEMONS
#include "Daemons.hpp"
#endif

#if APP_USE_RADAR_REFEREE
#include "RadarReferee.hpp"
#endif

// DAC/GalvoScanner disabled: SPI3 conflicts with UART5 (SBUS)
// #if APP_USE_GIMBAL && TARGET_STM32H723
// extern SPI_HandleTypeDef hspi3;
// extern TIM_HandleTypeDef htim7;
// #endif

//---------------------------------------------------------------------------------------------------

#if APP_USE_INS
#include "INS.hpp"
Lazy<INS_SYS::INS> ins;
#endif

//---------------------------------------------------------------------------------------------------

Lazy<Cmd> cmd;

#if APP_USE_GIMBAL
Lazy<GIMBAL::GIMBAL_TYPE> gimbal;
#endif

#if APP_USE_RADAR_REFEREE
Lazy<RADAR_REFEREE::RadarReferee> radarReferee;
#endif

//---------------------------------------------------------------------------------------------------

#if APP_USE_UI
#include "UI/UIApp.hpp"
#endif

//---------------------------------------------------------------------------------------------------

void AppManager::initApp()
{
// DAC/GalvoScanner disabled: SPI3 conflicts with UART5 (SBUS)
// #if APP_USE_GIMBAL && TARGET_STM32H723
//     Power_5V_ON();
// #endif

#if EXTENSION_BUZZER
    BUZZER::buzz.init(&BEEP_TIMER, BEEP_TIM_CHANNEL, BEEP_APB_FREQ);
    BUZZER::buzz->playNote(BUZZER::PinyCore);
#endif

#if APP_USE_COMM
    schedule([]() { CommManager::instance().rxTask(); });
#endif

#if APP_USE_INS
    ins.init(&IMU_SPI);
#endif

// DAC/GalvoScanner disabled: SPI3 conflicts with UART5 (SBUS)
// #if APP_USE_GIMBAL && TARGET_STM32H723
//     DAC8563::instance().init(&hspi3, DAC_SYNC_GPIO_Port, DAC_SYNC_Pin, 10.0f);
//     DAC8563::instance().setInternalRef(true);
//     DAC8563::instance().setVoltage(DAC8563::CHANNEL_A, 0.0f);
//     DAC8563::instance().setVoltage(DAC8563::CHANNEL_B, 0.0f);
//     GalvoScanner::instance().init(&htim7);
//     schedule([]() { GalvoScanner::instance().task(); });
// #endif

    cmd.init();

#if APP_USE_GIMBAL
    gimbal.init();
    schedule([]() { gimbal->update(cmd->getMsgBus()); });
#endif

#if APP_USE_RADAR_REFEREE
    radarReferee.init();
    schedule([]() { radarReferee->update(); });
#endif

#if APP_USE_UI
    UI::APP::instance().init();
    schedule([]() { UI::APP::instance().task(); });
#endif
#if APP_USE_DAEMONS
    Daemons::instance().init();
    schedule([]() { Daemons::instance().update(); });
#endif

    // TestModule
    if constexpr (APP_USE_TEST) {
        TestModule::instance().init();
    }

#if APP_USE_COMM
    schedule([]() { CommManager::instance().txTask(); });
#endif
    // Generate threads at the end
    this->createApp();
}


void AppManager::createApp()
{
    // Test-Module Continuous Task
    if constexpr (APP_USE_TEST) {
        TestModule::instance();
    }

    uint32_t freeHeap = xPortGetFreeHeapSize();
    LOG::info("App", "init complete, Free Heap: %u", freeHeap);
}

void AppManager::task()
{
    while (true) {
        for (auto &task : this->tasks) {
            task();
        }
        vTaskDelay(1);
    }
}
//TODO:云台控制算法
//TODO:上位机通讯
