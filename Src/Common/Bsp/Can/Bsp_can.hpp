#pragma once

#include "Soc.hpp"
#include <functional>
#include <array>
#include "Singleton.hpp"
#include HAL_INCLUDE

class Can : public Singleton<Can> {
private:
    Can() = default;
    friend class Singleton<Can>;

public:
    using callback = std::function<void(const uint8_t *)>;

    struct Stats_s {
        uint32_t txFailCount = 0U;
        uint32_t busOffCount = 0U;
        uint32_t errorStatusCount = 0U;
        uint32_t lastErrorStatus = 0U;
    };
    /**
     * @brief can registerCallback
     */
    HAL_StatusTypeDef registerCallback(canHandle *_hcan, uint32_t _stdid, callback _pCallback);

    /**
     * @brief can unregisterCallback
     */
    void unregisterCallback(canHandle *_hcan, uint32_t _stdid);

    /**
    * @brief can初始化并配置滤波器，不过滤任何ID
    */
    HAL_StatusTypeDef init();

    /**
    * @brief can发送普通数据帧 */
    HAL_StatusTypeDef transmitData(canHandle *_hcan, uint16_t _stdid, uint8_t *_txData, uint32_t _len);

    /**
    * @brief can发送可变波特率数据帧
    */
    HAL_StatusTypeDef transmitBrsData(canHandle *_hcan, uint16_t _stdid, uint8_t *_txData, uint32_t _len);

    Stats_s stats(canHandle *_hcan) const;
    void recordErrorStatus(canHandle *_hcan, uint32_t _errorStatus);

    /**
    * @brief can rx callbackFromISR
    */
    void callbackFromISR(canHandle *_hcan, uint32_t _rxFifo);

    /**
    * @brief can check bus
    */
    void checkBus(canHandle *_hfdcan);

private:
    struct Handler_s {
        uint32_t stdid;
        callback func;
    };

    HAL_StatusTypeDef initSelf(canHandle *_hcan, uint32_t _fifo);
    Stats_s *mutableStats(canHandle *_hcan);
    const Stats_s *constStats(canHandle *_hcan) const;

    /* one can max recv device number */
    static constexpr uint8_t MAX_RECV_DEVICE = 9;

    uint8_t can1cnt = 0;
    std::array<Handler_s, MAX_RECV_DEVICE> cbTable1;
    Stats_s stats1_{};
    uint8_t can2cnt = 0;
    std::array<Handler_s, MAX_RECV_DEVICE> cbTable2;
    Stats_s stats2_{};
#if SOC_CAN_NUM == 3
    uint8_t can3cnt = 0;
    std::array<Handler_s, MAX_RECV_DEVICE> cbTable3;
    Stats_s stats3_{};
#endif
};
