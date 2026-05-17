#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void usbParse(uint8_t *_data, uint16_t _len);

#ifdef __cplusplus
}

inline constexpr bool usbRuntimeReadyForCdcRx(bool _taskReady)
{
    return _taskReady;
}

#include "Singleton.hpp"
#include <cstddef>
#include <functional>
#include <vector>
#include "Task.hpp"
#include "queue.h"

inline constexpr size_t USB_TASK_STACK_WORDS = 1024U;

class Usb : public Singleton<Usb>, public Task<Usb, USB_TASK_STACK_WORDS> {
public:
    void parse(uint8_t *_data, uint16_t _len);
    int8_t send(const uint8_t *_data, uint16_t _len);
    int8_t registerCallback(std::function<void(uint8_t *, uint16_t)> _cb);


private:
    friend class Singleton<Usb>;
    friend class Task<Usb, USB_TASK_STACK_WORDS>;

    static constexpr uint16_t TX_MAX_SIZE = 64;
    static constexpr uint8_t TX_QUEUE_LEN = 16;
    static constexpr uint16_t RX_MAX_SIZE = 512;
    static constexpr uint8_t RX_QUEUE_LEN = 4;

    struct RxPacket_s {
        uint16_t len = 0;
        uint8_t buf[RX_MAX_SIZE]{};
    };

    struct RxStats_s {
        uint32_t cnt = 0;
        uint32_t dropCnt = 0;
        QueueHandle_t queue = nullptr;
    };

    struct TxPacket_s {
        uint16_t len = 0;
        uint8_t buf[TX_MAX_SIZE]{};
    };

    struct TxStats_s {
        uint32_t queuedCnt = 0;
        uint32_t completeCnt = 0;
        uint32_t dropCnt = 0;
        uint32_t busyCnt = 0;
        uint32_t failCnt = 0;
        QueueHandle_t queue = nullptr;
    };

    Usb();
    void task();
    bool processTx();
    void dispatchRx(RxPacket_s &_packet);

    std::vector<std::function<void(uint8_t *, uint16_t)> > cbList_;
    RxStats_s rx_;
    TxStats_s tx_;
    RxPacket_s rxTaskPacket_{};
    RxPacket_s rxIsrPacket_{};
    TxPacket_s txCurrent_{};
    bool txCurrentValid_ = false;
    bool txInFlight_ = false;
};

#endif
