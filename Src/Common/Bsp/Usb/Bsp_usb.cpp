#include "Bsp_usb.hpp"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "Soc.hpp"
#include "StmLog.hpp"
#include <cstring>

namespace {
volatile bool usbTaskReady = false;
volatile uint32_t earlyUsbRxDropCount = 0U;
} // namespace

#if defined SOC_USB_HS
extern USBD_HandleTypeDef hUsbDeviceHS;
#define USB_DEVICE hUsbDeviceHS
#elif defined SOC_USB_FS
extern USBD_HandleTypeDef hUsbDeviceFS;
#define USB_DEVICE hUsbDeviceFS
#endif

Usb::Usb() : Task("UsbTask", TaskPriority_e::MID1)
{
    rx_.queue = xQueueCreate(RX_QUEUE_LEN, sizeof(RxPacket_s));
    tx_.queue = xQueueCreate(TX_QUEUE_LEN, sizeof(TxPacket_s));
}

void usbParse(uint8_t *_data, uint16_t _len)
{
    if (!usbRuntimeReadyForCdcRx(usbTaskReady)) {
        earlyUsbRxDropCount = earlyUsbRxDropCount + 1U;
        return;
    }
    Usb::instance().parse(_data, _len);
}

void Usb::parse(uint8_t *_data, uint16_t _len)
{
    if (rx_.queue == nullptr || _data == nullptr || _len > RX_MAX_SIZE) {
        ++rx_.dropCnt;
        return;
    }

    rxIsrPacket_.len = _len;
    std::memcpy(rxIsrPacket_.buf, _data, _len);

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    if (xQueueSendFromISR(rx_.queue, &rxIsrPacket_,
                          &higherPriorityTaskWoken) == pdTRUE) {
        ++rx_.cnt;
    } else {
        ++rx_.dropCnt;
    }
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

int8_t Usb::send(const uint8_t *_data, uint16_t _len)
{
    if (tx_.queue == nullptr || _data == nullptr || _len > TX_MAX_SIZE) {
        return -1;
    }

    TxPacket_s packet{};
    packet.len = _len;
    if (_len > 0U) {
        std::memcpy(packet.buf, _data, _len);
    }

    if (xQueueSend(tx_.queue, &packet, 0) != pdTRUE) {
        ++tx_.dropCnt;
        return -1;
    }

    ++tx_.queuedCnt;
    return 0;
}

namespace {

USBD_CDC_HandleTypeDef *cdcHandle()
{
    return static_cast<USBD_CDC_HandleTypeDef *>(USB_DEVICE.pClassData);
}

bool cdcTxIdle()
{
    const auto *cdc = cdcHandle();
    return cdc != nullptr && cdc->TxState == 0U;
}

uint8_t cdcTransmit(uint8_t *_data, uint16_t _len)
{
    if (!cdcTxIdle()) {
        return USBD_BUSY;
    }
#if defined SOC_USB_HS
    return CDC_Transmit_HS(_data, _len);
#elif defined SOC_USB_FS
    return CDC_Transmit_FS(_data, _len);
#else
    (void)_data;
    (void)_len;
    return USBD_FAIL;
#endif
}

} // namespace

bool Usb::processTx()
{
    if (txInFlight_) {
        if (!cdcTxIdle()) {
            return false;
        }
        txInFlight_ = false;
        ++tx_.completeCnt;
    }

    if (!txCurrentValid_) {
        if (tx_.queue == nullptr ||
            xQueueReceive(tx_.queue, &txCurrent_, 0) != pdTRUE) {
            return false;
        }
        txCurrentValid_ = true;
    }

    const uint8_t status = cdcTransmit(txCurrent_.buf, txCurrent_.len);
    if (status == USBD_BUSY) {
        ++tx_.busyCnt;
        return false;
    }
    if (status != USBD_OK) {
        txCurrentValid_ = false;
        ++tx_.failCnt;
        LOG::error("Usb", "send failed");
        return true;
    }

    txCurrentValid_ = false;
    txInFlight_ = true;
    return true;
}

int8_t Usb::registerCallback(std::function<void(uint8_t *, uint16_t)> _cb)
{
    if (_cb) {
        cbList_.emplace_back(_cb);
        return 0;
    }
    return -1;
}

void Usb::dispatchRx(RxPacket_s &_packet)
{
    for (auto &cb : this->cbList_) {
        if (cb) {
            cb(_packet.buf, _packet.len);
        }
    }
}

void Usb::task()
{
    usbTaskReady = true;
    for (;;) {
        bool didWork = false;
        while (this->rx_.queue != nullptr &&
               xQueueReceive(this->rx_.queue, &rxTaskPacket_, 0) == pdTRUE) {
            dispatchRx(rxTaskPacket_);
            didWork = true;
        }

        if (processTx()) {
            didWork = true;
        }

        if (!didWork && this->rx_.queue != nullptr &&
            xQueueReceive(this->rx_.queue, &rxTaskPacket_,
                          pdMS_TO_TICKS(1)) ==
                    pdTRUE) {
            dispatchRx(rxTaskPacket_);
        }
    }
}
