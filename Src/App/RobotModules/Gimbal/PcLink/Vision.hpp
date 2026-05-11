#pragma once

#include "TxPacket.hpp"
#include "RxPacket.hpp"
#include "PacketStreamAssembler.hpp"
#include "VisionPacketImpl.hpp"

namespace GIMBAL {

class Vision : public COMM::TxPacket<VisionTxPacket>, public COMM::RxPacket<VisionRxPacket, 3> {
public:
    enum class PCState_e : uint8_t {
        OFFLINE = 0u,
        ONLINE,
    } pcState = PCState_e::OFFLINE;

    Vision();
    bool receiverOnline(float _minFreqHz, uint32_t _timeoutMs = 200U) const;

private:
    void transmit(uint8_t *_buf, uint16_t _len) final;
    void registerCallback() final;

    COMM::PacketStreamAssembler<VisionRxPacket> rxAssembler_{};
};

} // namespace GIMBAL
