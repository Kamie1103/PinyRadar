#pragma once

#include "TxPacket.hpp"
#include "RxPacket.hpp"
#include "VisionPacketImpl.hpp"

#ifndef GIMBAL_ENABLE_RADAR_LINK
#define GIMBAL_ENABLE_RADAR_LINK 0
#endif

#if GIMBAL_ENABLE_RADAR_LINK
#include "RadarPacketImpl.hpp"
#endif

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

    PacketStreamAssembler<VisionRxPacket> rxAssembler_{};
};

#if GIMBAL_ENABLE_RADAR_LINK
class PcLink : public COMM::TxPacket<PcTxPacket>, public COMM::RxPacket<PcRxPacket, 3> {
public:
    enum class LinkState_e : uint8_t {
        OFFLINE = 0U,
        ONLINE,
    } txState = LinkState_e::OFFLINE;

    explicit PcLink(float _txFreqHz = 10.0f);
    bool receiverOnline(float _minFreqHz, uint32_t _timeoutMs = 200U) const;

private:
    void transmit(uint8_t *_buf, uint16_t _len) final;
    void registerCallback() final;

    PacketStreamAssembler<PcRxPacket> rxAssembler_{};
};
#endif

} // namespace GIMBAL
