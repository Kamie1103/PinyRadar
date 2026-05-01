# Findings

## Current Packet Direction
- `Src/App/RobotModules/Gimbal/Vision/packet.hpp` contains PC/radar protocol-style data:
  - `ReceivePacket`: data the PC receives, so from the embedded side this is TX.
  - `SendPacket`: data the PC sends, so from the embedded side this is RX.
- `VisionPacketImpl.hpp` contains camera/vision-node protocol:
  - `VisionRxPacket`: camera/vision node to gimbal, currently `detect/x/y/vx/vy`.
  - `VisionTxPacket`: gimbal to camera/vision node, currently `yaw/pitch`.

## Current Gimbal Control Flow
- USB callback queues `VisionRxPacket::Data_u` when length matches the receive packet.
- `CommManager::rxTask()` calls `Vision::receive()`, then `VisionRxPacket::decompress()`.
- `Standard::resolveVisionTargets()` uses `x/y/vx/vy` as angular offsets and lead terms, then calls `cmdPosVel()`.
- `detect` is present in the packet but not currently required for lock.

## Risks Noted
- `VisionTxPacket::ID` and `VisionRxPacket::ID` are `uint16_t`, but packet headers are `uint8_t`.
- Existing `packet.hpp` helper functions copy from vectors without size checks.
- Debug visibility is limited: no consolidated target/measured/error/vision state snapshot.

## Test Layout
- Host tests live under `test/` and use Catch2 v3.
- Existing tests cover PID utilities only.
- Pure packet helpers can be tested in host tests.
- Full `Vision` and `Standard` runtime objects depend on FreeRTOS/USB/CAN, so testable behavior should be isolated into header-only/pure helpers where practical.
- `VisionPacketImpl.hpp` includes `StmLog.hpp`, which pulls SEGGER RTT dependencies; host tests should avoid depending on that header unless logging is abstracted.

## Implementation Notes
- Added `VisionTargetResolver.hpp` as a pure helper for target calculation and debug snapshots.
- Added PC packet direction aliases:
  - `RadarTxPacket`: embedded side to PC, maps to original `ReceivePacket`.
  - `RadarRxPacket`: PC to embedded side, maps to original `SendPacket`.
- Added `PcLink` as a framework-compatible node, but did not instantiate it in `AppManager` because no source currently populates the radar TX data.
- `RadarRxPacket` can be larger than a single USB FS packet, so `PcLink` uses `PacketStreamAssembler` to reconstruct split incoming packets byte by byte.
- Generic `RxPacket` frequency alone is not enough to detect disconnects because it is updated only on receive; it now also tracks `lastReceiveTick()` and `onlineWithin()`.
