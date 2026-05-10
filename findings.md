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

## Cleanup Pass Notes
- User-confirmed obsolete RAM globals are concentrated in `VisionPacketImpl.hpp`, `Vision.cpp`, `Standard.cpp`, and the gimbal host test.
- `visionCommStats` drives communication counters and raw RX frame snapshots only; packet frame debug snapshots `visionRx`/`visionTx` can remain without it.
- PID read/sync request state is a self-contained debug/tuning path in `Standard.cpp`; removing it should also remove the local sync baseline helpers.
- Manual angle override still appears active through `manualMotorEnable`, `manualYawRad`, and `manualPitchRad`; only the separate manual speed global was requested for deletion.
- User later requested `pitchPid` and `yawPid` back as direct debugger-edit targets. Keep those two globals and a small internal sync cache, but do not restore busy/done/failed/read request globals.
- `VisionTxFrameDebug_s`, `VisionRxFrameDebug_s`, and `MTMotor::PidDebugSnapshot_s` have no remaining consumer once `visionRx/visionTx` and PID readback state are removed.

## Vision Motor Reset Flag
- The Vision RX frame had 6 reserved flag bits after `setzero` and `enable`; one bit is now used as `motorReset`, leaving 5 reserved bits and preserving the 16-byte frame size.
- The embedded side treats `motorReset` as a request edge, not a level command: a continuous high flag resets once, then must go low before another reset can trigger.
- Offline/stale vision data clears the edge latch and does not trigger a reset from the last stored packet.
- `Standard::update()` reuses the existing `MTMotor::resetMotor()` path for both yaw and pitch when the vision request edge is consumed.
