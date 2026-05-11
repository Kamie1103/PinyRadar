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

## Gimbal Fault Safety And Logging Findings
- The upper-computer AUTO path treats Vision RX `yaw/pitch` as absolute degrees and writes `targetYawRad_/targetPitchRad_` directly after degree-to-radian conversion.
- The pure lower-computer inspect path only alternates between endpoint targets and uses much lower speed than the upper-computer AUTO default.
- `visionCtrlMaxSpeedRadps()` already rejects non-finite speed config, but Vision RX `yaw/pitch` currently have no finite-value validation.
- STM32H723 flash geometry in this project is 1MB total, 8 sectors, 128KB per sector, and 256-bit flashword programming.
- Current linker scripts expose all 1024KB Flash to the program, so persistent logs in the last sector require reducing program Flash length to avoid overlap.
- The active build uses `Src/Common/Soc/stm32h723/link.ld`, not the generated HAL linker scripts, through `tools/cmake/GccArmNoneEabi.cmake`.
- MAITA motor `send()` is the narrowest point for per-motor CAN TX failure counting.
- `RxPacket` queue overflow was previously silent because `Vision.cpp` ignored `xQueueSend` return values.
- `configTICK_RATE_HZ` is 1000, so stored FreeRTOS ticks advance by 1000 counts per second.
- The modified `RadarTxPacket` already contained `operatorRequest`, so the safe compile fix is to make the packet consistently 30 bytes and include the field in CRC-covered compress/decompress.
- The fault logger's 256-sample RAM window is too large for DTCM alongside the existing heap/stack, so the logger singleton is placed in the existing AXI RAM `.ram_DMA*` region.
- Because `Dma::ram_alloc(SRAM)` previously started at the hardcoded `SOC_DMA_SRAM` base, it must now start at linker symbol `_ram_dma_end` to avoid overlapping static `.ram_DMA*` data.
- FDCAN notification was previously limited to bus-off; enabling the broader error-status mask gives the blackbox earlier CAN warning/passive/protocol/RAM-watchdog evidence.

## Radar And Radio Referee Routing Findings
- `radar_data_routing_summary.md` confirms radar coordinates should be sent as referee `0x0305` map data, without sender/receiver IDs.
- Robot-to-robot custom data should use referee `0x0301`; allied robot receivers are `1..7` for red and `101..107` for blue.
- Radar autonomous decision commands use `0x0301`, `data_cmd_id = 0x0121`, and `receiver_id = 0x8080`.
- Radio `0x0Axx` data is a receive path into the radar. The radar should not re-emit `0x0Axx`; if data is shared with robots, it needs a custom `0x0301` payload.
- The STM32H723 config already maps `REFEREE_UART` to `huart10`, and `RefereeHandler::init()` constructs the global referee object with that UART.
- `Standard.cpp` already has a partial radar-to-referee path for `0x0305` and `0x0121`; it should be generalized rather than replaced wholesale.
- `Referee::Transmitter::sendData()` uses one DMA-backed transmit buffer. The routing layer should avoid issuing multiple referee sends in the same update cycle; the implementation now guards sends with a 10ms shared referee TX interval.
- Radar and radio packets are not part of the gimbal control loop. Keeping them under `Gimbal/PcLink` or as members of `Standard` couples unrelated responsibilities; the code now lives under `RobotModules/RadarReferee`.
- `Vision` remains in the gimbal module because it directly controls/feeds back yaw and pitch.
