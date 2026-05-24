# Findings

## 2026-05-24 Stable Radio Coordinate Priority
- Current `forwardRadarMapToClientsViaReferee()` requires radar USB RX to be online before sending `0x0305`, then builds map data from `RadarLink::data()`.
- Existing `applyRadioPositionFallback()` only fills enemy/opponent map coordinates that are `(0,0)` from `RadioInfoWaveRxPacket`; it does not prefer radio when radio updates are stable.
- `RadioInfoWaveRxPacket` carries opponent coordinates only: hero, engineer, infantry3, infantry4, aerial, and sentry. Friendly map coordinates still need to come from radar.

## 2026-05-24 Remove Inspect Mode And Pause Vision Data Exchange
- Inspect mode is concentrated in `Gimbal.hpp`, `Actuators/Standard/State/State.hpp`, `Standard.hpp`, `Standard.cpp`, and two gimbal host tests.
- `visionTx` and `visionRx` debug snapshots are declared in `VisionPacketImpl.hpp`, defined in `Vision.cpp`, written from `Vision::transmit()` and the USB receive callback, and asserted by one host test.
- Packet type definitions (`VisionTxPacket`, `VisionRxPacket`) are still used by the `Vision` link class and control code, so pausing transfer should not delete packet definitions.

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

## Upper Computer To Referee Serial Path Audit Findings
- Protocol PDF V1.3.0 says referee serial frames use `0xA5 + data_length + seq + CRC8 + cmd_id + data + CRC16`; `0x0301` has a 6-byte interaction header and content data up to 112 bytes; aggregate `cmd_id=0x0301` uplink frequency is 30 Hz.
- Protocol PDF table for radar autonomous decision `0x0121` defines an 8-byte `radar_cmd_t`: `radar_cmd`, `password_cmd`, and 6 password bytes. `radar_cmd` must change monotonically and only increase by 1 per trigger.
- Protocol PDF table for `0x0305` defines 48 bytes of map robot coordinate data in centimeters and a 5 Hz limit.
- Current config enables `TARGET_STM32H723`, `APP_USE_RADAR_REFEREE`, `APP_USE_COMM`, `APP_USE_GIMBAL`, `BSP_USE_USB`, `BSP_USE_UART`, and `EXTENSION_REFEREE`, so the module is compiled and scheduled in the active build.
- USB receive is a callback list, so `RadarLink`, `RadioLink`, and `Vision` callbacks coexist rather than overwriting each other.
- The radar receive path is: CDC RX callback -> `Usb::parse()` -> `Usb::task()` callback fan-out -> `RadarLink::rxAssembler_` -> `RxPacket` queue -> `CommManager::rxTask()` -> `RadarReferee::update()` -> `Referee::Transmitter::sendData()` -> `REFEREE_UART` DMA.
- `0x0305` map forwarding uses 48-byte `MapRobotData_s`, cmd id `RADAR_TARGET_POSITIONX`, 200 ms period, and 400 ms radar RX timeout. This matches the PDF's 48-byte, 5 Hz map-data path.
- `0x0301/0x0121` forwarding uses data length `6 + sizeof(RadarAutonomousCmd_s) = 14`, full frame length 23 bytes, `sender_id` from referee `gameRobotStatus.robotId`, and `receiver_id = 0x8080`. This matches the PDF framing and ID rules when the robot ID has already been received as 9 or 109.
- Radio info relay uses data length `6 + sizeof(RadioInfoRelayData_s) = 73`, full frame length 82 bytes, content ID `0x0200`, and round-robin friendly receivers. This fits the 112-byte content-data limit and keeps each receiver far below the 3720/5120 bytes per second receive cap.
- Current 0x0301 scheduling is autonomous 5 Hz max plus radio info relay 25 Hz max, with a shared 10 ms referee TX guard, so the aggregate 30 Hz `cmd_id=0x0301` limit is respected in this module.
- Risk: `radar_cmd` monotonic `+1` legality is not enforced locally; the code trusts the upper computer.
- Risk: `makeRadarAutonomousCmd()` always includes the last jamming key data. If `radar_cmd` changes after a key was sent, the old `password_cmd/key` can be retransmitted even without a new key update.
- Risk: `Referee::Transmitter::sendData()` always writes official frame `seq = 0` and ignores the return value from `HAL_UART_Transmit_DMA`; with the current 10 ms guard this is unlikely to collide for these frame sizes, but it is not a strong TX success signal.

## 2026-05-15 Radar Protocol Gap Review Findings
- Current `RadarLink` still transmits `RadarTxPacket` (`0x5B`) at 5 Hz through `TxPacket`, but no code populates `radarLink.setData()` from `Referee::Receiver`. Therefore fields such as `stageRemainTime`, ally HP, dart state, radar mark state, double-vulnerability state, and operator request remain their default values unless another future module writes them.
- The upper-computer feedback requirement is currently met only by `0x5C` for `robot_id/team/jam_level/radar_info`; the recommended `0x5D` extended config packet with `seq`, `valid_mask`, `game_type`, `game_progress`, and `stage_remain_time` is documented but not implemented.
- `lower_computer_ros2_tx_topic.md` describes `0xC6` as the preferred local compatibility packet for carrying `radar_cmd + password_cmd + key`; the firmware currently parses `0xC5` and `0xD5` only, so a `0xC6` frame from the upper computer would be ignored.
- The same ROS2 topic document describes optional official `0xA5` referee-frame passthrough from upper computer to referee UART. The firmware currently does not parse or queue raw `0xA5` frames from USB; it reconstructs only the supported `0x0301/0x0121`, `0x0305`, and radio relay frames internally.
- There is no lower-to-upper ACK/status packet for referee UART write results. The only available visibility is debugger-side counters/snapshots such as `UsbRxRawDebug_s`; upper-computer fields like `accepted_count`, `rejected_count`, `last_cmd_id`, `last_error`, and `serial_write_error_count` are not sent.
- `Referee::Receiver` and `Transmitter` use 128-byte data/tx limits and a 256-byte RX buffer, which is fine for the current radar paths (`0x0301` up to 118 bytes, `0x0305` 48 bytes), but cannot support protocol `0x0310` 300-byte custom-client data without buffer-policy changes.
- `0x0301/0x0121` now has local guards for monotonic `radar_cmd`, fresh key forwarding, referee `seq`, UART busy state, valid `0x020E`, and own-key update generation, but duplicate `password_cmd=2` throttling for the same cracked key is still not implemented.
- `forwardRadarAutonomousToReferee()` defaults `radarForCmd.radarCmd` to 0 when the radar USB packet is offline. If a key update or cracked-key verification is sent while `lastRadarCmd` is already greater than 0, the outgoing `0x0121` frame can carry a backward `radar_cmd=0`, which conflicts with the protocol's monotonic +1 rule. The fallback should preserve `lastRadarCmd` even when the radar packet is temporarily offline.
- `RadioJammingKeyRxPacket` frames are CRC-checked but their semantic contents are not checked before forwarding: `passwordCmd` is not limited to the supported value and the six key bytes are not verified as ASCII letters/digits. A malformed but CRC-valid `0xC5` packet could therefore become an invalid `0x0301/0x0121` frame.

## 2026-05-15 Full Radar Referee Completion Findings
- `0x5B` is now populated from `Referee::Receiver` snapshots: `0x0001` stage time, `0x0003` allied HP, `0x0105` dart remaining/selected target, `0x020C` radar mark bits, and `0x020E` double-vulnerability/key-update state.
- `0x5D` is implemented as a 16-byte guarded config packet. It uses `valid_mask` so startup defaults such as `robot_id=0`, `team=0`, or `radar_info=0` are not advertised as valid before the relevant referee frames arrive.
- `0x5E` is implemented as a 38-byte lower-to-upper status packet with accepted/rejected counts, last packet/cmd/error, UART write count/failure count, rate-limit count, drop count, queue depth, and last latency.
- `0xC6` is implemented as a 12-byte upper-to-lower command extension packet. `password_cmd=0` is command-only and requires a zero key; `password_cmd=2` requires a six-byte ASCII alnum key.
- Official `0xA5` passthrough is implemented with frame-header CRC8 and whole-frame CRC16 validation before writing the original bytes to the referee UART. The transmitter does not rewrite `seq`, `cmd_id`, payload, sender/receiver IDs, or CRC.
- Duplicate `password_cmd=2` cracked-key submissions are throttled for 10 seconds per identical key before sending `0x0301/0x0121`.

## 2026-05-17 Project-Wide Stack Overflow Audit Findings
- A full `-fstack-usage` probe compiled 126 project source files successfully and reported the highest non-HAL/non-log stack users as: `RadarReferee::update()` 904B, `RefereeHandler::handle()` 904B, `Usb::parse()` 544B, `Usb::task()` 536B, `RLS<3>::update()` 480B, `RadioLink` USB callback lambda 376B, and `Receiver::readRefereeData()` 280B.
- `UsbTask` is configured as `Task<Usb, 256>`, about 1KB on Cortex-M. `Usb::task()` has a local `RxPacket_s` with a 512-byte payload and `Usb::parse()` creates another 512-byte packet in the USB RX callback path. This directly explains USB-connected startup stack overflow.
- `CmdTask` is configured as `Task<Cmd, 256>`, about 1KB. `RefereeHandler::handle()` currently keeps a full `RefereeProt_s` local snapshot on the stack and calls `Receiver::readRefereeData()`, which itself keeps a 256-byte `RxSnapshot_s` local. This can exceed CmdTask headroom during referee UART traffic.
- `AppTask` is configured as `Task<AppManager, 512>`, about 2KB. `RadarReferee::update()` gets a 904B frame because the full `RefereeSnapshot_s` contains `RefereeProt_s` as a local object. It is less likely than UsbTask/CmdTask to be the current breakpoint, but it is still unnecessary stack pressure.
- `RadioLink` USB callback allocates raw referee and radio packet scratch frames locally; this runs nested under `UsbTask`, so reducing these locals will improve USB stack margin after the USB packet fix.
- `RLS<3>::update()` at 480B is compiled but the active `sdkconfig.h` has `APP_USE_CHASSIS 0`, so it is not on the current running task path. It should be revisited before enabling chassis/RLS, but it is not a current USB-startup overflow root cause.
- After moving large scratch buffers out of local stack frames and raising `UsbTask` to 1024 words, the same stack probe reports: `Usb::task()` 24B, `Usb::parse()` 32B, `RefereeHandler::handle()` 24B, `Receiver::readRefereeData()` 24B, `RadarReferee::update()` 16B, and the `RadioLink` USB callback lambda 32B.
