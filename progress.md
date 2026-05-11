# Progress

## 2026-04-26
- Started task after user granted broad edit permission.
- Checked for planning files: none existed.
- Reviewed existing git status and saw multiple modified/untracked files unrelated or prior to this task; will preserve them.
- Created plan, findings, and progress files for this multi-step change.
- Inspected test layout: Catch2 host tests exist under `test/`.
- Decided to test pure packet/control helper behavior rather than embedded runtime objects.
- Completed Phase 1.
- Added failing-first Catch2 tests for PC packet helpers and a pure vision target resolver.
- First test command failed because this PowerShell version does not support `&&`; will rerun as separate commands.
- Host CMake tests could not configure because no host C++ compiler is on PATH.
- Verified RED with `arm-none-eabi-g++ -fsyntax-only`: failed because `VisionTargetResolver.hpp` and new packet APIs do not exist yet.
- Added `VisionTargetResolver.hpp` and safe PC packet helpers in `packet.hpp`.
- Re-ran the ARM syntax-only API check; it passed.
- Wired `Standard` through `VisionTargetResolver` and added a `visionTargetDebug()` accessor.
- Added `PcPacketImpl` and `PcLink` for the PC/radar packet node.
- Completed Phase 2 and started Phase 3.
- Reviewed diff and symbol search for the new packet/control flow.
- Confirmed new changes are separate from pre-existing modified files in the worktree.
- First embedded build failed on PC packet union default construction; patched `PcPacketImpl.hpp`.
- Re-ran embedded build with `cmake --build build`; it completed successfully and linked `PinyCore.elf`.
- Added failing-first check for split PC RX stream assembly, then implemented `PacketStreamAssembler`.
- Re-ran embedded build after stream assembly change; it completed successfully.
- Added receive timeout tracking to `RxPacket` and updated `Vision`/`PcLink` online checks.
- Re-ran embedded build after timeout tracking; it completed successfully.
- `clang-format` is not available on PATH.
- Full `git diff --check` reports trailing whitespace in pre-existing `Src/Common/Extensions/Referee/RefereeProt.hpp`; scoped diff checks for this task's tracked files passed, and new untracked files had no trailing whitespace matches.
- Final `cmake --build build` returned success with `ninja: no work to do`.
- Final status check still shows unrelated pre-existing modified/untracked files; this task's new files are visible under Gimbal/Vision and test/gimbal.

- Consolidation pass: moved PC/radar packet structs, stream assembler, vision target resolver, and debug snapshot declarations into VisionPacketImpl.hpp; removed the split helper headers.
- First consolidation build failed because `DEBUG` is a compiler macro; renamed watch globals to `GIMBAL::DebugData::*`.
- Re-ran ARM syntax-only interface check and full `cmake --build build`; both completed successfully.
- Folded `PcLink.hpp/.cpp` into `Vision.hpp/.cpp`, leaving the Vision folder with only `Vision.hpp`, `Vision.cpp`, and `VisionPacketImpl.hpp`.
- Integrated PC/radar RX assembly into the existing `Vision` USB callback so `GIMBAL::DebugData::radarRx` updates without requiring a separate `PcLink` instance.

## 2026-05-02
- Started user-confirmed cleanup of obsolete gimbal debug variables.
- Located requested globals in `VisionPacketImpl.hpp`, definitions and comm-stat updates in `Vision.cpp`, PID/speed debug consumers in `Standard.cpp`, and type assertions in `test/gimbal/test_gimbal_packet_flow.cpp`.
- Decided to keep manual angle override, state override, motor reset requests, and frame snapshots; remove requested comm stats, PID request/sync state, and speed-tuning globals.
- Removed requested debug globals and their Standard/Vision consumers.
- `rg` confirmed the requested symbols, PID debug helpers, and `VisionCommStats` symbols are no longer present under `Src` or `test`.
- `cmake --build build` completed successfully; DTCMRAM reported 114264 B and FLASH reported 260740 B after this cleanup.
- User asked to restore direct global PID edit targets. Added back `GIMBAL::DebugData::pitchPid` and `yawPid`, plus a small internal sync cache in `Standard.cpp` that writes changed fields to motor RAM via `writePIDToRam()`.
- Removed remaining unused visual frame debug structs/globals and `MTMotor::PidDebugSnapshot_s` readback chain.
- Verified RED for missing `pitchPid/yawPid` with an ARM syntax-only static assertion, then verified GREEN after implementation.
- `cmake --build build` completed successfully after the restore/cleanup pass; DTCMRAM reported 114344 B and FLASH reported 260940 B.
- Changed `VisionTxPacket` transmit frequency from 100 Hz to 500 Hz so embedded-to-vision feedback matches the 2 ms gimbal control cadence.

## 2026-05-10
- User requested a VisionRxPacket flag that lets the upper computer software-reset the gimbal motors when vision data appears stale while auto aim is running.
- Added failing-first checks for `VisionRxPacket::motorReset` and a rising-edge reset request helper. RED was verified with ARM `-fsyntax-only`, failing because `motorReset` and `consumeVisionMotorResetRequest` did not exist.
- Added `motorReset` as one bit split out of the existing Vision RX reserved bits, preserving the 16-byte frame length.
- Added `consumeVisionMotorResetRequest()` so reset requests trigger only on a fresh high flag and stale offline data is ignored.
- Wired `Standard::update()` to call existing `MTMotor::resetMotor()` for both yaw and pitch on a vision reset request, then refresh debug/feedback data and return for that cycle.
- Host Catch2 test execution is still blocked in this shell because the existing test build uses NMake and no host `g++`/`clang++` is on PATH. Used ARM syntax-only checks plus the embedded build instead.
- `cmake --build build` completed successfully after the motor reset flag change; DTCMRAM reported 114736 B and FLASH reported 269076 B.

## 2026-05-11
- Started gimbal yaw/pitch safety and blackbox logging task after user confirmed safety-first implementation.
- Re-read existing planning files and preserved the pre-existing modified `Src/App/RobotModules/Gimbal/PcLink/RadarPacketImpl.hpp`.
- Added a new plan section for safe Vision RX command handling, RAM blackbox capture, and bounded STM32H723 Flash persistence.
- Added failing-first gimbal safety tests for non-finite Vision RX target rejection and finite software-limit clamping.
- Verified RED with an ARM syntax-only probe: `GIMBAL::VISION_TARGET_REASON_NON_FINITE` and `GIMBAL::resolveVisionTargetCommand` do not exist yet.
- Added `resolveVisionTargetCommand()` in `VisionPacketImpl.hpp` and verified the syntax-only probe now compiles.
- Added fixed-size gimbal blackbox types and logger implementation for RAM ring capture plus STM32H723 Flash slot persistence.
- Added RX queue drop counting, CAN bus/error counters, and MAITA motor TX failure counters for fault snapshots.
- Wired `Standard` to reject non-finite Vision target commands, clamp finite out-of-limit commands, record setzero/reset events, and sample the fault logger.
- Reserved the STM32H723 last 128KB Flash sector for fault logs by reducing the active program Flash region to 896KB.
- First full embedded build was blocked before this task's gimbal sources by the pre-existing modified `RadarPacketImpl.hpp`: static assertions now compare `29 == 30`.
- Scoped verification: `GimbalFaultLogger.cpp` object builds cleanly, `Standard.cpp` syntax-only passes with `GIMBAL_ENABLE_RADAR_LINK=0`, and `Vision.cpp` syntax-only passes with `GIMBAL_ENABLE_RADAR_LINK=0`.
- Completed the local `RadarTxPacket::operatorRequest` change by updating the TX packet length to 30 bytes and wiring the field through compress/decompress/tests.
- Full embedded build then exposed DTCM overflow from the fault logger's fixed buffers. Moved the logger singleton to the existing AXI RAM `.ram_DMA*` region, preserving the 256-sample window.
- Updated the DMA SRAM allocator to begin after linker symbol `_ram_dma_end`, preventing dynamic DMA allocations from overlapping the new static logger block in AXI RAM.
- Broadened CAN error capture by enabling FDCAN RAM/protocol/error-warning/error-passive/bus-off notifications and adding classic CAN error callback accounting for non-FDCAN builds.
- `cmake --build build` completed successfully after these fixes. Memory use: DTCMRAM 114816 B / 128 KB, RAM 49312 B / 128 KB, FLASH 274468 B / 896 KB.
- `git diff --check` passed for the current diff. `ctest --test-dir build --output-on-failure` ran but no tests are registered in the embedded build tree.

## 2026-05-11 Radar And Radio Referee Routing
- User confirmed implementation after the proposed plan.
- Read `radar_data_routing_summary.md` with UTF-8 encoding and confirmed the routing rules: radar coordinates use `0x0305`, custom robot data uses `0x0301`, radar autonomous commands use `0x0301/0x0121`, and radio `0x0Axx` is receive-side data only.
- Confirmed `REFEREE_UART` is already `huart10` in `Src/Common/Soc/stm32h723/DefaultConf.hpp.in`.
- Found an existing partial radar referee forwarding path in `Standard.cpp`; plan is to extract/extend helper logic and reuse the existing `Referee::Transmitter::sendData()` path.
- Added failing-first route tests in `test/gimbal/test_gimbal_packet_flow.cpp` and verified RED with an ARM syntax-only probe failing on missing `RefereeRouting.hpp`.
- Added `RefereeRouting.hpp` with radar `0x0305` mapping, radar autonomous `0x0121` interaction packing, allied receiver lists, and radio non-coordinate relay packing.
- Verified the route probe passes after adding the helper.
- Added failing-first `Standard::radioLink` ownership check and verified RED with ARM syntax-only compile.
- Added `RadioLink` to parse `RadioJammingKeyRxPacket` and `RadioInfoWaveRxPacket` from USB while transmitting `RadioModeTxPacket`.
- Wired `Standard::update()` to send radar map data, radar/key autonomous decisions, radio mode config, and rotating radio info relay packets through the existing referee transmitter.
- Added a shared 10ms referee TX guard so radar map, radar autonomous, and radio relay packets cannot be queued back-to-back into the DMA-backed referee transmitter in the same update cycle.
- `cmake --build build` completed successfully. Memory use: DTCMRAM 115200 B / 128 KB, RAM 49312 B / 128 KB, FLASH 280308 B / 896 KB.
- `git diff --check` passed. `ctest --test-dir build --output-on-failure` ran but no tests are registered in the embedded build tree.
- Re-ran final verification after the referee TX guard. `git diff --check`, `arm-none-eabi-g++ @build/codex-standard-syntax.rsp`, `arm-none-eabi-g++ @build/codex-vision-syntax.rsp`, and `cmake --build build` all returned success. Final memory use: DTCMRAM 115208 B / 128 KB, RAM 49312 B / 128 KB, FLASH 280436 B / 896 KB. `ctest --test-dir build --output-on-failure` still reports no registered tests.
- User corrected the module boundary and naming: radar/radio referee forwarding should not live in the gimbal module, and the module should be named `RadarReferee`.
- Moved radar and radio packet definitions plus referee routing into `Src/App/RobotModules/RadarReferee`, moved the generic stream assembler to `Src/System/Comm/PacketStreamAssembler.hpp`, and left `Gimbal/PcLink` with only `Vision.*`.
- Added `RadarReferee` as a separately scheduled app module, with `APP_USE_RADAR_REFEREE` defaulting on when comm, gimbal, and referee are enabled.
- Removed `radarLink`, `radioLink`, and all referee forwarding code from `Standard`, so the gimbal module only handles motor/vision control.
- Clean rebuild completed successfully after the refactor. Memory use: DTCMRAM 115224 B / 128 KB, RAM 49312 B / 128 KB, FLASH 281644 B / 896 KB.
- Final refactor verification: `git diff --check`, `arm-none-eabi-g++ @build/codex-standard-syntax.rsp`, `arm-none-eabi-g++ @build/codex-vision-syntax.rsp`, and `cmake --build build` returned success. `ctest --test-dir build --output-on-failure` still reports no registered tests.
- User reported that the upper computer can receive `radarTx`, but embedded cannot receive `radarRx`. Added a failing-first syntax probe for `RADAR_REFEREE::DebugData::usbRxRaw`, then implemented `UsbRxRawDebug_s` to capture USB callback length/bytes, radar frame success/reject counts, and radio key/info success/reject counts.
- `RadarLink` now records the latest raw USB callback bytes before radar parsing; `RadarLink` and `RadioLink` record accepted full frames and parser rejects without changing protocol logic.
- Verification after USB raw debug instrumentation: the syntax probe passed, `git diff --check`, `arm-none-eabi-g++ @build/codex-standard-syntax.rsp`, `arm-none-eabi-g++ @build/codex-vision-syntax.rsp`, and `cmake --build build` returned success. Memory use: DTCMRAM 115560 B / 128 KB, RAM 49312 B / 128 KB, FLASH 282292 B / 896 KB. `ctest --test-dir build --output-on-failure` still reports no registered tests.
