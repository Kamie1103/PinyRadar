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

## 2026-05-24 Stable Radio Coordinate Priority
- User confirmed the implementation口径: stable radio coordinates should take priority, while radio coordinates should fill missing radar robot coordinates; friendly coordinates remain radar-sourced.
- Started TDD pass with planned pure helper coverage before wiring the runtime forwarding path.
- Added tests in `test/gimbal/test_gimbal_packet_flow.cpp` for stable radio override and radar-gap fallback.
- RED was verified with an ARM syntax probe failing on missing `RADAR_REFEREE::applyRadioPositionFusion`.
- Implemented `applyRadioPositionFusion`, `radioInfoPositionStable`, and runtime consecutive-valid radio-position tracking. `forwardRadarMapToClientsViaReferee()` now uses radio positions as primary enemy coordinates once stable, fills radar gaps otherwise, and can send radio-only enemy coordinates when radar is offline but radio is stable.
- GREEN checks so far: ARM syntax probe passed after implementation, and `cmake --build build --target PinyCore` passed.
- Final verification: `cmake --build build --target PinyCore` passed, `ctest --test-dir build --output-on-failure` completed with no registered tests, and scoped `git diff --check` passed with LF/CRLF warnings only.

## 2026-05-24 Remove Inspect Mode And Pause Vision Data Exchange
- User confirmed the split plan after noting the change touches more than three files.
- Started TDD-style guard checks before production edits. Current scan shows inspect mode still present in `Gimbal.hpp`, `State.hpp`, `Standard.hpp/.cpp`, and tests; `visionTx/visionRx` snapshots still present in `VisionPacketImpl.hpp`, `Vision.cpp`, and tests.
- RED guard failed for the expected reason: active inspect mode code and active `visionTx/visionRx` debug snapshot code were still present.
- Removed `INSPECT` from the gimbal FSM, state transitions, Standard registration/control code, ET08A RC entry, and obsolete inspect tests. The former yaw clamp helper is now `clampAxisTarget`.
- Commented out `visionTx`/`visionRx` debug globals and snapshot writes. Vision construction now stops the inherited TX/RX registrations and no longer registers the USB RX callback; `transmit()` is a no-op that leaves the PC state offline.
- Verification: static removal guard passed before cleanup, `rg` found no active inspect-mode symbols, `cmake --build build --target PinyCore` passed, and `ctest --test-dir build --output-on-failure` reported no registered tests.
- Host Catch2 build could not be run because the existing `build-test` directory lacks `build.ninja` and no host C++ compiler (`g++`, `clang++`, or `cl`) is on PATH. A manual ARM syntax probe for the host test file is blocked by pre-existing test/header issues (`CHECK` macro collision and unrelated stale radar/gimbal assertions).

## 2026-05-15 Upper Computer To Referee Serial Path Audit
- User asked to check whether upper-computer receive through referee UART transmit is connected and whether the sent data matches the protocol/PDF plus interaction-data bandwidth constraints.
- Started a read-only audit plan; no production code changes yet.
- First dependency check command used Unix heredoc syntax in PowerShell and failed; reran with a PowerShell here-string.
- Extracted protocol constraints from the local PDF: `0x0301` has 6-byte interaction header and 112-byte content limit, `0x0121` is an 8-byte radar command struct, `0x0305` map data is 48 bytes at 5 Hz, and aggregate `0x0301` uplink frequency is 30 Hz.
- Traced the active build config and code path: `APP_USE_RADAR_REFEREE`, `APP_USE_COMM`, `BSP_USE_USB`, `BSP_USE_UART`, and `EXTENSION_REFEREE` are enabled; `RadarReferee` is constructed and scheduled by `AppManager`.
- Confirmed `Usb` stores callbacks in a vector and fans out received CDC bytes to all callbacks, so `RadarLink` and `RadioLink` receive paths do not overwrite each other.
- Found the current frames are structurally correct for `0x0305`, `0x0301/0x0121`, and radio-info relay sizes/rates, but local semantic guards are missing for radar_cmd monotonic +1 and stale key retransmission.
- Verification: `git diff --check` exited 0 with only LF-to-CRLF warnings; `cmake --build build` exited 0 with `ninja: no work to do`; `ctest --test-dir build --output-on-failure` exited 0 but reported no registered tests.
- `git status --short` still shows pre-existing modified files plus the untracked protocol PDF; only planning files were intentionally edited during this audit.

## 2026-05-15 Radar Protocol Gap Review
- User asked to continue checking code against the communication protocol for missing or incomplete functions.
- Re-read the local PDF command list and detailed pages for `0x020C`, `0x020E`, `0x0301/0x0121`, `0x0305`, and `0x0A01~0x0A06`.
- Traced `RadarPacketImpl`, `RadioPacketImpl`, `RadarReferee`, `Referee`, `TxPacket`, and upper/lower markdown interface documents.
- Found that current competition-critical internal paths are mostly wired, but several documented compatibility/feedback features remain unimplemented: populated `0x5B`, `0x5D`, `0xC6`, raw `0xA5` passthrough, upper-visible ACK/status, and duplicate cracked-key throttling.

## 2026-05-15 Full Radar Referee Completion
- User confirmed the full implementation scope: populate `0x5B`, add `0x5D`, add `0xC6`, support validated raw `0xA5` passthrough, expose upper-visible status/ACK, and throttle duplicate `password_cmd=2` keys.
- Entered implementation using TDD discipline; production changes will follow failing tests/static probes.
- Added RED coverage in `test/gimbal/test_gimbal_packet_flow.cpp` for `0x5D`, `0x5E`, `0xC6`, raw `0xA5`, referee-to-`0x5B` mapping, and 10-second duplicate key throttling.
- Verified RED with an ARM syntax probe failing on missing `RadarConfigTxPacket`, `RefereeStatusTxPacket`, `RadioCommandExtRxPacket`, `makeRadarConfigFromReferee`, `makeRadarFeedbackFromReferee`, `OpponentJammingKeyThrottle`, and `RefereeRawFrameStreamAssembler`.
- Implemented official raw-frame helpers in `Referee`, `0x5D/0x5E/0xC6` packet types, raw `0xA5` stream assembly, referee status accounting, `0x5B` population from referee data, and `password_cmd=2` duplicate throttling.
- Re-ran the ARM syntax probe and it passed.
- `cmake --build build` completed successfully after the full radar/referee completion changes. Memory use: DTCMRAM 108232 B / 128 KB, RAM 80032 B / 128 KB, FLASH 293956 B / 896 KB.
- `git diff --check` passed for the touched radar/referee/test files, with only LF-to-CRLF warnings.
- Final verification re-ran `cmake --build build` successfully with `ninja: no work to do`, re-ran the ARM syntax probe successfully, and `ctest --test-dir build --output-on-failure` returned success but reported no registered tests.

## 2026-05-17 Referee USB And Cross-Task Safety Fixes
- Started the user-requested full fix pass for remaining USB/referee concurrency issues.
- Added a task-plan section covering USB TX ownership, nonblocking send, 512-byte HS RX packets, RadioLink snapshots, Referee receiver snapshots, and verification.
- Root-cause evidence: `Usb::send()` previously passed caller-owned buffers directly to asynchronous CDC transmit and waited/retried in AppTask callers; `UsbTask` also re-armed H723 CDC RX after the H723 receive callback already did.
- Batch 1 changed the USB layer so `send()` copies to an internal TX queue and returns immediately; UsbTask now transmits from an owned persistent buffer and waits for CDC `TxState` to go idle before reuse.
- Batch 1 increased USB RX queue packet size from 64 to 512 bytes and kept task-side CDC receive re-arm only for `SOC_USB_FS`, avoiding duplicate H723 re-arm.
- Verification after Batch 1: `cmake --build build --target PinyCore` completed successfully.
- Batch 2 replaced RadarReferee's direct `RadioLink` internal-reference reads with critical-section snapshots for jamming key data, radio info-wave data, and raw referee frames.
- Batch 2 also protects `RadioLink` writes and consume helpers with the same short critical sections.
- Verification after Batch 2: `cmake --build build --target PinyCore` completed successfully, and a targeted search found no remaining `jammingKeyData()`, `infoWaveData()`, `rawRefereeFrame()`, or `rawRefereeFrameUpdateCount()` accessors.
- Batch 3 added `Referee::Receiver::snapshot()` and protects `refereeData_` plus `receivedInfoMask_` updates with critical sections.
- Batch 3 changed `RadarReferee::update()` to capture one referee snapshot and pass it through radio-mode, feedback/config, radar-map, autonomous-command, and radio-info forwarding.
- Batch 3 changed `RefereeHandler` to build its message from one snapshot and removed the public writable `getRefereeData()` accessor from `Receiver`.
- Verification after Batch 3: `cmake --build build --target PinyCore` completed successfully.
- Final verification: `cmake --build build --target PinyCore` completed successfully, `git diff --check` exited 0 with only LF/CRLF warnings, and `ctest --test-dir build --output-on-failure` exited 0 but reported no tests.
- Final targeted scan found no remaining direct `getRefereeData()`, old RadioLink reference accessors, USB TX mutex/timeout, 64-byte USB RX limit, or USB send-side delay in the touched referee/USB paths. H723 CDC RX re-arm remains in `CDC_Receive_HS`; the common task-side re-arm is guarded for `SOC_USB_FS` only.

## 2026-05-17 Continued Task Interaction Bug Review
- Started a continued review pass focused on AppTask/CmdTask/CommTask interactions, motor-control timing, and serial/CAN DMA paths.
- Found that `Standard::syncPidTargetToRam()` called `MTMotor::writePIDToRam()`, which waits up to 50ms for an ACK from inside AppTask when a debugger edits a PID field.
- Added `MTMotor::requestWritePIDToRam()` as a nonblocking CAN request and changed Standard PID sync to use it. The blocking `writePIDToRam()` remains available for explicit synchronous callers.
- Verification after nonblocking PID sync: `cmake --build build --target PinyCore` completed successfully.
- Found that CAN RX callbacks only pulled one frame per FIFO interrupt. Updated FDCAN and classic CAN callbacks to drain FIFO while data is pending, and made the MAITA CAN RX message-buffer callback yield correctly from ISR.
- Verification after CAN RX drain: `cmake --build build --target PinyCore` completed successfully.
- Found that UART error recovery only handled errors when `HAL_UART_GetError()` equaled exactly ORE or FE. Added bitmask handling for ORE/FE/NE/PE combinations and centralized RX DMA restart.
- Verification after UART recovery fix: `cmake --build build --target PinyCore` completed successfully.
- Updated USB FS CDC receive to re-arm in `CDC_Receive_FS()` just like H723 HS, and removed the task-side `USBD_CDC_ReceivePacket(&USB_DEVICE)` re-arm from UsbTask.
- Updated referee UART ISR debug timestamp/event wakeup to use `xTaskGetTickCountFromISR()` and `portYIELD_FROM_ISR()`.
- Final verification for this review pass: `cmake --build build --target PinyCore` completed successfully; `git diff --check` exited 0 with LF/CRLF warnings only; `ctest --test-dir build --output-on-failure` exited 0 but reported no registered tests.
- Final targeted scans found Standard now uses `requestWritePIDToRam()` rather than the blocking PID write, CAN callbacks drain RX FIFO, UsbTask no longer calls `USBD_CDC_ReceivePacket(&USB_DEVICE)`, and UART error recovery no longer uses exact-equality `HAL_UART_GetError()` checks.

## 2026-05-17 Project-Wide Stack Overflow Audit
- Started a project-wide FreeRTOS stack audit after the user reported `vApplicationStackOverflowHook()` when USB is connected during startup.
- Catchup confirmed the previous hypothesis: the current crash is probably task-stack overflow, not a buzzer driver lockup.
- Initial scans found static task stacks: AppManager 512, MotorManager 512, INS 384, Cmd 256, Usb 256, Buzzer 256, LEDs 128, and TestModule 256 words.
- Initial large-local-object scan found the most suspicious path in USB: `Usb::task()` and `Usb::parse()` both allocate `RxPacket_s` with a 512-byte buffer while `UsbTask` has only 256 words.
- Ran a project-wide ARM `-fstack-usage` probe into `tmp/stack_usage_probe_all`; 126 source files compiled and 3259 stack-usage entries were parsed.
- Confirmed the top actionable stack users are `RadarReferee::update()` 904B, `RefereeHandler::handle()` 904B, `Usb::parse()` 544B, `Usb::task()` 536B, `RadioLink` USB callback 376B, and `Receiver::readRefereeData()` 280B.
- User confirmed the stack-risk fix batch.
- Moved USB RX task/ISR packets from function locals into `Usb` members and raised `UsbTask` from 256 to 1024 words.
- Moved `RefereeHandler`'s full referee snapshot into handler members and moved `Receiver::readRefereeData()`'s current RX snapshot into a receiver member.
- Moved `RadarReferee::update()`'s referee snapshot and `RadioLink` USB callback scratch frames out of local stack frames; also reduced radar/radio referee forwarding scratch stack use.
- `cmake --build build --target PinyCore` completed successfully after the stack fixes. Memory use: DTCMRAM 118136 B / 128 KB, RAM 80032 B / 128 KB, FLASH 300440 B / 896 KB.
- Re-ran the full stack-usage probe into `tmp/stack_usage_probe_after`; 126 source files compiled with no failures. Key reductions: `Usb::task()` 536B -> 24B, `Usb::parse()` 544B -> 32B, `RefereeHandler::handle()` 904B -> 24B, `Receiver::readRefereeData()` 280B -> 24B, `RadarReferee::update()` 904B -> 16B, and the `RadioLink` USB callback lambda 376B -> 32B.
- Scoped `git diff --check` for the stack-fix files passed with LF/CRLF warnings only, and targeted scans found none of the old large local stack declarations in the fixed hot paths.

## 2026-05-17 C5 Jamming Key Fact Format Fix
- Root cause: upper computer now sends `0xC5 + 6-byte key + CRC16` as a 9-byte key fact packet, while firmware was still assembling `0xC5` as an 11-byte radar/password command-shaped packet. A 9-byte `C5 7A 42 30 6F 7A 4F AD 4D` frame could therefore never complete the `RadioJammingKeyRxPacket` assembler.
- Added packet tests for the documented `zB0ozO` and `ABC123` 9-byte vectors and for rejecting legacy command-shaped `0xC5` frames.
- RED check: an ARM compile-time probe `static_assert(RadioJammingKeyRxPacket::LEN == 9)` failed on the old implementation with `(11 == 9)`.
- Changed `RadioJammingKeyRxPacket` to length 9, removed wire-level `radarCmd/passwordCmd`, CRC-checks only packet id plus 6 key bytes, and decompresses valid key facts into the internal opponent-key verification command shape.
- Verification: the ARM compile-time length/API probes passed, scoped `git diff --check` passed with LF/CRLF warnings only, and `cmake --build build --target PinyCore` passed after deleting the half-written `build/PinyCore.elf`/map left by a failed link attempt. Host Catch2 tests could not be executed because no host C++ compiler was available in PATH.
