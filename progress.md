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
