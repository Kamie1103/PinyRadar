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
