# Task Plan: Gimbal Vision And PC Packet Flow

## Goal
Make the current gimbal vision/control and PC packet flow easier to understand, debug, and extend while preserving the existing project framework and user work.

## Scope
- Clarify packet direction and naming for camera vision and PC/radar communication.
- Improve vision packet validation and state visibility.
- Organize gimbal target resolution/control debug data.
- Add focused tests or static validation where practical for packet/control behavior.
- Avoid reverting unrelated existing changes.

## Phases
- [complete] Phase 1: Inspect current protocol, control flow, and build/test layout.
- [complete] Phase 2: Add focused tests or compile-time validation for packet behavior.
- [complete] Phase 3: Refactor packet/control code into clearer debug-friendly structure.
- [complete] Phase 4: Run available verification and document remaining edge cases.
- [complete] Cleanup pass: remove obsolete debug PID sync/read, vision comm stats, and speed-tuning globals requested by the user.
- [complete] Vision motor reset flag: add a Vision RX software reset request bit and wire it to yaw/pitch motor reset.

## Decisions
- Treat existing modified/untracked files as user work.
- Keep wire formats stable unless a compile or correctness issue requires a change.
- Prefer small framework-compatible classes and structs over introducing a new subsystem.
- For cleanup, keep manual angle override, state override, motor reset requests, and packet frame snapshots; remove only the requested debug variables and code that exists solely to service them.
- Treat the new Vision RX motor reset field as an edge-triggered request to avoid reboot loops if the upper computer keeps the bit high for multiple frames.

## Errors Encountered
| Error | Attempt | Resolution |
|---|---|---|
| PowerShell `Get-ChildItem -Filter` cannot accept multiple filters | Checked planning files with an array passed to `-Filter` | Switched to `Test-Path` per file |
| PowerShell did not accept `&&` | Tried to configure and build tests in one command | Split configure and build into separate commands |
| `PcTxPacket::Data_u` default constructor deleted | Embedded build instantiated `TxPacket<PcTxPacket>` and `RadarTxPacket` has non-trivial default initializers inside a union | Added explicit zero-byte default constructors to PC packet unions |
| Full `git diff --check` failed on unrelated file | Pre-existing `Src/Common/Extensions/Referee/RefereeProt.hpp` has trailing whitespace | Ran scoped checks for this task's files; they passed |
| `DEBUG` namespace collided with build macro | Added watch-friendly globals under `GIMBAL::DEBUG` | Renamed the namespace to `GIMBAL::DebugData` |
