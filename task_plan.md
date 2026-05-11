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
| Full embedded build stopped in modified radar packet | `RadarPacketImpl.hpp` asserted `RadarTxPacket::LEN == 29`, but the local struct had grown to 30 bytes | Completed the existing `operatorRequest` addition by setting LEN to 30 and wiring compress/decompress/tests |

# Task Plan: Gimbal Fault Safety And Blackbox Logging

## Goal
Protect the gimbal from unsafe upper-computer motor commands and preserve useful fault context across power loss for yaw/pitch motor errors.

## Scope
- Reject unsafe or non-finite Vision RX yaw/pitch commands before they reach motor position control.
- Detect likely fault triggers: motor error-state changes, encoder errors, setzero/motorReset requests, invalid Vision RX values, Vision RX queue overflow, CAN TX failure, and FDCAN bus-off/protocol error hints where practical.
- Keep an in-RAM ring buffer of recent gimbal/control/motor snapshots.
- Persist a frozen fault window to a bounded internal Flash log area.
- Avoid dynamic allocation and unbounded logging growth.
- Preserve unrelated user changes, including the existing modified radar packet file.

## Phases
- [complete] Phase 1: Add failing-first tests/checks for safe Vision target command handling.
- [complete] Phase 2: Implement pure safety helpers and wire them into Standard control.
- [complete] Phase 3: Add RAM blackbox snapshot capture and broad fault trigger detection.
- [complete] Phase 4: Add bounded STM32H723 internal Flash persistence for frozen fault logs.
- [complete] Phase 5: Run available verification and document remaining hardware-test gaps.

## Decisions
- Use STM32H723 internal Flash last 128KB as the default persistent fault-log sector, with linker Flash length reduced from 1024K to 896K.
- Do not write Flash continuously; capture in RAM and persist only after a trigger plus short post-trigger window.
- Treat `yaw/pitch` from the upper computer as absolute degrees after zeroing, reject non-finite values before updating targets, and clamp finite values to software limits.
- Keep the first implementation readable and fixed-size rather than adding a filesystem or wear-leveling layer.

# Task Plan: Radar And Radio Referee Routing

## Goal
Route radar and radio data through the referee system according to `radar_data_routing_summary.md`, using radar coordinates as the authoritative coordinate source and reserving radio coordinate forwarding for later.

## Scope
- Forward radar coordinate packets as referee `0x0305` map robot data.
- Forward radar autonomous decisions as referee `0x0301` with `data_cmd_id = 0x0121` and `receiver_id = 0x8080`.
- Receive radio packets from the existing USB packet path.
- Broadcast non-coordinate radio info to allied robots through referee `0x0301`.
- Do not forward radio coordinate fields yet; preserve a clear helper boundary for adding that later.
- Keep referee UART on `huart10`, matching the existing STM32H723 config.

## Phases
- [complete] Phase 1: Add failing-first routing tests/probe.
- [complete] Phase 2: Implement pure radar/radio referee routing helpers.
- [complete] Phase 3: Add RadioLink USB packet integration.
- [complete] Phase 4: Wire Standard update scheduling to referee transmitter.
- [complete] Phase 5: Run available verification and document hardware-test gaps.

## Decisions
- Keep radar `0x0305` coordinates separate from robot interaction data.
- Use one `0x0301` radio-info packet per update and rotate receivers to respect the 30Hz interaction-data limit.
- Use red receiver IDs `1,2,3,4,5,6,7` and blue receiver IDs `101,102,103,104,105,106,107`.
- Keep radio position fields out of the relay payload for now, but clear the position-valid bit explicitly so receivers cannot treat the payload as coordinate-authoritative.
- Keep the module name and ownership as `RadarReferee`: radar/radio data routing is a referee-system bridge, not gimbal behavior.

## Errors Encountered
| Error | Attempt | Resolution |
|---|---|---|
| RED routing probe failed because `RefereeRouting.hpp` did not exist | Included expected route helper API before implementation | Added `RefereeRouting.hpp` with map, autonomous, receiver-list, and radio relay helpers |
| RED radio-link probe failed because `GIMBAL_ENABLE_RADIO_LINK`, `RadioLink`, and `Standard::radioLink` did not exist | Checked expected `Standard` ownership via ARM syntax-only compile | Added `RadioLink`, debug snapshots, and `Standard::radioLink` |
