# Task Plan: Gimbal Vision And PC Packet Flow

## Goal
Make the current gimbal vision/control and PC packet flow easier to understand, debug, and extend while preserving the existing project framework and user work.

## 2026-05-24 Prefer Stable Radio Coordinates

### Goal
Use decoded radio positions as the primary enemy-coordinate source when radio position data is stable, and use radio positions to fill radar-coordinate gaps when radar sees only part of the robot set.

### Scope
- Add pure map-fusion helpers and focused tests.
- Update radar map forwarding to prefer stable radio positions.
- Keep friendly coordinates radar-sourced because radio packets only carry opponent positions.
- Preserve unrelated user changes.

### Phases
- [complete] Phase 1: Add RED coverage for stable radio preference and radar-gap fallback.
- [complete] Phase 2: Implement radio/radar position fusion helpers.
- [complete] Phase 3: Wire stable radio preference into referee map forwarding.
- [complete] Phase 4: Build/static verification and record remaining test gaps.

## 2026-05-24 Remove Inspect Mode And Pause Vision Data Exchange

### Goal
Remove the gimbal inspect mode and temporarily disable vision TX/RX debug/data exchange while keeping packet types available for later restoration.

### Scope
- Remove `INSPECT` state registration, transitions, control implementation, helpers, and tests.
- Temporarily comment out `visionTx`/`visionRx` debug globals and the places that write those snapshots.
- Pause USB vision RX callback queuing and vision TX USB send path without deleting packet definitions.
- Preserve unrelated user changes.

### Phases
- [complete] Phase 1: Add/verify a failing guard for the requested removals.
- [complete] Phase 2: Remove inspect mode code and obsolete tests.
- [complete] Phase 3: Comment/pause vision TX/RX exchange.
- [complete] Phase 4: Build/static verification and summarize edge cases.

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

# Task Plan: Referee USB And Cross-Task Safety Fixes

## Goal
Fix the remaining referee/USB integration risks so upper-computer USB traffic, referee UART routing, and AppTask/CmdTask/UsbTask data sharing do not corrupt packets or block motor/control scheduling.

## Scope
- Make USB TX own packet buffers until CDC transmit completion.
- Make `Usb::send()` enqueue-only and nonblocking from AppTask callers.
- Accept USB HS OUT packets up to 512 bytes and remove duplicate task-side receive re-arm.
- Snapshot `RadioLink` data across UsbTask/AppTask boundaries.
- Snapshot `Referee::Receiver` data across CmdTask/AppTask boundaries.
- Re-run embedded build and targeted scans after edits.

## Phases
- [complete] Phase 1: Fix USB TX/RX ownership, nonblocking send, and CDC completion handoff.
- [complete] Phase 2: Add RadioLink snapshots and use them in RadarReferee forwarding.
- [complete] Phase 3: Add Referee receiver snapshots and replace direct RadarReferee reads.
- [complete] Phase 4: Build and static-scan verification.

## Decisions
- Hardware/FreeRTOS concurrency bugs are not practical to reproduce as host unit tests in this workspace; use code-path evidence, syntax/build checks, and targeted symbol scans as verification.
- Keep edits in small batches because this pass touches more than three files.
- Preserve current active STM32H723 behavior first, while keeping the common USB layer compatible with FS callbacks.

# Task Plan: Continued Task Interaction Bug Review

## Goal
Continue auditing and fixing bugs that can make motor control, USB/referee serial forwarding, CAN, or UART DMA tasks interfere with one another.

## Scope
- Re-check AppTask/CmdTask/CommTask scheduling for blocking calls and unsafe shared state.
- Re-check USB/USART/CAN DMA buffer ownership and re-arm behavior.
- Re-check motor-control code paths for long waits or cross-task writes.
- Fix clear bugs in small batches and verify with embedded build plus targeted scans.

## Phases
- [complete] Phase 1: Read scheduling and communication hot paths.
- [complete] Phase 2: Fix confirmed bugs.
- [complete] Phase 3: Run build, diff check, and targeted risk scans.

## Decisions
- Treat hardware-only race/timing issues as static reproductions: prove the bad interleaving from code, then verify the fix by build and symbol scans.
- Keep this pass focused on task interaction bugs, not protocol feature additions.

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

# Task Plan: Upper Computer To Referee Serial Path Audit

## Goal
Check whether the path from upper-computer USB receive through `RadarReferee` to referee-system UART transmit is connected, and whether the generated referee frames match the 2026 protocol constraints for robot interaction data and radar map data.

## Scope
- Read the local 2026 RoboMaster communication protocol PDF for the relevant `0x0301`, `0x0305`, frame length, frequency, and bandwidth constraints.
- Trace upper-computer receive code for radar/radio packets.
- Trace `RadarReferee` scheduling and `Referee::Transmitter::sendData()` UART output.
- Compare packed data sizes, `sender_id`/`receiver_id`, `data_cmd_id`, `cmd_id`, and rate limiting against the protocol.
- Run available static/build/test verification. Do not edit production code unless the user confirms a fix plan.

## Phases
- [complete] Phase 1: Extract protocol constraints and inspect relevant source path.
- [complete] Phase 2: Compare implementation against protocol and document findings.
- [complete] Phase 3: Run verification commands and report remaining hardware-test gaps.

## Decisions
- Treat this turn as an audit/check first, not an implementation pass.
- Use the existing project planning files for traceability and preserve unrelated user changes.
- Do not change production code until the user confirms which risk items should be fixed first.

## Errors Encountered
| Error | Attempt | Resolution |
|---|---|---|
| PowerShell rejected Unix heredoc syntax | Tried `python - <<'PY'` for a quick PDF dependency check | Re-ran the command using a PowerShell here-string |

# Task Plan: Full Radar Referee Completion

## Goal
Finish the radar/referee lower-computer communication path so the upper computer has the feedback, command compatibility, raw referee passthrough, and status visibility needed for competition integration.

## Scope
- Populate `0x5B` from referee-system receive data.
- Add lower-to-upper `0x5D` guarded config and `0x5E` status packets.
- Add upper-to-lower `0xC6` command extension packet.
- Validate and pass through complete official `0xA5` referee frames to UART10.
- Throttle duplicate cracked-key verification within 10 seconds.
- Preserve existing `0x5C`, `0xC5`, `0xD5`, `0x0305`, and `0x0301/0x0121` behavior.

## Phases
- [complete] Phase 1: Add failing-first checks for the missing packet and routing behavior.
- [complete] Phase 2: Implement packet definitions and pure helper mappings.
- [complete] Phase 3: Wire USB receive parsing, referee UART sending, and status accounting.
- [complete] Phase 4: Run verification and document remaining hardware-test limits.

## Decisions
- Keep official `0xA5` passthrough byte-for-byte after validation; do not rewrite upper-provided `seq` or CRC.
- Use `0x5D valid_mask` rather than suppressing the whole packet, so startup defaults cannot be mistaken for valid referee data.
- Keep a single latest raw official frame slot instead of a larger queue in this firmware pass; status counters report rate-limit/write failures.

# Task Plan: Project-Wide Stack Overflow Audit

## Goal
Find and fix remaining realistic FreeRTOS task-stack and ISR-stack overflow risks across the firmware, especially the USB-connected startup path that currently trips `vApplicationStackOverflowHook()`.

## Scope
- Enumerate static task stack sizes and dynamically created task stack sizes.
- Find large local objects in task functions, callbacks, and ISR-adjacent paths.
- Prioritize confirmed high-risk paths over blanket stack inflation.
- Keep fixes in small batches and preserve unrelated user changes.

## Phases
- [complete] Phase 1: Scan task stack definitions and large local stack objects.
- [complete] Phase 2: Propose a small-batch fix plan before production edits.
- [complete] Phase 3: Implement confirmed stack-risk fixes after user approval.
- [complete] Phase 4: Build and run targeted static probes/scans.

## Decisions
- Runtime reproduction on hardware is not available from this shell; use code evidence, compile-time probes, and embedded build verification.
- Treat `Task<N>` stack sizes as FreeRTOS words, so 256 words is about 1KB on Cortex-M.
- Do not edit production code until the fix batch is confirmed, because this audit may touch more than three files.
