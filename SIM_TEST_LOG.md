# Simulation test log

## 2026-12-05 task-000-handshake
Handshake only. Request verify_cmd is empty. No ROS, simulation, motor or hardware tests executed; no runtime functionality claimed.
Actual verification: request and config read successfully; configured thread matches current chat. `python .agent-bridge/bridge.py audit` exited 0, scanned 3 files, findings []. This is static audit, not simulation validation.

## 2026-12-05 task-001-ros-setup
Documentation-only verification. bridge.py audit: exit 0, scanned_files 3, findings []. Reviewed command paths against local docs/scripts and remote CatChaser scripts; inspected guide headings/file size. Request verify_cmd empty. These checks do not validate hardware or ARM builds.
NOT RUN: X5 installation, colcon build, SDK patch application, simulation/mock execution, serial capture, network bridge, motors. AnySkin protocol and adapter remain to be supplied/implemented. Source lookup errors (missing guessed filename, invalid Windows rg glob, unavailable web path) recorded in detailed project record.

## 2026-12-05 task-002-anyskin-rpo-catplay
Windows 3060; isolated Python 3.11 venv; numpy 2.4.6, PyYAML 6.0.4, MuJoCo 4.1.0, pyserial 3.5 installed successfully.
Command: catplay_bridge/.local/venv/Scripts/python -m unittest discover -s catplay_bridge -p 'test_*.py' -v
Result: exit 0, 10 tests passed, 0.017s. Covers all 20 mappings, exact 3/5-second edges, >5 cancellation, single release event, repress/coupled sensors, malformed/nonfinite serial, clock errors, bounded JSON/EOF/replay rejection, real TCP loopback ACK.
Command: catplay_bridge/.local/venv/Scripts/python -m catplay_bridge.simulate --actions-dir catplay_bridge/.local/actions --model catplay_bridge/.local/rpo_description/mjcf/rpo.xml --output catplay_bridge/simulation_report.json
Result: exit 0. Real MuJoCo fixed-base RPO torque stepping with gravity; all 8 actions passed finite-state, movement, command limits, <=0.5rad/s slew, return-to-start, tracking <0.2rad and no numeric warnings. Commands per action 2..9: 957,880,657,536,877,2470,933,864. Maximum error 0.02917773944373403rad. Complete per-action metrics in simulation_report.json.
Original runner pure trajectory functions loaded without importing/replacing ROS/fcntl. Fixed timestep reconstruction omits static waits; does NOT execute ROS main loop. Full model base fixed at height to represent support, not free-standing balance. Random grid samples vary between runs.
Command: python .agent-bridge/bridge.py audit --strict
Result: exit 0, 12 source files, no findings (before final docs).
Not verified: real COM4 readings, sensor threshold calibration, LAN/Wi-Fi deployment, X5 ROS server/SDK, live feedback, motor or collision safety, balance. No hardware/motor control was run. Synthetic serial vectors test detection; physical dynamics use real model/assets, no mock ROS system path claimed.

## task-003 (2026-12-05)
Unittest discover: exit 0, 10 passed. bridge.py audit --strict: exit 0, no findings. ZIP testzip and all-member hashes passed. Detector/actions unchanged; MuJoCo not rerun, task-002 results remain historical only. No network deployment or EXE/hardware execution. Source sync blocked pending matching serial_bridge.py/hall_to_robot.py.

## task-004 / task-005 verification (2026-12-05 Asia/Shanghai)
- unittest discover -s catplay_bridge -p test_*.py -v: final 15 tests PASS, exit 0. Both profiles, all default sensor mapping, double-window edges/other region, actual loopback TCP/UDP, duplicate cmd_id, busy process and child exit 7. Child fixtures test orchestration only, not ROS.
- python -m catplay_bridge.simulate --actions-dir catplay_bridge/.local/actions --model catplay_bridge/.local/rpo_description/mjcf/rpo.xml --output catplay_bridge/simulation_report.json: completed real mj_step for all 8 actions under both detector profiles. Final default uses double press. Maximum tracking error 0.029298823592397882 rad, below 0.2; no physics warnings. Historical task004 before double change also passed eight actions, max 0.029302 rad. Final report includes both profiles and runner hash.
- bridge.py audit --strict: first exit 1 (idle socket timeout continue), final exit 0, 16 files no findings after select change.
- Source ZIP CRC and all original action-file byte comparisons passed. No ROS, hardware, browser UI or real serial validation; Linux process-group SIGINT/timeout path code-reviewed but untested on this Windows host. Fixed-base MuJoCo does not validate balance or collisions. The shell session including simulation and initial audit returned 1 due solely to audit; simulation completed and wrote the final report.

## task-006 verification
Commands: venv python -m unittest discover -s catplay_bridge -p test_*.py -v; venv python -m catplay_bridge.live_mujoco --headless-stream-test --output catplay_bridge/live_stream_report.json; python .agent-bridge/bridge.py audit --strict. All exit 0: 16 tests, actual synthetic-fragment stream into parse_frame/Detector/runner trajectory/real mj_step; action2 and a random double action completed; one busy trigger rejected; 4000 frames. Report records physical motion, return error and explicit malformed frame/scheduling/clock/serial-loss failures. No mocks of physics or ROS. GUI and COM4 untested, fixed-base only; no balance/real-time hardware claim. Numerical stream integration covers ~81 simulated seconds including serial-timeout check.

## task-007 UDP verification
venv python -m unittest catplay_bridge.test_live_udp -v: exit 0. Actual UDP sockets feed shared Dispatcher and real LiveLoop/mj_step; run2 moves joints, duplicate run leaves one start, busy run rejected, stop replies stopping and returns to default (<0.05rad), status idle, repeated stop dedup, malformed JSON replies error and propagates ValueError. No substitute action runner/physics. Full unittest discover -s catplay_bridge -p test_*.py -v: 17 tests pass, exit0, including serial 4000-frame real physics regression. bridge.py audit --strict: exit0/no findings. No WSL routing, GUI, COM4 or robot checks; UDP loopback performed on Windows only.

## task-008 verification (2026-12-06)
Commands: venv python -m unittest discover -s catplay_bridge -p test_*.py -v (19 pass, exit0); venv python -m catplay_bridge.simulate --actions-dir catplay_bridge/.local/actions --model catplay_bridge/.local/rpo_description/mjcf/rpo.xml --output catplay_bridge/simulation_report.json (8 actions pass, exit0); python .agent-bridge/bridge.py audit --strict (21 files, no findings, exit0).
Real UDP/mj_step regression: action7 moved for6 seconds then action3 preempted, transition1.98 seconds; first target equals prior commanded target, every delta<=0.01000001 rad/20ms, duplicate packet causes no second preemption, replacement finishes with return error<0.05rad. Physics guard continuously enforces finite state/no warnings/tracking<0.2rad. Detector test uses220 amplitude light tap, >2s residual hold resets active, subsequent240 increment triggers normally. Full action simulation max tracking error0.029238857304812238rad. Existing headless stream/busy test explicitly opts out of preemption; touchlead regressions preserved. No mocks of physics/ROS. Real sensor sensitivity and Linux process-group interruption not verified; source changes are not a hardware safety claim.

## task009 validation
Full unittest20 pass exit0; test_web HTTP/SSE/config/touch/status integration uses real LiveLoop/Detector/mj_step, pass. Audit strict23 files no findings exit0. No browser rendering/WSL/COM4 test. Telemetry completeness not established. Task blocked receipt identifies remaining integration and visual verification.

## task010 verification
Full unittest discover -s catplay_bridge -p test_*.py:20 passed exit0 (14.756s). Final targeted unittest catplay_bridge.test_web passed exit0; bridge.py audit --strict exit0,23 files,no findings. test_web exercises real HTTP root/config/touch/status/SSE; real Detector frames produce zoneB; UDP loopback command produces zoneC, duplicate packet counts once; expected total3/A1B1C1D0E0; telemetry all20 amplitudes123, active13; preemptions2. Real mj_step completes replacement action and SSE asserts idle/actionNone/completed1. Existing physics/serial/network tests pass. No ROS mocks or import-only tests. Browser/real serial/crossWSL visually and physically unverified by explicit scope.


## task011 and synthetic crouch validation
Commands (project cwd): catplay_bridge/.local/venv/Scripts/python -m unittest discover -s catplay_bridge -p 'test_*.py':25 passed,11.771s,exit0. Includes real prior MuJoCo/UDP/HTTP integration plus5 pure choreography unit tests; callback recorders test state transitions, not ROS delivery. Final -m unittest catplay_bridge.test_choreographer:5 passed,exit0. python .agent-bridge/bridge.py audit --strict:26 files,no findings,exit0. ROS2/X5 process signals and motor release unverified.

Data command: venv python -m catplay_bridge.prepare_crouch --train-repo catplay_bridge/.local/roboparty_train --output catplay_bridge/.local/crouch_v1,exit0. Six complete CSV/NPZ pairs. IK stationary foot position coordinate residual<=3.752e-10m, orientation residual<=4.602e-13rad; max joint speed0.634851rad/s. These are numerical kinematic residuals, not real tracking precision. Independent reload used upstream load_motion and numpy allow_pickle=False, verified SHA256,23 joints,24 bodies,unit xyzw quaternions,CSV/NPZ equality,2/4/6cm depth and velocities:PASS6 pairs/2406frames,exit0. No mj_step/dynamic contact validation for crouch and no Isaac Lab training. Existing fixed-base arm tests do not establish free-base crouch balance.


## task012 validation
Local venv Python3.11/numpy2.4.6/scipy1.17.1/MuJoCo4.1.0. Initial tests failed for missing new modules; initial vertical-only generation failed at~8.5cm ankle-0.6rad (exit1), followed by missing-manifest validation failure(exit1). Preserved .local/crouch_v2_vertical_failed. Root-retreat redesign0.5*depth passes without relaxing limits. venv python -m catplay_bridge.prepare_crouch --train-repo catplay_bridge/.local/roboparty_train --output catplay_bridge/.local/crouch_v2:exit0. venv python -m catplay_bridge.crouch_validation --dataset catplay_bridge/.local/crouch_v2 --train-repo catplay_bridge/.local/roboparty_train --report catplay_bridge/.local/crouch_v2/validation_report.json:12clips pass,exit0.

Checks:actual official converter keys/shapes/fps/dtypes/names/xyzw/FK/velocities; URDF limits and2rad/s cap; standing/bottom-hold/stand-up; MuJoCo mj_forward all4812frames, both feet plane contact with0.1mm collision margin, foot level/slip, active self-penetration threshold0.1mm, mass-weighted subtreeCOM inside lowest1mm-sole support hull by>=5mm. Observed minimumCOM margin46.547mm, maxsole gap0.0002172mm, maxjoint speed0.987443rad/s. Not a dynamic rollout, torque/force check or trained-policy evaluation.

Full command venv python -m unittest discover -s catplay_bridge -p test_*.py:31pass39.894s exit0. Dataset cases include missingkey,NaN,badfps,duplicatenames,zeroquaternion,wrongvelocity/excessspeed,wrongshape,wrongquatorder,jointlimit,liftedfeet; supportoutside rejection; package corruption/traversal and real upstream AST config modification. python .agent-bridge/bridge.py audit --strict:32files/no findings exit0.

Package builder revalidated full dataset and checked ZIP CRC/all35members(includingchecksum)/34payloadhashes,exit0. Extracted real package standard-library verifier PASS34files,exit0. Actual configuration CLI against independent shared clones succeeded with original backup; repeated configuration expected exit1 and original configured hash unchanged. No IsaacLab/5080 runtime run; no ROS/hardware tests added or fabricated.

## 2026-12-06 task-013 verification (long-run tactile lockup & WebUI transient tap regressions)
- Command: `catplay_bridge\.local\venv\Scripts\python.exe -m unittest discover -s catplay_bridge -p "test_*.py" -v`
- Result: exit `0`, **35 tests passed** in `45.203s`. New regressions verified:
  1. `test_touchlead_stale_and_handover`: `touchlead` residual magnetism held `>3.5s` emits `rebaseline` and clears `active`; fired channel yields after `>=0.35s` when another sensor exceeds `max(threshold, 1.2 * amps[active])`, rebaselining only the stale channel's 3 axes.
  2. `test_touchlead_hold_and_twenty_handover`: sensors `17,18,19` resist premature handover before `2.0s` hold fires, then yield cleanly after firing; sensor `20` yields after `>=0.35s`.
  3. `test_real_udp_status_timeout_does_not_update_robot`: real loopback UDP server drops `status` after `ping`; `poll_status` times out in `0.25s` (`<0.8s`) without raising `UnboundLocalError` or mutating `robot` state.
  4. `test_transient_touch_and_hold_pads`: `60ms` tap (`t=0.10..0.16s`) completing before `WebUI.pump` still records `last_touch.sensor == 9`, `last_sensor == 9`, and `zones['C'] == 1` under `touchlead`; sensors `17..20` via `/api/test_touch` preserve `zones` keys `A..E`, run `[5,6,9]`, log `None` for `#20`, emit `retry: 180` on `/events`, and propagate remote `last_touch` via `SimulationRunner.ingest`.
- Command: `python .agent-bridge/bridge.py audit --strict`
- Result: exit `0`, `scanned_files: 32`, `findings: []`. Real physical re-verification on `COM13` over multi-minute play remains to be confirmed by user in foreground terminal.


## task013-r1 review and delivery verification
Full unittest command: catplay_bridge/.local/venv/Scripts/python -m unittest discover -s catplay_bridge -p test_*.py -v:37passed,52.718s,exit0. Strict bridge audit:32files,no findings,exit0. Covers touchlead>3.5s rebaseline/.35s handover, preserved2s holds, short60ms tap exactsensor,17-20 UI behavior, true loopbackUDP loss/staleACK total250ms deadline, real HTTP/SSE/physics and error-log preservation. No fake ROS paths.

Review fixes:status polling explicit else; total ACK deadline bounded even when stale packets arrive; routine200 status/events logs suppressed while errors retained; first snapshot and restarted sequence display retained; default/touchlead pad metadata selected by actualprofile; touchlead simulated double does not override fixed hold actions; detector identity includes sensor/timestamp for source restart. Preserved latest COM13/10.183.111.146/rawlog defaults and udp_server exit1/SO_REUSEADDR.

Root-cause conclusion:software lockup and transient-display bugs are reproducible from valid synthetic sensor frames. Live log is consistent with continued streaming and magnetic residual, but does not independently prove physical hysteresis or rule out all serial/hardware faults; no new COM13/X5 endurance test performed. Status timeout is UDP telemetry loss, not proof of sensor failure. Root-level existing hardware/training entries are earlier operator reports, not newly repeated tests.

CatChaser required build_host.sh/test_all.sh both attempted via Git Bash, exit1 because /opt/ros/humble/setup.bash is missing. This is an explicit Windows environment limit; ROS build/integration remain unverified. Branch publication is authorized; no main push or merge.

Real browser check: Playwright with installed headless Microsoft Edge loaded actual Three.js meshes/textures and SSE. Verified first snapshot of released #09 produced exact pad hit, then real #20 click produced exact toast/mood, no page errors. Screenshot .local/task013-browser.png. First harness sampled transient hit after heavy3Dload and failed; corrected harness records actual DOM class mutations from page startup, then passed. No product fallback or fabricated browser result.
