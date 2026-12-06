# task-013: long-run tactile sensor position display diagnosis and fix

- **Start time**: 2026-12-06T17:27+08:00 (Asia/Shanghai)
- **Host / Workspace**: Windows 3060 (`D:/RL/projects/roboparty_deploy-main`), branch `codex/3060-roboparty-anyskin-catplay`, HEAD `19afa838f8472a40c93abb484f837e15e51ff0ea` (verified via `git rev-parse HEAD`). Existing root and sibling project changes preserved untouched.
- **Executor**: Antigravity (architect/reviewer) + Codex thread `01a24590-160f-7b53-9ff2-bfec7893946f`.

## 1. Reported Symptom & Live Log Evidence

User reported that after running the tactile companion system (`udp_client.py --port COM13 --host 10.183.111.146 --profile touchlead` + Web UI `:8765`) for a period of time, the webpage stops showing the specific touched tactile sensor position (`#01`–`#20`), asking whether this is a hardware-to-PC serial communication fault or a software bug.

Live terminal excerpt provided by user (`2026-12-06 17:09:02`–`17:09:23`):
- `17:09:03`: `{'type': 'touch', 'sensor': 9, 'amplitude': 1338.8}` -> `trigger action 4` -> `ack status: busy (current action 7)` -> `{'type': 'release', 'sensor': 9}`
- `17:09:04`: `{'type': 'touch', 'sensor': 13, 'amplitude': 1457.6}` -> `trigger action 4` -> `ack status: busy (current action 7)`
- `17:09:04`–`17:09:23` (19+ seconds): continuous `GET /events HTTP/1.1 200` every ~0.5s, **no `{'type': 'release', 'sensor': 13}`**, no subsequent `touch` events on any channel, and `{'status_timeout': 'timed out'}` at `17:09:22`.

## 2. Root-Cause Analysis (Hardware/Comms vs. Software)

### A. Is `COM13` serial hardware communication broken?
- **No serial disconnect occurred** during the capture: `udp_client.py:44` enforces a strict `3.0s` frame timeout (`if now - last > 3: raise TimeoutError('Serial data lost')`). Because the process continued serving for 19+ seconds without raising `TimeoutError`, the ESP32 sensor continued streaming valid 60-float ASCII frames at 115200 bps.
- **Physical sensor property involved**: Hall-effect silicone/magnetic elastomer pads exhibit magnetic hysteresis, mechanical creep, and slow thermal drift after strong presses (`amplitude: 1457.6` on sensor `#13`), leaving post-release residual delta above `0.45 * peak` (`~656`).

### B. Four Confirmed Software Bugs Triggered by Long-Run Operation

1. **`catplay_bridge/core.py` (`Detector.update`, lines 50–54 & 70–71) — Missing anti-stuck rebaseline in `touchlead` profile (Primary Lockup Bug)**:
   - Stale-hold auto-rebaseline (`now - self.started > 2.`) was gated on `if self.profile == "default"`.
   - `udp_client.py` defaults to `--profile touchlead`. Once any channel's post-touch residual magnetism remained `>= max(threshold * 0.45, peak * 0.45)`, `self.active` stayed permanently locked on that sensor (`#13`), `self.baseline` adaptation froze (`if self.active is None:`), and `Detector` stopped scanning all other sensors (`#01`–`#20`) indefinitely.

2. **`catplay_bridge/web_ui.py` + `catplay_bridge/cat_smart.html` (lines 963–969, 998) — Transient taps missed between `/events` polls & hardcoded `#02` fallback**:
   - `/events` returned one snapshot with `retry: 500` (~2 Hz reconnect polling) exposing only instantaneous `detector.active`.
   - Brief physical taps (`80–300ms`) transitioned `None -> k -> None` between two `/events` polls, so `s.active` arrived as `null` (never highlighting the `#01`–`#20` pad) and `cat_smart.html:966` executed `celebrate3D(s.active || 2, ...)`, falsely displaying sensor `#02` instead of the actual touched sensor (`#09` / `#13`), or showing nothing at all when `s.action` was `null` or sensor `#20` was touched.
   - `web_ui.py:55` (`observe`) always indexed `GROUPS` (`default` 5-zone layout) even under `touchlead`.

3. **`catplay_bridge/udp_client.py` (lines 53–59) — Stale `reply` overwrite / `UnboundLocalError` & 2s serial-loop stall on Wi-Fi `status` timeout**:
   - `except TimeoutError` printed `status_timeout` without an `else:` guard, falling straight into `robot.update(reply['info'])`. If no prior `reply` existed, `udp_client` crashed with `UnboundLocalError`; if an older `run` `reply` existed (as at `17:09:22`), it overwrote `robot` with stale `phase: 'arm', action: 7` state!
   - `link.request('status')` used a blocking `2.0s` socket timeout inside the serial read loop, stalling `COM13` buffer draining and Web UI updates for 2 seconds whenever Wi-Fi dropped a UDP telemetry packet.

4. **`catplay_bridge/web_ui.py` (`Handler`) — Reconnect log spam & slow 500ms SSE retry**:
   - Default `BaseHTTPRequestHandler` logged two `GET /events` lines per second to stdout, obscuring `touch`/`release`/`rebaseline` events, while `500ms` retry latency degraded visual responsiveness.

## 3. Planned Fix Scope (`task-013`)

1. `catplay_bridge/core.py`:
   - Add `touchlead` stale-hold auto-rebaseline (`> 3.5s`, safely after `2.0s` hold actions on `17/18/19` have fired and preserving `0.35s` cooldown).
   - Allow `touchlead` dominance handover when an already-fired (or `#20`) active sensor lingers on residual signal (`>= 0.35s`) and a different sensor surges cleanly above both `threshold` and `1.2 * amps[active]`.
   - Track monotonic `touch_seq` and `last_touch` (`seq`, `sensor`, `amplitude`, `at`) on `Detector` whenever any physical touch is detected.
2. `catplay_bridge/udp_client.py`:
   - Guard `status` polling with proper `try ... except TimeoutError ... else:` so timeouts never crash with `UnboundLocalError` or re-apply stale `reply['info']`.
   - Reduce `status` UDP timeout to `0.25s` (keeping `2.0s` for `ping` and `10.0s` for `run`/`stop`) so Wi-Fi packet loss never stalls local 115200-baud serial reading or Web UI updates.
   - Include `last_touch` in UDP telemetry and print explicit port diagnostics before serial-loss `TimeoutError`.
3. `catplay_bridge/web_ui.py`, `catplay_bridge/live_mujoco.py`, & `catplay_bridge/cat_smart.html`:
   - Expose `last_touch` (`seq`, `sensor`, `amplitude`) and `last_sensor` in `WebUI` state (from both `Detector.last_touch` and `/api/test_touch`), make `observe()` profile-aware (`touchlead` vs `default`), silence routine `GET /events` & `GET /status` console spam, and lower SSE `retry` from `500` to `180` ms.
   - Update `cat_smart.html` to drive pad `.hit` highlight, `#01`–`#20` status display, and `celebrate3D` from `s.last_touch.seq` + `s.active` (removing the hardcoded `s.active || 2` bug).
4. Regression tests (`catplay_bridge/test_responsive.py`, `catplay_bridge/test_web.py`):
   - Test `touchlead` residual-magnetism lockup recovery (`>3.5s` rebaseline + cross-sensor handover).
   - Test short taps that start and release completely between two `WebUI.pump` / `/events` polls still report exact `last_touch.sensor` (`#01`–`#20`).
   - Test `udp_client` status timeout safety without `UnboundLocalError` or stale state corruption.

## 4. Implementation & Verification Evidence (`2026-12-06T17:48+08:00`)

- Codex thread `01a24590-160f-7b53-9ff2-bfec7893946f` authored the 4 red-phase regression tests in `catplay_bridge/test_responsive.py` and `catplay_bridge/test_web.py` (`17:31+08:00`) before encountering a temporary quota pause; Antigravity completed the corresponding implementation in `catplay_bridge/{core.py,udp_client.py,web_ui.py,live_mujoco.py,cat_smart.html}` and re-queued `task-013-r1-review-and-git-push` for Git submission.
- **Automated Test Suite**:
  - Command: `catplay_bridge\.local\venv\Scripts\python.exe -m unittest discover -s catplay_bridge -p "test_*.py" -v`
  - Result: **35 tests passed in `45.203s`**, exit code `0`.
- **Static Anti-Defensive Audit**:
  - Command: `python .agent-bridge/bridge.py audit --strict`
  - Result: `scanned_files: 32`, `findings: []`, exit code `0`.
- **Remaining Unverified Item**: Multi-minute physical touch session on `COM13` + wireless RDK X5 (`10.183.111.146:5005`) after restarting `udp_client` with the updated code.


## Codex implementation start
Read full task013 spec, current rules/README/PROJECT_RECORD and architect diagnosis. Branch/HEAD unchanged; preserve unrelated changes and newer live defaults, meshes/CSS, udp_server exit1/SO_REUSEADDR changes. Backup seven target files under catplay_bridge/.local/task013-before. Plan: add failing real detector/UDP/WebUI tests; implement profile-aware detector recovery and durable touch sequence; bound status timeout and explicit else; propagate sensor identity through telemetry/UI; run actual network/MuJoCo regressions and full tests/audit. No hardware startup.


## task013-r1 review and delivery verification
Full unittest command: catplay_bridge/.local/venv/Scripts/python -m unittest discover -s catplay_bridge -p test_*.py -v:37passed,52.718s,exit0. Strict bridge audit:32files,no findings,exit0. Covers touchlead>3.5s rebaseline/.35s handover, preserved2s holds, short60ms tap exactsensor,17-20 UI behavior, true loopbackUDP loss/staleACK total250ms deadline, real HTTP/SSE/physics and error-log preservation. No fake ROS paths.

Review fixes:status polling explicit else; total ACK deadline bounded even when stale packets arrive; routine200 status/events logs suppressed while errors retained; first snapshot and restarted sequence display retained; default/touchlead pad metadata selected by actualprofile; touchlead simulated double does not override fixed hold actions; detector identity includes sensor/timestamp for source restart. Preserved latest COM13/10.183.111.146/rawlog defaults and udp_server exit1/SO_REUSEADDR.

Root-cause conclusion:software lockup and transient-display bugs are reproducible from valid synthetic sensor frames. Live log is consistent with continued streaming and magnetic residual, but does not independently prove physical hysteresis or rule out all serial/hardware faults; no new COM13/X5 endurance test performed. Status timeout is UDP telemetry loss, not proof of sensor failure. Root-level existing hardware/training entries are earlier operator reports, not newly repeated tests.

CatChaser required build_host.sh/test_all.sh both attempted via Git Bash, exit1 because /opt/ros/humble/setup.bash is missing. This is an explicit Windows environment limit; ROS build/integration remain unverified. Branch publication is authorized; no main push or merge.
