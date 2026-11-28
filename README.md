# AurixGUI — Measurement and Calibration Frontend

**ASPICE:** SWE.2 — software architecture/overview, GUI domain · realizes SYS2-COM-001 (groundstation, SYS1-008) → SWE1-GUI-005 (DFLASH tab A2L-driven), SYS1-015 → SYS2-GUI-001/SYS2-GUI-002 → SWE1-GUI-001..004/SWE1-GUI-012 (3D attitude view, yaw alignment) and SYS1-016 → SYS2-GUI-003 → SWE1-GUI-006/SWE1-GUI-007 (position panel beside it), SYS1-005/SYS1-012 → SYS2-ACT-001/SYS2-SAF-001 → SWE1-GUI-011 (Motors tab) · process: QuadSE/requirements/README.md

A C++/Qt6 desktop frontend for an AURIX TC399 ECU: watch measurements live,
calibrate parameters, read diagnostics, plot signals and record them as MF4 —
over **XCP on UDP**, described by the ECU's **A2L** file.

The tool is generic with respect to the ECU: channels, addresses, types and
conversions come from the A2L, not from a hard-wired list. A new measurement in
the firmware is nothing more than a new A2L entry here.

> **Firmware, XCP memory layout, A2L generation and protocol details are
> documented and maintained in the ECU repository:**
> **[crengineering/AurixTricore](https://github.com/crengineering/AurixTricore)**

![Attitude tab: 3D quadrocopter model over a ground grid following the board's live attitude, roll/pitch/yaw readout, and beside it the Position panel with north/east trail, altitude bar and anchoring readouts](docs/img/attitude-tab.png)

*Attitude tab with the board on the desk (fw 1.19.28). The 3D model follows
the firmware's quaternion, the readout is the plotted roll/pitch/yaw, and the
view is yaw-aligned to the desk (−6°, view-only — the firmware's yaw is
untouched). Beside it the Position panel: N/E trail, altitude bar and the two
anchoring readouts — vertical anchored by the barometer, horizontal held
because there is no GNSS fix indoors. The footer carries the core loads, the
link rate, the sensor lamps and the actuator state.*

---

## Features

| Tab | Contents |
|---|---|
| **UART** | Serial monitor (replaces PuTTY): pick a port, connect, follow the output |
| **Ethernet** | XCP connection to the ECU, A2L loading, connection status |
| **Live Data** | System overview, cyclically polled: software version, uptime, die temperatures (DTS/DTSC), supply rails (1.25 V / 3.3 V / 5 V), base measurements |
| **Sensors** | Sensor values grouped by device — IMU (ICM-42688-P), barometer (BMP581), magnetometer (MMC5983MA), GNSS (NEO-M9N). The tab is built at runtime from the loaded A2L |
| **Diagnostics** | Diagnostic bits as a table, one section per A2L diagnostic word (e.g. `diagStatus`, `NavDiag`) — a new word in the firmware appears as a new section, nothing hardcoded |
| **Calibration** | Read and write calibration values (RAM block) |
| **DFLASH** | Read, write and verify persistent parameters — every A2L CHARACTERISTIC inside the Xcp_Nvm block, built at runtime like the Calibration tab |
| **Plot & Log** | Freely configurable plots, channel selection, recording as **MF4**. When the A2L has the motor words, every recording also carries `CAL_motorSpMode`, `CAL_motorManualSp_M1..M4`, `CAL_motorSpMax` and `CAL_motorManual` as read back from the board, so a rig run holds the request next to the measured rpm |
| **Attitude** | 3D quadrocopter model (OpenGL) driven by the firmware's body-to-NED quaternion `AttQuat0..3`: ground grid, N/E/D triad, mouse orbit/zoom, a roll/pitch/yaw readout that always equals the plotted `AttRoll/AttPitch/AttYaw`. *Align yaw* takes the board's current heading as "toward the screen" so the model on screen turns like the board on the desk — a view-only rotation, the readout, XCP and MF4 stay untouched. A stale or disconnected pose is drawn desaturated, never as live. Under both sits the **flight-controller panel**: roll/pitch/yaw setpoints (Enter or Apply, *Level* = 0/0/hold, "hold current heading" writes -1), a Shadow/Drive switch (`CAL_ctrlMode`, Drive asks for confirmation), collective thrust (`CAL_ctrlThrustN`), setpoint vs actual per axis as numbers and as 10 s plots, controller request vs measured rpm per motor, `CtrlStatus` decoded and `CtrlTrips`. Entry is enabled only while ARMED; every value shown as "in force" is the firmware's read-back, and a drop back to shadow (trip or disarm) is reported with its reason. A **Height** group (fw 1.19.38+) next to the thrust box: a *Thrust by hand* / *Height hold* selector (`CAL_ctrlAltMode`). **Engage only in a steady hover** - climb rate within 0.25 m/s, level, typed thrust near hover: the button is enabled only while ARMED, in Drive, manual throttle off, `NavVerticalOk` = 1, no `CAL_ctrlThrustN` write pending, |`NavVelDown`| <= 0.25 m/s and typed thrust x tilt (cos roll x cos pitch from `AttRoll`/`AttPitch` in degrees, floored at 0.7) within hover +-18 % (`CAL_ctrlHoverN` read-back, 11.8 N assumed and said so if it is outside 8..16 N), all from samples younger than 200 ms; the GUI limits are tighter than the firmware's (20 %, 0.3 m/s) so it never allows what the firmware refuses, and while the button is disabled the panel shows which condition fails, with the numbers. **If the firmware refuses, nothing changes and the typed thrust stays in force**: the request is cancelled (the firmware clears `CAL_ctrlAltMode`, `CtrlStatus` value 32 for ~300 ms, seen in the per-sample path) and a "Height hold refused: ..." notice with the values at the click stays in the Height group until dismissed or replaced. What is in force is decided by `CtrlStatus` value 64 (engaged), never by the mode word: the typed-thrust entry is disabled only while engaged (it shows "hand value (not in force)" next to the real thrust, `CtrlThrustCmd`), and enabled otherwise. Setpoint relative to the engagement height (`CAL_ctrlAltSpM`, A2L limits, enabled while engaged, Enter/Set plus +0.1 / -0.1 m nudges that start from the read-back, a click during a pending write is ignored), read-outs for height error (`NavPosDown` - `CtrlAltSpDown`, positive = too low, dashed while not engaged), climb rate (`-NavVelDown`), `CtrlThrustCmd` next to the hover feed-forward (the value latched at engagement while engaged), the gains as read back, a 10 s height plot, and a warning line (not a trip) for `CtrlStatus` value 16 "height estimate invalid - thrust frozen". Switching back to hand thrust is two steps, not bumpless on its own: the GUI takes the mean of the per-sample `CtrlThrustCmd` over the last 200 ms (at least 5 samples, the newest younger than 200 ms on the PC clock and advancing on the board `NavTickMs`; the per-sample path, not the 10 Hz display copy), writes it (0.1 N) into `CAL_ctrlThrustN`, waits for the fresh read-back, re-writes if the mean moved by more than 0.5 N meanwhile (at most 3 rounds), and only then writes `CAL_ctrlAltMode` = 0. After three drifting rounds the abort message offers a *Switch anyway (current thrust)* button for 5 s (same two writes, no drift check; the value is the 200 ms mean taken at the click and it refuses without fresh samples; the offer is withdrawn when the data goes stale, value 64 goes away, ARMED/Drive is left, on Shadow or a trip, and kept when value 16 appears); any other failure leaves height hold in force and says so, while a disarm, trip or Shadow during the sequence ends it silently in favour of their own notices. With the stream stalled every "in force" statement of the group reads "unknown (data stale)" (the typed-thrust entry stays locked if the last known state was engaged). If value 64 disappears without an operator action, a disarm, a trip or a dropped Drive, the panel says "Height hold LOST - the typed thrust is in force now: X N"; an ordinary refusal only ever shows the refusal notice. Shadow from height hold says "Shadow: height hold cleared, motors get nothing". The Drive confirmation states the height mode that will be in force (always by hand after Shadow: the firmware clears `CAL_ctrlAltMode` and `CAL_ctrlAltSpM` itself). Against an A2L without the height names the group states what is missing and stays inert. All `Ctrl*` signals, `NavPosDown`/`NavVelDown`/`NavVerticalOk` (so the height error is reconstructible from any log) and `CAL_ctrl*` words go into the MF4 log Beside it a **Position** panel: top-down N/E trail (2/5/20 m window, age-faded) with velocity arrow and ground speed, altitude bar for `Up = -NavPosDown` with vertical rate, and two anchoring readouts — horizontal from `NavGnssTrusted`/`NavHorizontalOk`/`GnssNavOk` ("GNSS anchored" / "frozen — GNSS untrusted" / "no fix — position held", with a tagged fallback for older A2Ls), vertical from the barometer — plus a LOCK badge from `NavStationaryLocked` that explains a velocity pinned to zero |
| **Motors** | ARM (with confirmation), DISARM (kill button, no confirmation), STOP ALL, a manual-throttle switch and one slider per motor (0 = stop, then 48..2047 — DShot commands 1..47 are never written), optional "link all four". Per motor: the DShot value actually on the wire with the commanded value as a marker, the bidirectional-DShot rpm, and the two telemetry sources side by side (bidir DShot: eRPM, ok count · KISS: rpm, temperature, received/missed) with a telemetry-alive lamp. Sliders are live only while connected, ARMED and the firmware has read back `CAL_motorManual` = 1 (checked once per second); a stale link shows STALE, never OFF. A unit switch ("Throttle (DShot)" / "Speed (rpm)", `CAL_motorSpMode`) sets what the sliders mean: in speed mode they are mechanical rpm (range up to the largest rpm the firmware's table maps within the ceiling, with the commanded DShot value shown under each slider); the unit shown is always the firmware's read-back, the sliders stop on every switch, and an A2L without `CAL_motorSpMode` stays throttle-only. Under each slider an entry field with a **Set** button takes the exact value (rpm or DShot, applied by Set or Enter, never overwritten by the slider or a read-back). Everything is resolved by name from the A2L (`EscMotorState`, `EscM<n>*`, `CAL_motor*`) |

The MF4 recording is deliberately standard-conforming, so measurement files can
be evaluated without this tool — with asammdf, for instance.

## Compatibility with the firmware

The GUI is **A2L-driven**: new firmware signals normally appear without any
GUI change, because tabs and channels are built at runtime from the loaded
A2L. When a firmware feature nevertheless required GUI code edits, the
minimum GUI commit is recorded here — running an older GUI against newer
firmware silently hides those signals. Append a row whenever such a change
lands.

| Firmware feature | Needs GUI ≥ | Date |
|---|---|---|
| Sensor-fusion signals (`Xcp_Fusion` block, fw v1.19.x) | commit `1cf8112` | 2026-08-27 |
| 3D attitude view (`AttQuat0..3`/`AttRoll/Pitch/Yaw`/`AttState`, already in `Xcp_Fusion`) | this commit (Attitude tab, `attitudeview.*`/`attitudeglwidget.*`) | 2026-09-11 |
| Magnetometer calibration CHARACTERISTICs (`NvmMagOffX/Y/Z`, `NvmMagScaleX/Y/Z`, `NvmMagDeclination`, already in `Xcp_Nvm`) | this commit (DFLASH tab rebuilt from the A2L, `xcppanel.cpp`) | 2026-09-13 |
| Position/nav-fusion signals (`NavPosNorth/East/Down`, `NavVelNorth/East/Down`, `NavVerticalOk/HorizontalOk/OriginSet`, already in `Xcp_Fusion`; `GnssNavOk/NumSats/HAccuracy`, already in `Xcp_Data`) | commit `29d3351` (Position panel beside Attitude, `positionview.*`/`positionmath.*`) | 2026-09-14 |
| `NavHorizontalOk` becomes a non-latching "trusted and fresh" flag; `NavGnssTrusted`/`NavStationaryLocked` added (`Xcp_Fusion` 0xBD/0xBE, fw ≥ 1.19.26, SWE1-FW-011/-014) | this commit (three-way horizontal anchoring text + LOCK badge, `positionview.*`/`positionmath.*`; older A2Ls without the two new channels still work via the `[legacy]`-tagged two-way reading) | 2026-09-15 |
| Second diagnostics word `NavDiag` at the `Xcp_Fusion` tail (`0x700305FC`, `NavDiag_GnssUntrusted` bit 0, fw ≥ 1.19.30, SWE1-FW-011) | this commit (Diagnostics tab renders one section per A2L-derived diagnostic word instead of one hardcoded word, `diagmath.*`/`xcppanel.cpp`; an A2L with only the old `diagStatus` word still renders exactly as before) | 2026-09-15 |
| Motors tab: `CAL_motorCmd`/`CAL_motorManual`/`CAL_motorManualSp_M1..4` (`Xcp_Cal`) and the `Xcp_Esc` block (`EscMotorState`, `EscM<n>DshotCmd/BidirRpm/BidirErpm/BidirOk/Alive/…`), motor.c state machine with XCP-link failsafe | this commit (Motors tab, `motorview.*`/`motormath.h`; an A2L without them shows "not in this A2L" and stays inert) | 2026-10-17 |
| DShot throttle ceiling (`CAL_motorSpMax`, `Xcp_Cal` 0x50, fw PR #28) | commit `2027c6e` (Motors tab ceiling field, `motorview.*`; older GUI still works but cannot raise the ceiling above 1600 without the Calibration tab) | 2026-10-19 |
| Manual setpoint unit (`CAL_motorSpMode`, `Xcp_Cal` 0x52, fw 1.19.29): throttle or rpm sliders | branch `feat/motor-speed-mode` (Motors tab unit switch, entry field with Set, setpoint words in the MF4; `motorview.*`/`motormath.h`/`xcppanel.*`; older GUI still works, but against fw 1.19.29 (default SPEED) its slider values are read as rpm, i.e. far less thrust than shown) | 2026-10-31 |
| Notch tuning words (`NotchQ`, `NotchEnable`, `Xcp_FusionCal` 100 B, branch `feature/rpm_notch`) logged to MF4 | branch `feat/log-notch-cal` (see `git log`) | 2026-11-09 |
| Flight controller on the motor path (`CAL_ctrlMode`/`CAL_ctrlThrustN`/`CAL_ctrlTiltMaxDeg`/`CAL_ctrlRpmMin`/`CAL_ctrlOmKp/TauKp/TauKi_0..2`/`CAL_ctrlAttSp_0..2`, `Xcp_Cal` now 148 B; `Ctrl*` in `Xcp_Esc`, fw 1.19.32, branch `feature/controller-wiring`) | branch `feat/attitude-ctrl` (controller panel under the Attitude tab, `ctrlview.*`/`ctrlmath.h`; needs the chunked Calibration read of `feat/log-notch-cal`; an A2L without them shows "not in this A2L" and stays inert) | 2026-11-10 |
| Controller truth at DAQ rate (`CtrlMode`, `CtrlTripReason`, `CtrlStatus` bit 8 = flight core silent; `CAL_ctrlThrustN` only kept while ARMED; `Xcp_Esc` 256 B; fw 1.19.33) | branch `feat/attitude-ctrl` (mode label and drop detection from `CtrlMode`, trip banner from `CtrlTripReason`, thrust entry gated like the setpoints, `ctrlview.*`; against fw 1.19.32 the panel falls back to the 2 Hz `CAL_ctrlMode` read-back) | 2026-11-10 |
| Controller silence limit raised from 5 ms to 50 ms (`CtrlStatus` / `CtrlTripReason` bit 8, fw 1.19.35; run on the attitude rig 2026-11-11) | branch `feat/attitude-ctrl` (banner and status text say 50 ms, `ctrlmath.h`; no behaviour change, older firmware trips after 5 ms and the text is then wrong by that much) | 2026-11-17 |
| DAQ stream at 100 Hz instead of 10 Hz (`Task_XcpDaq` and the estimate publish at 10 ms, fw 1.19.36) | branch `feat/daq-100hz` (every sample goes into the MF4; labels, tables, plots and views are refreshed about every 80 ms as before; MF4 master time from `NavTickMs` (wrap-safe, PC receive time kept as channel `GuiRxTime`; falls back to PC time when `NavTickMs` is missing or frozen), lost/duplicated samples counted from the tick step and shown in the log status line, MF4 saved on a background thread, 1 MiB UDP receive buffer; against older firmware the 10 Hz stream works the same way) | 2026-11-28 |
| UART-link fault removed (diagnostic bit 11 is never set, `Diag_UartDisconnected` gone from the A2L, fw 1.19.37) | branch `feat/daq-100hz` (no code change needed: the diagnostics table is built from the A2L, so the row disappears; the UART heartbeat is still sent for older firmware) | 2026-11-28 |
| Height hold (`CAL_ctrlAltMode/AltSpM/AltKp/AltKd/AltKi`, `CAL_ctrlHoverN` 8..16 N; `CtrlThrustCmd`, `CtrlAltSpDown`; `CtrlStatus` values 16 / 32 (request refused) / 64 (engaged); request cancelled when refused, engages only in a steady hover; fw 1.19.38, branch `feature/altitude-hold`) | branch `feat/altitude-hold` (Height group in the controller panel, `ctrlview.*`/`ctrlmath.h`; engage gate hover +-18 % x tilt and |vertical speed| <= 0.25 m/s from the per-sample path (`XcpPanel` calls `CtrlView::noteSample` for every sample), engaged state from `CtrlStatus` value 64, refusal notice, two-step hand-over from the 200 ms mean with sample-age and 0.5 N drift checks and a "switch anyway" offer, typed thrust disabled while engaged; `NavPosDown`/`NavVelDown`/`NavVerticalOk` forced into the MF4; `ctrl_selfcheck`/`ctrl_view_selfcheck` extended incl. a source check of the per-sample wiring and a check against the real A2L when it is next to the repo; an A2L without the names leaves the group inert; NOT tried against the board) | 2026-11-28 |


![Motors tab: ARMED banner, manual-throttle switch, four motor columns with throttle slider, DShot value and rpm, bidirectional-DShot and KISS telemetry blocks underneath](docs/img/motor-tab.png)

*Motors tab during a bench run. ARMED with manual throttle; motor 2 is
commanded DShot 179 and turns at 1034 rpm by the bidirectional-DShot reply,
the ESC's KISS telemetry agrees at 1029 rpm. The raw KISS voltage/current/mAh
values sit in the labelled box at the bottom because they are not valid on
this ESC.*

![Sensors tab showing live IMU, barometer, magnetometer and GNSS values read from the ECU](docs/img/sensors-tab.png)

*Sensors tab — the groups are built at runtime from the loaded A2L.*

![Plot and Log tab with several live signal traces](docs/img/plot-tab.png)

*Plot & Log — freely configured plots over live XCP polling, recordable as MF4.*

The Attitude, Position and Motors views sit in front of a live board; their
logic is covered by the headless self-checks below.

---

## Requirements (Windows)

- Qt 6 (online installer), **MinGW** kit (brings the compiler and Ninja)
- CMake (included as a tool in the Qt installer)

## Build (MinGW, from the CLI)

Adjust the paths to your own Qt installation:

```bat
set QT=C:\Qt\6.11.1\mingw_64
set PATH=C:\Qt\Tools\mingw1310_64\bin;C:\Qt\Tools\Ninja;%PATH%

cmake -S . -B build -G Ninja -DCMAKE_PREFIX_PATH=%QT%
cmake --build build
```

Run:

```bat
build\SerialMonitor.exe
```

If Qt DLLs are missing at startup, once:

```bat
%QT%\bin\windeployqt.exe build\SerialMonitor.exe
```

The target is still named `SerialMonitor` from the first stage, when the tool was
nothing but a serial monitor. `build.bat` does the same from an MSYS2 UCRT64
toolchain and then builds and runs every self-check.

## Self-checks

The pure logic behind the views is split into header-only or widget-free units
and exercised by headless CTest targets (`EXCLUDE_FROM_ALL`, built on purpose):
`attitude_selfcheck` (handedness and NED mapping of the 3D view),
`position_selfcheck` (window scaling, sign flips, trail fade, anchoring truth
table), `diag_selfcheck` (A2L-derived diagnostic word grouping),
`motor_selfcheck` (slider ↔ DShot mapping — never 1..47 on the wire),
`motor_view_selfcheck` (the Motors tab on the offscreen platform with a
synthetic A2L and synthetic read-backs), `ctrl_selfcheck` (controller read-back
windows, status decode, write gates, yaw unwrap), `ctrl_view_selfcheck` (the
controller panel, offscreen, synthetic) and `xcp_queue_selfcheck` (the one
read-back window and reply parser behind the Motors-tab writes).

```bat
cmake --build build --target motor_selfcheck
build\motor_selfcheck.exe
```

---

## Layout

```
main.cpp            entry point, application configuration
mainwindow.*        frame window, tab structure, UART tab
titlebar.h          custom title bar (frameless window)
xcpclient.*         XCP-on-UDP client: connection, polling, reads and writes
xcppanel.*          the Ethernet, Live Data, Sensors, Diagnostics,
                    Calibration, DFLASH and Plot & Log tabs
a2lmodel.*          A2L parser: channels, addresses, types, conversions
plotwidget.*        plot rendering (own implementation, no third-party widget)
plotpane.*          plot management and channel selection
mf4writer.*         MF4 writer for measurement files
systemfooter.*      status bar
attitudeview.*      "Attitude" tab: A2L binding, DAQ feed, readout, stale state
attitudeglwidget.*  the 3D OpenGL view: model, room, camera, SLERP, NED mapping
positionview.*      "Position" panel beside Attitude: A2L binding, trail/
                    altitude widgets, anchoring readout, stale state
positionmath.*      pure window-scaling/sign-flip/anchoring-state logic
                    shared by positionview.cpp and position_selfcheck
motorview.*         "Motors" tab: ARM/DISARM, manual throttle, per-motor sliders,
                    live ESC readout (XCP writes go through XcpPanel)
motormath.h         pure slider<->DShot mapping / bar scaling, shared by
                    motorview.cpp and motor_selfcheck
motorproto.h        pure helpers behind the Motors-tab XCP writes: which A2L
                    words are motor words, the read-back window, reply parsing
ctrlview.*          flight-controller panel under the Attitude tab: setpoints,
                    Shadow/Drive, thrust, height hold, setpoint-vs-actual plots (XCP I/O
                    goes through XcpPanel)
ctrlmath.h          pure helpers: CAL_ctrl* read-back windows/parser, calibration
                    read chunks, CtrlStatus decode, write gates, yaw unwrap,
                    height-hold interlock / hand-over thrust / nudge target
diagmath.*          pure Diagnostics-tab word-grouping logic (one section
                    per A2L diagnostic word), shared by xcppanel.cpp and
                    diag_selfcheck
appicon.h           application icon
lampicon.h          per-tab status lamps
tools/              the self-check mains (one per target above) and mkicon
docs/img/           screenshots
```

---

## Known pitfalls

- The COM port is opened **exclusively**. PuTTY and this tool cannot hold the
  same port at the same time — close PuTTY first.
- With an MSVC kit instead of MinGW: compile the UTF-8 sources with `/utf-8`
  (`target_compile_options(... /utf-8)` in `CMakeLists.txt`), otherwise umlauts
  come out wrong.
- If the loaded A2L does not match the flashed firmware, the GUI shows wrong
  values without warning — the addresses are shifted. When in doubt, check the
  version reported by the ECU against the A2L.

---

## License

[MIT](LICENSE) © 2026 Chris Riedl. Every source file checked in here is original
work; no third-party code is vendored. The third-party notice that ships with a
built binary is [NOTICE.txt](NOTICE.txt).

The application links against **Qt 6** (Widgets, SerialPort, Network,
Concurrent, OpenGLWidgets), which is not part of this repository and is used under the
**LGPL-3.0**. Distributing this repository as source triggers no LGPL
obligation. Anyone distributing a **compiled binary** has to satisfy LGPL-3.0
themselves: link Qt dynamically (the default), ship the Qt DLLs unmodified
alongside the executable, and include Qt's LGPL-3.0 license text and copyright
notice so the recipient can replace the Qt libraries with their own build.

No Qt module under a GPL-only or commercial-only license is used — no Qt Charts,
no Qt Data Visualization. The plot rendering in `plotwidget.cpp` /
`plotpane.cpp` is original work.

Qt® is a registered trademark of The Qt Company Ltd.; AURIX™, TriCore™ and
Infineon® are trademarks of Infineon Technologies AG; XCP, A2L and MF4 are
standards of ASAM e.V. All are named descriptively and imply no affiliation with,
or endorsement by, those organisations.

## Disclaimer

Private engineering project, not a product. The tool writes over XCP directly
into the memory of a running ECU (calibration values, GPIO and PWM outputs) and
can therefore put attached hardware into an unintended state. Not functionally
safe, not certified. Use at your own risk — see the warranty and liability
disclaimer in [`LICENSE`](LICENSE).
