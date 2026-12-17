# Inverted Pendulum — Control, Simulation & Hardware Telemetry UI

[![Tests](https://github.com/ahmetselimko/Disiplinler-Aras-Proje/actions/workflows/test.yml/badge.svg)](https://github.com/ahmetselimko/Disiplinler-Aras-Proje/actions/workflows/test.yml)

![Interface: connect → home → swing-up → LQR balance → push](docs/media/demo.gif)

🎬 Full walkthrough video: [docs/media/demo.webm](docs/media/demo.webm) · 📖 Detailed guide (TR): [docs/kullanim_kilavuzu.md](docs/kullanim_kilavuzu.md)

Software, control-design, simulation, and real-time hardware telemetry suite for the **ENG401 Interdisciplinary Inverted Pendulum on a Cart** project (Mechatronics + Computer Engineering):

* **`pendulum_lab/`**: Self-contained Python modeling and control library (replaces MATLAB for design and verification). Nonlinear dynamics, analytical linearization, continuous/discrete LQR & LQI (integral cart-position tracking), energy-based swing-up with hysteresis switching, steady-state Kalman filter & derivative filtering, system identification, sensitivity analysis, controller comparison (LQR / LQI / Pole Placement / Cascaded PID), MATLAB compatibility, serial protocols, and CSV/TXT recording & replay.
* **`gui/` + `main.py`**: Real-time 60 FPS desktop interface (PyQt5 + PyQtGraph) with an English UI, customizable/extensible multi-axis plots (including dual-axis Velocity `θ̇ & ẋ` and custom X–Y plot builder), an in-app 4-tab Guide & 6-step Interactive Tour, smart ESP32 USB-UART port detection, and support for **both** the Mechatronics Real Rig (`SwingUp_LQR_Final_log.ino`) and the Reference JSON ESP32 firmware.
* **Virtual ESP32 (`MockDevice`)**: Built-in hardware-in-the-loop simulator so the entire UI can be operated end-to-end without physical hardware connected.
* **`firmware/esp32_pendulum/`**: Reference JSON/500 Hz ESP32 firmware matching the Python control loop (compiled continuously in GitHub Actions for ESP32-S3 and classic ESP32 across two Arduino-ESP32 core versions).
* **`matlab/`**: Mechatronics team MATLAB/Simulink reference files (`cart_pendulum_lqr.m`, `cart_pendulum_application.m`, `cart_pendulum_lqr_sim.slx`), cross-verified against `pendulum_lab`.
* **`docs/`**: Protocol specification, architecture notes, parameter tables, sensitivity & swing-up decision studies, controller comparisons, acceptance criteria, and system identification guides.

**Sign Conventions:** `θ = 0` is upright; `θ > 0` leans **LEFT** (CCW); `x > 0` moves the cart **RIGHT**. Both Python, MATLAB, and the Real Rig firmware share this convention.

---

## Quick Start

### Option 1: One-Click Launch (Windows)
Extract the package (or clone the repository) and double-click:
```bat
launch_app.bat
```
The launcher checks for Python 3.10+, installs any missing dependencies from `requirements.txt` automatically, and opens the GUI.

### Option 2: Command Line (Windows / Linux / macOS)
Requires **Python 3.10+** (tested on Python 3.12).
```bash
python -m pip install -r requirements.txt
python main.py
```
Optional CLI flags:
* `python main.py --params config/params_gercek_rig.json` — launch directly with the measured Real Rig parameters.
* `python main.py --demo` — auto-connect to Virtual ESP32, home, and start swing-up + LQR.

### First 60 Seconds (No Hardware Needed)
1. **★ Virtual ESP32 (simulation)** is pre-selected in the top bar → click **Connect**.
2. Click **HOME (Calibrate)** → the cart homes to the limit switch and returns to center.
3. Click **START** → the pendulum swings up from `180°` and switches to LQR balance inside `±15°`.
4. Test disturbance rejection with **Push** (configurable force, duration, and target: **pendulum** or **cart**). Press **Esc** anywhere for Emergency Stop.
5. Click **Plots ▾** above the plot stack to toggle any built-in graph (including **Velocity `θ̇ & ẋ`** and **Phase Portrait**) or click **＋ Add Custom Plot…** to build custom X–Y or dual-Y plots.
6. Click **● Start Recording** to capture a CSV log, then switch to **Recording Playback** to overlay the recording against an identical-initial-condition nonlinear simulation and compute RMSE.
7. Click **? Guide / Tour** in the top bar anytime for the 4-tab documentation dialog or the 6-step interactive walkthrough.

---

## Application Tabs

| Tab | Key Features |
|---|---|
| **Live Monitor** | 60 FPS scrolling plots (θ, x, dual-axis Velocity `θ̇ & ẋ`, u, Energy, Mode, Phase Portrait, MPU6050 Gyro + custom user plots), live cart-pendulum animation with physical rod length & CoM marker, trial summary, Emergency Stop (`Esc`), Real Rig single-key control bar, Virtual ESP32 Push/Pause/Reset, friction & open-loop step tests, CSV recording |
| **Model & LQR Design** | 1-click parameter profile loader (`Real Rig (Measured, Dec 2026)`, `+20 g`, `Bare rod`, `+50 g`, `Mechatronics Design`), physical & DC motor parameters (including pivot Coulomb friction `T_piv`, rod length `L_rod`, and `encoder_m_per_tick`), Q/R weights & optional **LQI** integral cart-position weight `q_i`, pole-zero map & controllability check, swing-up & LQR catch/release thresholds, sphere/cube geometry calculator, `gains.h` C header export |
| **Analysis & Simulation** | Full nonlinear simulation (custom initial state/velocities, 12-bit AS5600 & encoder quantization, Kalman / MPU6050 gyro fusion, loop delay, push disturbances, model mismatch) + animated playback; **MATLAB-compatible mode** (`cart_pendulum_application.m`); step response & root locus |
| **Recording Playback** | Opens GUI `.csv` recordings and **Real Rig 50 Hz `.csv`/`.txt` serial captures**; overlays recording vs. nonlinear simulation from the exact `START` state, reports RMSE(θ), RMSE(x), RMSE(u), and plays back at `0.25x`–`2x` with synchronized plot cursors |

---

## Connecting to the Physical Hardware

The top connection bar automatically detects USB-UART bridges (CP210x, CH340, FTDI), warns if an ESP32-S3 is plugged into its native USB/JTAG port instead of the `COM`/UART port, and supports two protocols:

### 1. Mechatronics Real Rig (`SwingUp_LQR_Final_log.ino`) — Tested Physical Rig
1. Plug the ESP32 into your PC and click **Refresh** in the top bar (the newly plugged COM port is auto-selected).
2. Set **Protocol** to **Real Rig (SwingUp_LQR_Final — 50 Hz CSV / single-key)** — baud rate automatically switches to **115200** (and the protocol choice is remembered per COM port).
3. Click **Connect**. The **Real Rig (SwingUp_LQR_Final — single-key)** control bar appears in Live Monitor:
   * `s` (START with swing-up) · `b` (START hand-lift LQR) · `x` / `Esc` (Emergency Stop)
   * `h` (Home) · `c` (Center) · `z` (Zero Angle) — protected by confirmation dialogs if the rig is currently moving
   * `a`/`d` (`vAmp ±0.2 V`) · `q`/`e` (`E_ratio ±0.02`) · `j`/`l` (`Trim ±0.1°`) · `p` (Print Status)
4. In **Model & LQR Design**, select **Real Rig (Measured, Dec 2026)** (`config/params_gercek_rig.json`) so the animation geometry (`L_rod = 0.27 m`, CoM `l = 0.11 m`), rail limits (`±0.60 m`), input limit (`11.76 V`), pivot Coulomb friction (`T_piv = 0.0034 N·m`), and encoder scale (`218.531 µm/tick`) match the physical rig.
5. **Safety Notice:** `SwingUp_LQR_Final` does **not** implement a PC heartbeat watchdog — the motor will **not** auto-stop if USB is unplugged or the app crashes. Always keep the physical power switch within reach.
6. **Protocol Safety Guard:** If you accidentally connect in **JSON** protocol mode to a board streaming Real Rig CSV data, the app detects the mismatch during its passive 350 ms probe window and blocks all outbound JSON bytes (preventing JSON characters from accidentally triggering single-key rig commands).

#### Measured Real Rig Profile (`config/params_gercek_rig.json`)
Verified to `< 1e-12` against the Mechatronics MATLAB R2025b `interface_model.json` (`cartpole_real` state-space matrices and 500 Hz DLQR `K` match to `1e-12`, and nonlinear step/swing-up trajectories match within `4 ms`):
* Cart mass `M = 1.25 kg` · Pendulum mass `m = 0.25 kg` · CoM `l = 0.11 m` · Rod length `L_rod = 0.27 m` · Inertia `I = 0.00193 kg·m²`
* Rail half-length `±0.60 m` · Effective voltage limit `u_max = 11.76 V` (`V_max = 12.0 V`)
* Pivot Coulomb friction `T_piv = 0.0034 N·m` · Cart viscous friction `b = 0.10 N·s/m` · Encoder `0.000218531 m/tick`

### 2. Reference JSON Firmware (`firmware/esp32_pendulum/`)
* Select **Protocol: JSON (Reference ESP32 — 500 Hz)** at **921600 baud** (or **★ Virtual ESP32**).
* Supports live `K` / `Ki` gain uploads, parameter sync, heartbeat watchdog, hardware homing, friction identification, and open-loop step tests.
* See [firmware/esp32_pendulum/README.md](firmware/esp32_pendulum/README.md) for wiring (`board_pins.h`) and first power-on checklist.

---

## Testing & Verification

Run the full automated test suite (429+ unit, physics, protocol, real-rig, and PyQt5 GUI tests):
```bash
python -m pytest -q
```
Tests run automatically on every push and PR via GitHub Actions (`.github/workflows/test.yml`), along with ESP32-S3 and classic ESP32 firmware compilation checks.

### Analysis & Engineering Scripts (`tools/`)
* `python tools/hassasiyet_analizi.py` — single-parameter sensitivity sweep (`docs/hassasiyet_raporu.md`)
* `python tools/swingup_karar.py` — swing-up parameter decision study (`docs/swingup_karar_calismasi.md`)
* `python tools/kontrolcu_karsilastirma.py` — LQR vs. LQI vs. Pole Placement vs. Cascaded PID benchmark (`docs/kontrolcu_karsilastirma.md`)
* `python tools/sistem_tanilama.py` — open-loop step-response motor/cart parameter identification (`docs/sistem_tanilama.md`)
* `python tools/motor_karsilastirma.py` — motor candidate comparison

---

## Repository Structure
```text
launch_app.bat          One-click Windows launcher (checks Python/deps and runs main.py)
main.py                 Application entry point
requirements.txt        Python dependencies
pendulum_lab/           Core modeling, LQR/LQI, swing-up, simulation, Kalman, protocols, recorder, export
gui/                    PyQt5 + PyQtGraph UI (main_window, live_tab, design_tab, analysis_tab,
                        playback_tab, connection_panel, plot_registry, custom_plot_dialog,
                        tutorial_dialog, state, widgets)
config/                 Parameter profiles:
                          params.json                 (default +20 g design)
                          params_gercek_rig.json      (measured Dec 2026 Real Rig — verified vs MATLAB R2025b)
                          params_ucsuz.json           (bare rod)
                          params_50g.json             (+50 g tip mass)
                          params_mekatronik_tasarim.json
firmware/               esp32_pendulum/ (reference JSON firmware, CI-verified)
matlab/                 Mechatronics team MATLAB/Simulink reference scripts & models
docs/                   Architecture, protocol, guides, sensitivity & controller comparison reports
tools/                  Offline analysis, identification, and demo-capture scripts
tests/                  Pytest suite (physics, control, communication, real rig, GUI)
kayitlar/               Recorded CSV telemetry logs (auto-created, gitignored)
```
