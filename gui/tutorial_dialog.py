"""In-app Guide (Tutorial) dialog and 6-step interactive Tour Banner."""

from __future__ import annotations

from dataclasses import dataclass

from PyQt5 import QtCore, QtWidgets


@dataclass(frozen=True)
class TourStep:
    title: str
    body: str
    tab_index: int | None = None    # None preserves current tab


TOUR_STEPS: tuple[TourStep, ...] = (
    TourStep(
        title="Top Connection Bar (PC ↔ ESP32)",
        body=(
            "Choose '★ Virtual ESP32 (Simulation)' to test without hardware, or select your ESP32 [ESP32 UART ✓] "
            "COM port, pick the Protocol ('Real Rig' for SwingUp_LQR_Final_log or 'JSON' for reference firmware), "
            "verify Baud rate, and click Connect. Click ⟳ after plugging in USB to auto-select the new port."
        ),
        tab_index=0,
    ),
    TourStep(
        title="Live Monitor — Dynamic & Custom Plots",
        body=(
            "Use the 'Plots ▾' menu on the left to toggle Angle (θ), Position (x), dual-axis Velocity "
            "(left θ̇ [rad/s], right ẋ [m/s]), Control Input (u), Energy (E), Mode, and Phase Portrait (θ–θ̇) "
            "even mid-run. Click '＋ Add Custom Plot…' to build custom X / Left Y / Right Y plots. Hidden plots "
            "use zero CPU while CSV recording still captures every channel."
        ),
        tab_index=0,
    ),
    TourStep(
        title="Live Monitor — Commands, Safety & Tools",
        body=(
            "Standard workflow: CALIBRATE (Homing) → START → STOP. The red EMERGENCY STOP (Esc) cuts motor "
            "power immediately from any tab or dialog. In simulation, use Push / Pause / Reset; in JSON mode "
            "use Measure Friction and Step Test; in Real Rig mode use the single-key panel (vAmp, E_ratio, Trim)."
        ),
        tab_index=0,
    ),
    TourStep(
        title="Model & LQR Design",
        body=(
            "Load a preset profile in one click (including 'Real Rig (Measured, Dec 2026)'), edit physical/motor "
            "parameters, compute LQR or LQI (integral action) gains, inspect the s-plane pole map, upload K live "
            "over USB (JSON mode), or export gains.h for reference firmware."
        ),
        tab_index=1,
    ),
    TourStep(
        title="Analysis & Simulation",
        body=(
            "Run offline nonlinear simulations with initial velocities, sensor noise/quantization, Kalman filter, "
            "MPU6050 gyro fusion, disturbances, parameter mismatch, or MATLAB-compatible mode, with 0.25x–2x playback. "
            "Sub-tabs also provide linear Step Response and Root Locus (rlocus)."
        ),
        tab_index=2,
    ),
    TourStep(
        title="Recording Playback (Model Validation)",
        body=(
            "Open standard CSV recordings or Real Rig (SwingUp_LQR_Final_log.ino) 50 Hz CSV/TXT logs from kayitlar/ "
            "and overlay them against a matched-initial-condition simulation with automatic RMSE(θ), RMSE(x), RMSE(u)."
        ),
        tab_index=3,
    ),
)

_STYLE_CSS = """
<style>
  body { font-family: 'Segoe UI', Arial, sans-serif; font-size: 10pt; color: #2c3e50; line-height: 1.45; }
  h2 { color: #1b4f72; border-bottom: 1px solid #d6eaf8; padding-bottom: 4px; margin-top: 10px; }
  h3 { color: #2874a6; margin-top: 12px; margin-bottom: 4px; }
  code { background: #f2f4f4; padding: 1px 4px; border-radius: 3px; font-family: Consolas, monospace; font-size: 9.5pt; }
  .box { background: #f8f9f9; border-left: 4px solid #2980b9; padding: 8px 10px; margin: 8px 0; }
  .warn { background: #fef9e7; border-left: 4px solid #d4ac0d; padding: 8px 10px; margin: 8px 0; }
  .ok { background: #eafaf1; border-left: 4px solid #27ae60; padding: 8px 10px; margin: 8px 0; }
  table { border-collapse: collapse; width: 100%; margin: 8px 0; font-size: 9.5pt; }
  th, td { border: 1px solid #d5dbdb; padding: 5px 7px; text-align: left; vertical-align: top; }
  th { background: #ebf5fb; color: #1b4f72; }
</style>
"""

_HTML_QUICKSTART = _STYLE_CSS + """
<h2>Quick Start — Try Without Hardware in 4 Steps</h2>
<p>This interface monitors, simulates, designs LQR/LQI controllers for, and controls the
<b>Inverted Pendulum on a Cart</b> over USB.</p>

<div class="ok">
  <b>1. Connect:</b> Select <code>★ Virtual ESP32 (Simulation)</code> in the top bar and click <b>Connect</b>.<br>
  <b>2. Calibrate:</b> Click <b>CALIBRATE (Homing)</b> in Live Monitor — the cart finds the rail reference and centers.<br>
  <b>3. Start:</b> Click <b>START</b> — the pendulum swings up via energy control and switches to <i>LQR</i> balance.<br>
  <b>4. Inspect &amp; Test:</b> Click <b>Push</b> while balanced to test disturbance rejection, and open <b>Plots ▾</b> to toggle <b>Velocity (θ̇ &amp; ẋ)</b>, <b>Phase Portrait</b>, or create custom plots.
</div>

<h3>Sign Conventions (Shared Across the Entire Project)</h3>
<ul>
  <li><b>θ = 0°</b> is <b>upright</b>; <b>θ = ±180°</b> is hanging straight down.</li>
  <li><b>θ &gt; 0</b> (and <b>θ̇ &gt; 0</b>): pendulum leaning / rotating <b>LEFT</b> (−x direction), matching the mechatronics report and MATLAB models.</li>
  <li><b>x = 0</b> is rail center; <b>x &gt; 0</b> and <b>u &gt; 0</b> push the cart <b>RIGHT</b> (+x).</li>
  <li><b>Emergency Stop:</b> Pressing <b>Esc</b> anywhere immediately sends STOP (<code>x</code> / <code>estop</code>).</li>
</ul>

<h3>Overview of Tabs</h3>
<table>
  <tr><th>Tab</th><th>Purpose</th></tr>
  <tr><td><b>Live Monitor</b></td><td>Drive virtual or real ESP32, 60 FPS plots, animation, CSV recording, friction/step tests, Real Rig single-key controls.</td></tr>
  <tr><td><b>Model &amp; LQR Design</b></td><td>Load preset profiles (including measured Real Rig), edit parameters, design LQR/LQI (<code>K</code>, <code>Ki</code>), upload live or export <code>gains.h</code>.</td></tr>
  <tr><td><b>Analysis &amp; Simulation</b></td><td>Offline nonlinear simulation (noise, Kalman, gyro, push, mismatch, MATLAB-compatible mode), Step Response, Root Locus.</td></tr>
  <tr><td><b>Recording Playback</b></td><td>Open CSV or Real Rig 50 Hz TXT logs from <code>kayitlar/</code>, overlay against simulation, and inspect RMSE(θ, x, u).</td></tr>
</table>
"""

_HTML_SECTIONS = _STYLE_CSS + """
<h2>Tabs &amp; Features</h2>

<h3>1. Top Connection Bar</h3>
<ul>
  <li><b>Port + ⟳ (Refresh):</b> Lists <code>★ Virtual ESP32</code> and serial COM ports. USB-UART bridges (CP210x / CH340 / FTDI) are promoted to the top with <b>[ESP32 UART ✓]</b>.</li>
  <li><b>Protocol &amp; Baud:</b> Choose <b>Real Rig (SwingUp_LQR_Final)</b> (default <code>115200</code>) or <b>JSON (Virtual / Reference)</b> (default <code>921600</code>).</li>
  <li><b>Status Badge:</b> Shows port suitability before connecting, and live handshake / data stream / mismatch status while connected.</li>
</ul>

<h3>2. Live Monitor Tab</h3>
<ul>
  <li><b>Plots ▾ Menu:</b> Dynamically toggle Angle (θ), Position (x), dual-axis <b>Velocity (left θ̇ [rad/s], right ẋ [m/s])</b>, Input (u), Energy (E), Mode, MPU6050 Gyro, and <b>Phase Portrait (θ–θ̇)</b>. Use <b>＋ Add Custom Plot…</b> to build persistent custom time-series or X–Y plots.</li>
  <li><b>Animation &amp; Trial Summary:</b> Real-time cart-pendulum view (showing full rod <code>L_rod</code> and CoM dot <code>l</code>), numeric readouts, and trial metrics (settling time, max |x|, saturation).</li>
  <li><b>Controls:</b> <code>CALIBRATE (Homing)</code>, <code>Send K to Device</code>, <code>START</code>, <code>STOP</code>, <code>EMERGENCY STOP (Esc)</code>, <code>Zero Angle (calib)</code>, <code>● Start Recording</code>.</li>
  <li><b>Real Rig Panel:</b> Appears automatically in Real Rig mode for single-key commands (<code>p, t, z, vAmp −/+, E_ratio j/u, Trim [/]</code>).</li>
  <li><b>Measurement &amp; Sim Tools:</b> <code>Measure Friction</code>, <code>Step Test</code> (JSON mode); <code>Push</code>, <code>Pause</code>, <code>Reset (θ₀)</code> (Virtual ESP32).</li>
</ul>

<h3>3. Model &amp; LQR Design Tab</h3>
<ul>
  <li><b>Preset Profile Loader:</b> Load <b>Real Rig (Measured, Dec 2026)</b> or design profiles in one click.</li>
  <li><b>Physical &amp; Motor Parameters:</b> Includes cart/pendulum masses, inertia, rail limit, DC motor constants, and pivot Coulomb friction <code>T_piv</code>.</li>
  <li><b>Geometry Calculator:</b> Computes <code>m, l, I</code> and updates <code>L_rod</code> from rod + sphere/cube bob dimensions.</li>
  <li><b>LQR / LQI &amp; Swing-Up:</b> Tune <code>Q</code>, <code>R</code>, <code>Ts</code>, optional integral action (LQI), and swing-up / catch thresholds.</li>
</ul>

<h3>4. Analysis &amp; Simulation Tab</h3>
<ul>
  <li><b>Nonlinear Simulation:</b> Full closed-loop simulation from any initial state with sensor quantization, noise, delay, Kalman filter, MPU6050 gyro, disturbances, model mismatch, and <b>MATLAB-compatible</b> mode.</li>
  <li><b>Step Response &amp; Root Locus:</b> Linearized closed-loop cart step (showing non-minimum-phase undershoot) and proportional root locus.</li>
</ul>

<h3>5. Recording Playback Tab</h3>
<ul>
  <li>Opens standard CSV files and Real Rig 50 Hz CSV/TXT captures (including multi-run logs — automatically picks the last valid run), overlays recorded (solid) vs simulated (dashed) trajectories, reports <b>RMSE(θ), RMSE(x), RMSE(u)</b>, and plays back at 0.25x–2x.</li>
</ul>
"""

_HTML_CONNECTION = _STYLE_CSS + """
<h2>PC ↔ ESP32 Connection Guide</h2>

<div class="warn">
  <b>Important — Which USB Port on ESP32-S3?</b><br>
  ESP32-S3-DevKitC-1 boards have <b>two USB-C ports</b>:<br>
  • <b><code>COM</code> (UART) port → USE THIS</b> (CP2102N/CH343 bridge; shown as <code>[ESP32 UART ✓]</code>).<br>
  • <b><code>USB</code> (Native USB / JTAG) port → avoid unless firmware uses USB-CDC</b> (shown as <code>[Native USB ⚠]</code>).<br>
  <i>Classic ESP32-WROOM-32 boards have a single USB port.</i>
</div>

<h3>Two Supported Serial Protocols</h3>
<div class="box">
  <b>1. Real Rig (<code>SwingUp_LQR_Final_log.ino</code> — 50 Hz CSV / Single-Key):</b><br>
  • Select the board's <code>COM</code> port → <b>Protocol: Real Rig (SwingUp_LQR_Final)</b> → set <b>Baud</b> to match <code>Serial.begin(...)</code> (default <code>115200</code>) → click <b>Connect</b>.<br>
  • Streams <code>t_s,x_m,v_m_s,e_rad,om_rad_s,V,mode</code> live. <b>START</b> sends <code>s</code> (swing-up) or <code>b</code> (hand-lift), <b>STOP / Esc</b> sends <code>x</code>, <b>CALIBRATE</b> sends <code>h</code>, <b>Zero Angle</b> sends <code>c</code>, and the bottom panel sends <code>p, t, z, +/-, u/j, [/]</code>.<br>
  • <b>Safety note:</b> This firmware has <b>no heartbeat watchdog</b>; keep the hardware power switch accessible.<br>
  • <b>Tip:</b> Load <b>Real Rig (Measured, Dec 2026)</b> in Model &amp; LQR Design so rail limits (±0.60 m) and rod length (27 cm) match.<br><br>
  <b>2. JSON (Virtual ESP32 / Reference <code>esp32_pendulum.ino</code>):</b><br>
  • <code>921600</code> baud, 200 Hz JSON telemetry, 0.25 s heartbeat watchdog (1 s fault timeout), and live USB upload of <code>K</code> and parameters.
</div>

<h3>Step 1 — Finding the Right COM Port</h3>
<ol>
  <li>Close Arduino IDE Serial Monitor or any other terminal using the port.</li>
  <li>Use a <b>data</b> USB cable (not charge-only) into the board's <code>COM</code> port.</li>
  <li>Unsure which COM number it is? Click <b>⟳</b> before plugging in → plug in USB → click <b>⟳</b> again; the UI <b>auto-selects the newly detected port</b>.</li>
</ol>

<h3>Step 2 — First Hardware Power-Up Safety Checklist</h3>
<ol>
  <li>Power on with the pendulum <b>hanging still at bottom</b> (<code>θ ≈ ±180°</code>).</li>
  <li><b>Sign check:</b> Lift upright and tilt <b>left</b> → <code>θ &gt; 0</code>. Push cart <b>right</b> → <code>x</code> increases.</li>
  <li>Keep one hand on <b>Esc</b> and one on the motor power switch while running <b>CALIBRATE (Homing)</b>.</li>
  <li>First test balance-only (uncheck <b>Swing-up enabled</b> → <b>START</b> / <code>b</code>, lift pendulum by hand) before enabling full swing-up (<code>s</code>).</li>
</ol>
"""

_HTML_TROUBLESHOOT = _STYLE_CSS + """
<h2>Common Warnings &amp; Troubleshooting</h2>

<table>
  <tr><th>Symptom / Warning</th><th>Cause &amp; Fix</th></tr>
  <tr>
    <td><b>COM port not listed</b></td>
    <td>• Cable may be charge-only — try a USB data cable.<br>
        • Install CP210x (Silicon Labs) or CH340/CH343 (WCH) USB-UART drivers on Windows (check Device Manager → Ports).</td>
  </tr>
  <tr>
    <td><b>Could not open port / Access is denied</b></td>
    <td>Arduino IDE Serial Monitor, PlatformIO, or another program holds the COM port open; close it and retry.</td>
  </tr>
  <tr>
    <td><b>Real Rig (CSV) detected — JSON TX blocked</b></td>
    <td>The board is running <code>SwingUp_LQR_Final_log.ino</code> while Protocol is set to JSON. Disconnect, select <b>Protocol: Real Rig (SwingUp_LQR_Final)</b>, verify Baud, and reconnect.</td>
  </tr>
  <tr>
    <td><b>Connected — waiting for data / high parse errors</b></td>
    <td>• Baud rate mismatch (try <code>115200</code> for Real Rig, <code>921600</code> for JSON reference firmware).<br>
        • On ESP32-S3, check you are plugged into <code>COM</code> rather than <code>USB</code>.</td>
  </tr>
  <tr>
    <td><b>Placeholder parameters — K not sent</b></td>
    <td><code>config/params.json</code> has <code>"placeholder": true</code>. Load <b>Real Rig (Measured, Dec 2026)</b> or enter measured values and check <i>"Measured real values"</i>.</td>
  </tr>
  <tr>
    <td><b>θ convention or Ts mismatch</b></td>
    <td>Match <code>Ts</code> in Model &amp; LQR Design to the board's control period, or update reference firmware to <code>ref-1.2</code> (θ=+left).</td>
  </tr>
</table>

<h3>FAULT Code Reference (JSON Reference Firmware)</h3>
<table>
  <tr><th>Code</th><th>Meaning</th></tr>
  <tr><td><code>estop</code></td><td>Emergency stop (<b>Esc</b> or button). Send <b>STOP</b>, then <b>START</b> to resume.</td></tr>
  <tr><td><code>link</code></td><td>No PC line received for 1 s during active mode (USB unplugged / app closed). Motor cut.</td></tr>
  <tr><td><code>rail</code></td><td>Software rail boundary (<code>rail_half − 3 cm</code>) reached.</td></tr>
  <tr><td><code>limit</code> / <code>hard_limit</code></td><td>End-stop sensor triggered. Move cart away from switch by hand if micro-switch is pressed.</td></tr>
  <tr><td><code>sensor</code></td><td>AS5600 failed 3 consecutive I²C reads (check wiring / power).</td></tr>
  <tr><td><code>homing_wrong_side</code> / <code>homing_runaway</code></td><td>Cart moved wrong way or accelerated during homing → motor or encoder polarity inverted.</td></tr>
  <tr><td><code>homing_switch</code> / <code>homing_timeout</code> / <code>homing_travel</code></td><td>Limit switch stuck active, disconnected, or not reached within expected travel/time.</td></tr>
</table>
"""


class TutorialDialog(QtWidgets.QDialog):
    """4-tab in-app guide dialog (modeless — main UI and Esc remain active while open)."""

    jump_to_tab = QtCore.pyqtSignal(int)
    start_tour_requested = QtCore.pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Inverted Pendulum — User & ESP32 Connection Guide")
        self.resize(780, 620)
        lay = QtWidgets.QVBoxLayout(self)

        self.tabs = QtWidgets.QTabWidget()
        self.tabs.addTab(self._make_browser(_HTML_QUICKSTART), "1. Quick Start")
        self.tabs.addTab(self._make_sections_tab(), "2. Tabs & Features")
        self.tabs.addTab(self._make_browser(_HTML_CONNECTION), "3. ESP32 Connection")
        self.tabs.addTab(self._make_browser(_HTML_TROUBLESHOOT), "4. Troubleshooting")
        lay.addWidget(self.tabs, 1)

        foot = QtWidgets.QHBoxLayout()
        self.tour_btn = QtWidgets.QPushButton("🎯 Start Interactive Tour (6 Steps)")
        self.tour_btn.setStyleSheet("QPushButton{background:#2980b9;color:white;font-weight:bold;padding:6px 12px}")
        self.close_btn = QtWidgets.QPushButton("Close")
        foot.addWidget(self.tour_btn)
        foot.addStretch(1)
        foot.addWidget(self.close_btn)
        lay.addLayout(foot)

        self.tour_btn.clicked.connect(self._on_start_tour)
        self.close_btn.clicked.connect(self.close)

    def _make_browser(self, html: str) -> QtWidgets.QTextBrowser:
        b = QtWidgets.QTextBrowser()
        b.setOpenExternalLinks(False)
        b.setHtml(html)
        return b

    def _make_sections_tab(self) -> QtWidgets.QWidget:
        w = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(w)
        lay.setContentsMargins(0, 4, 0, 0)
        jump_row = QtWidgets.QHBoxLayout()
        jump_row.addWidget(QtWidgets.QLabel("Jump to tab:"))
        for idx, label in enumerate(("Live Monitor", "Model & LQR Design", "Analysis & Simulation", "Recording Playback")):
            btn = QtWidgets.QPushButton(label)
            btn.clicked.connect(lambda _c=False, i=idx: self.jump_to_tab.emit(i))
            jump_row.addWidget(btn)
        jump_row.addStretch(1)
        lay.addLayout(jump_row)
        lay.addWidget(self._make_browser(_HTML_SECTIONS), 1)
        return w

    def show_tab(self, index: int = 0) -> None:
        self.tabs.setCurrentIndex(max(0, min(index, self.tabs.count() - 1)))
        self.show()
        self.raise_()
        self.activateWindow()

    def _on_start_tour(self) -> None:
        self.close()
        self.start_tour_requested.emit()


class TourBanner(QtWidgets.QFrame):
    """6-step interactive tour banner shown at the top of the main window."""

    step_changed = QtCore.pyqtSignal(int)
    open_guide_requested = QtCore.pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFrameShape(QtWidgets.QFrame.StyledPanel)
        self.setStyleSheet(
            "TourBanner{background:#ebf5fb;border:1px solid #85c1e9;border-radius:6px;}"
        )
        self._step = 0

        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(10, 6, 10, 6)
        lay.setSpacing(10)

        text_col = QtWidgets.QVBoxLayout()
        text_col.setSpacing(2)
        self.title_lbl = QtWidgets.QLabel("")
        self.title_lbl.setStyleSheet("font-weight:bold;color:#1b4f72;font-size:12px;")
        self.body_lbl = QtWidgets.QLabel("")
        self.body_lbl.setWordWrap(True)
        self.body_lbl.setStyleSheet("color:#2c3e50;font-size:11px;")
        text_col.addWidget(self.title_lbl)
        text_col.addWidget(self.body_lbl)
        lay.addLayout(text_col, 1)

        btns = QtWidgets.QHBoxLayout()
        btns.setSpacing(4)
        self.prev_btn = QtWidgets.QPushButton("← Previous")
        self.next_btn = QtWidgets.QPushButton("Next →")
        self.next_btn.setStyleSheet("QPushButton{background:#2980b9;color:white;font-weight:bold;padding:4px 10px}")
        self.guide_btn = QtWidgets.QPushButton("📖 Full Guide")
        self.close_btn = QtWidgets.QPushButton("✕")
        self.close_btn.setFixedWidth(28)
        self.close_btn.setToolTip("Close tour")
        for b in (self.prev_btn, self.next_btn, self.guide_btn, self.close_btn):
            btns.addWidget(b)
        lay.addLayout(btns)

        self.prev_btn.clicked.connect(self.prev_step)
        self.next_btn.clicked.connect(self.next_step)
        self.guide_btn.clicked.connect(self.open_guide_requested.emit)
        self.close_btn.clicked.connect(self.hide)
        self.hide()

    @property
    def current_step(self) -> int:
        return self._step

    def start(self, step: int = 0) -> None:
        self.show()
        self.go_to(step)

    def go_to(self, step: int) -> None:
        self._step = max(0, min(step, len(TOUR_STEPS) - 1))
        st = TOUR_STEPS[self._step]
        self.title_lbl.setText(f"🎯 Step {self._step + 1}/{len(TOUR_STEPS)} — {st.title}")
        self.body_lbl.setText(st.body)
        self.prev_btn.setEnabled(self._step > 0)
        self.next_btn.setText("✓ Finish Tour" if self._step == len(TOUR_STEPS) - 1 else "Next →")
        if st.tab_index is not None:
            self.step_changed.emit(st.tab_index)

    def next_step(self) -> None:
        if self._step >= len(TOUR_STEPS) - 1:
            self.hide()
        else:
            self.go_to(self._step + 1)

    def prev_step(self) -> None:
        if self._step > 0:
            self.go_to(self._step - 1)
