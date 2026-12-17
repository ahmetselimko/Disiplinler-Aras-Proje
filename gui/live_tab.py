"""Canlı izleme ve komut sekmesi."""

from __future__ import annotations

import math
import time

import numpy as np
import pyqtgraph as pg
import copy

from PyQt5 import QtCore, QtWidgets

from pendulum_lab.comm import protocol as P
from pendulum_lab.comm.reader import COLUMNS
from pendulum_lab.comm.rig_protocol import RIG_COMMANDS
from pendulum_lab.comm.transport import SimTransport
from pendulum_lab.control import step_test as ST

ST_TELEMETRY_HZ = 500         # basamak testinde telemetri hızı (her kontrol adımı)
DEFAULT_TELEMETRY_HZ = 200    # firmware varsayılanı (protokol §3.1)
from pendulum_lab.recorder import Recorder

from .plot_registry import PlotFrame, PlotStack, default_plot_specs
from .widgets import MODE_COLORS, MODE_TR, PendulumView, mono_font, push_with_confirm, spin

C = {name: i for i, name in enumerate(COLUMNS)}
STOPPED_COLOR = "#5d6d7e"   # DURDUR'dan sonraki IDLE ("Durduruldu")


class LiveTab(QtWidgets.QWidget):
    def __init__(self, state, parent=None):
        super().__init__(parent)
        self.state = state
        root = QtWidgets.QHBoxLayout(self)

        # ---- sol: genişletilebilir kayan grafikler (Grafikler menüsünden dinamik aç/kapa)
        self.plot_stack = PlotStack(
            default_plot_specs("live"),
            x_label="time [s] (0 = now)",
            live_mode=True,
            with_cursor=False,
            tab_name="live",
        )
        self.glw = self.plot_stack.glw
        # Geriye uyumlu kısa adlar (mevcut testler ve araçlar için)
        self.p_th = self.plot_stack.panel("theta").plot
        self.p_x = self.plot_stack.panel("x").plot
        self.p_v = self.plot_stack.panel("velocity").plot
        self.p_u = self.plot_stack.panel("u").plot
        self.p_e = self.plot_stack.panel("energy").plot
        self.p_m = self.plot_stack.panel("mode").plot
        self.p_w = self.plot_stack.panel("gyro").plot
        self.c_th = self.plot_stack.panel("theta").curves["th"]
        self.c_x = self.plot_stack.panel("x").curves["x"]
        self.c_dth = self.plot_stack.panel("velocity").curves["dth"]
        self.c_dx = self.plot_stack.panel("velocity").curves["dx"]
        self.c_u = self.plot_stack.panel("u").curves["u"]
        self.c_e = self.plot_stack.panel("energy").curves["e"]
        self.c_m = self.plot_stack.panel("mode").curves["m"]
        self.c_w_diff = self.plot_stack.panel("gyro").curves["diff"]
        self.c_w_gyro = self.plot_stack.panel("gyro").curves["gyro"]
        self.c_w_used = self.plot_stack.panel("gyro").curves["used"]
        self.catch_lines = self.plot_stack.panel("theta").extras["catch_lines"]
        self.rail_lines = self.plot_stack.panel("x").extras["rail_lines"]
        root.addWidget(self.plot_stack, 3)

        # ---- sağ: animasyon + komutlar
        right = QtWidgets.QVBoxLayout()
        root.addLayout(right, 2)
        self.mode_lbl = QtWidgets.QLabel("DISCONNECTED")
        self.mode_lbl.setAlignment(QtCore.Qt.AlignCenter)
        self.mode_lbl.setMinimumHeight(44)
        self._set_mode_style("#bdc3c7")
        right.addWidget(self.mode_lbl)
        self.view = PendulumView(state.p.rail_half, state.p.visual_length, com_length=state.p.l)
        self.view.setMinimumHeight(220)
        right.addWidget(self.view, 2)
        self.values = QtWidgets.QLabel("—")
        self.values.setFont(mono_font())
        right.addWidget(self.values)

        self.summary_box = QtWidgets.QGroupBox("Trial Summary")
        summary_l = QtWidgets.QVBoxLayout(self.summary_box)
        summary_l.setContentsMargins(6, 4, 6, 4)
        self.summary_lbl = QtWidgets.QLabel("Waiting for trial (starts on START)")
        self.summary_lbl.setFont(mono_font())
        self.summary_lbl.setWordWrap(True)
        summary_l.addWidget(self.summary_lbl)
        right.addWidget(self.summary_box)

        self._trial_reader = None
        self._last_summary_render = 0.0

        btns = QtWidgets.QGridLayout()
        self.b_home = QtWidgets.QPushButton("CALIBRATE (Homing)")
        self.b_home.setToolTip("Finds rail limits and returns cart to center (two-sided homing on Real Rig, left limit on Virtual ESP32)")
        self.b_push = QtWidgets.QPushButton("Send K to Device")
        self.b_start = QtWidgets.QPushButton("START")
        self.b_stop = QtWidgets.QPushButton("STOP")
        self.b_estop = QtWidgets.QPushButton("EMERGENCY STOP  (Esc)")
        self.b_estop.setMinimumHeight(48)
        self.b_estop.setStyleSheet("QPushButton{background:#c0392b;color:white;font-weight:bold;font-size:14px}")
        self.b_start.setStyleSheet("QPushButton{background:#27ae60;color:white;font-weight:bold}")
        self.b_calib = QtWidgets.QPushButton("Zero Angle (calib)")
        self.b_calib.setToolTip("Re-zeros angle sensor with pendulum hanging still at bottom (IDLE only)")
        self.b_kick = QtWidgets.QPushButton("Push (simulation only)")
        self.b_kick.setToolTip("Applies the horizontal force below for the given duration: on the pendulum CoM "
                               "or on the cart (matches MATLAB 'Apply push')")
        self.kick_at = QtWidgets.QComboBox()
        self.kick_at.addItem("on pole", "pole")
        self.kick_at.addItem("on cart", "cart")
        self.kick_at.setToolTip("on pole: horizontal force at pendulum center of mass\n"
                                "on cart: horizontal force on cart (same as MATLAB 'Apply push')")
        # varsayılan 1.2 N × 50 ms: eski sabit dürtmeyle (|θ̇|'ye ~1 rad/s) aynı büyüklükte
        self.kick_F = spin(1.2, -20.0, 20.0, 2, 0.5, "N")
        self.kick_F.setToolTip("Push force (+ : toward +x / right). Pushing pole right tilts it right "
                               "(θ < 0); pushing cart right tilts upright pole left (θ > 0)")
        self.kick_dur = spin(50.0, 1.0, 2000.0, 0, 10.0, "ms")
        self.kick_dur.setToolTip("Push duration")
        self.b_friction = QtWidgets.QPushButton("Measure Friction")
        self.b_friction.setToolTip("After Homing, with pendulum hanging still: moves cart ~8 cm each way "
                                   "to measure motor + belt Coulomb friction as voltage")
        self.b_step = QtWidgets.QPushButton("Step Test")
        self.b_step.setToolTip("System identification (docs/sistem_tanilama.md): applies open-loop +V then −V step. "
                               "Start recording first; analyze with tools/sistem_tanilama.py")
        self.step_V = spin(3.0, ST.ST_V_MIN, ST.ST_V_MAX, 1, 0.5, "V")
        self.step_V.setToolTip("Step voltage. Repeat with at least two voltages (e.g. 2, 3.5, 5 V) to separate α and Coulomb friction")
        self.step_dur = spin(500.0, ST.ST_DUR_MIN * 1000, ST.ST_DUR_MAX * 1000, 0, 50.0, "ms")
        self.step_dur.setToolTip(f"Step duration per direction (stops early if travel exceeds {ST.ST_TRAVEL * 100:.0f} cm)")
        self.b_pause = QtWidgets.QPushButton("Pause")
        self.b_pause.setCheckable(True)
        self.b_pause.setToolTip("Simulation only: freezes physics and control while telemetry continues")
        self.b_reset = QtWidgets.QPushButton("Reset")
        self.b_reset.setToolTip("Simulation only: returns to IDLE with pendulum stationary at θ₀ "
                                "(and cart at x = 0 if homed)")
        self.th0 = spin(180.0, -180.0, 180.0, 0, 5, "°")
        self.th0.setToolTip("Initial reset angle θ₀ (0 = upright, + = leaning left, 180 = hanging down)")
        self.b_rec = QtWidgets.QPushButton("● Start Recording")
        self.b_rec.setCheckable(True)
        btns.addWidget(self.b_home, 0, 0)
        btns.addWidget(self.b_push, 0, 1)
        btns.addWidget(self.b_start, 1, 0)
        btns.addWidget(self.b_stop, 1, 1)
        btns.addWidget(self.b_estop, 2, 0, 1, 2)
        btns.addWidget(self.b_calib, 3, 0)
        btns.addWidget(self.b_rec, 3, 1)
        btns.addWidget(self.b_kick, 4, 0)
        btns.addWidget(self.b_friction, 4, 1)
        btns.addWidget(self.b_pause, 5, 0)
        reset_row = QtWidgets.QHBoxLayout()
        for w in (self.b_reset, QtWidgets.QLabel("θ₀:"), self.th0):
            reset_row.addWidget(w)
        btns.addLayout(reset_row, 5, 1)
        kick_row = QtWidgets.QHBoxLayout()
        for w in (QtWidgets.QLabel("Push force:"), self.kick_F, QtWidgets.QLabel("duration:"), self.kick_dur,
                  self.kick_at):
            kick_row.addWidget(w)
        kick_row.addStretch(1)
        btns.addLayout(kick_row, 6, 0, 1, 2)
        step_row = QtWidgets.QHBoxLayout()
        for w in (self.b_step, QtWidgets.QLabel("voltage:"), self.step_V, QtWidgets.QLabel("duration:"), self.step_dur):
            step_row.addWidget(w)
        step_row.addStretch(1)
        btns.addLayout(step_row, 7, 0, 1, 2)
        right.addLayout(btns)

        opts = QtWidgets.QHBoxLayout()
        self.xref = spin(0.0, -0.3, 0.3, 3, 0.01, "m")
        self.b_xref = QtWidgets.QPushButton("Send x_ref")
        self.swing_cb = QtWidgets.QCheckBox("Swing-up enabled")
        self.swing_cb.setChecked(True)
        self.window = spin(10.0, 1.0, 60.0, 0, 1, "s")
        self.pause_cb = QtWidgets.QCheckBox("Freeze")
        for w in (QtWidgets.QLabel("Target:"), self.xref, self.b_xref, self.swing_cb,
                  QtWidgets.QLabel("Window:"), self.window, self.pause_cb):
            opts.addWidget(w)
        right.addLayout(opts)
        gyro_row = QtWidgets.QHBoxLayout()          # MPU6050: yalnız telemetride "gy" varken görünür
        self.gyro_mix = spin(0.0, 0.0, 1.0, 2, 0.05)
        self.gyro_mix.setToolTip("Gyro mix γ: θ̇ = γ·gyro + (1 − γ)·AS5600 diff (outside Kalman region; "
                                 "Kalman remains active upright). 0 = AS5600 only")
        self.b_gyro_mix = QtWidgets.QPushButton("Send mix")
        self.gyro_lbl = QtWidgets.QLabel("Gyro mix γ:")
        for w in (self.gyro_lbl, self.gyro_mix, self.b_gyro_mix):
            gyro_row.addWidget(w)
            w.hide()
        gyro_row.addStretch(1)
        right.addLayout(gyro_row)

        # Real Rig (SwingUp_LQR_Final_log.ino) single-key controls — shown only in rig_csv mode
        self.rig_box = QtWidgets.QGroupBox("Real Rig Single-Key Commands (SwingUp_LQR_Final)")
        rig_grid = QtWidgets.QGridLayout(self.rig_box)
        rig_grid.setContentsMargins(6, 4, 6, 4)
        rig_grid.setSpacing(4)
        self.rig_btns: dict[str, QtWidgets.QPushButton] = {}
        rig_layout_spec = [
            (0, 0, "p", "Status (p)"),
            (0, 1, "t", "Telemetry (t)"),
            (0, 2, "z", "Set x = 0 (z)"),
            (0, 3, "-", "vAmp −"),
            (0, 4, "+", "vAmp +"),
            (1, 0, "j", "E_ratio − (j)"),
            (1, 1, "u", "E_ratio + (u)"),
            (1, 2, "[", "Trim − ([)"),
            (1, 3, "]", "Trim + (])"),
        ]
        for row, col, ch, label in rig_layout_spec:
            btn = QtWidgets.QPushButton(label)
            btn.setToolTip(f"Send single-key '{ch}': {RIG_COMMANDS[ch]}")
            btn.clicked.connect(lambda _c=False, c=ch: self.send_rig_cmd(c))
            rig_grid.addWidget(btn, row, col)
            self.rig_btns[ch] = btn
        self.rig_warn_lbl = QtWidgets.QLabel(
            "⚠ No heartbeat watchdog (hb) in this firmware: motor will NOT auto-stop if app closes or USB unplugs."
        )
        self.rig_warn_lbl.setWordWrap(True)
        self.rig_warn_lbl.setStyleSheet("color:#9a7d0a;font-size:11px;")
        rig_grid.addWidget(self.rig_warn_lbl, 2, 0, 1, 5)
        self.rig_box.hide()
        right.addWidget(self.rig_box)

        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        self.log.setFont(mono_font())
        self.log.setMinimumHeight(120)           # özet kutusu eklenince kayıt alanı birkaç satıra inmesin
        right.addWidget(self.log, 1)

        self._stopped = False      # son mod komutu DURDUR muydu (IDLE "Durduruldu" gösterilir)
        self._step_fast = False    # basamak testi için telemetri 500 Hz'e alındı mı
        self._step_rate_dirty = False   # test sırasında bağlantı koptu: yeniden bağlanınca 200 Hz gönderilir
        self._step_deadline = 0.0       # bu andan sonra step olayı gelmediyse 200 Hz'e dönülür
        self.b_home.clicked.connect(lambda: self.send_mode_cmd("home"))
        self.b_gyro_mix.clicked.connect(self._send_gyro_mix)
        self.b_calib.clicked.connect(self.send_calib)
        self.b_push.clicked.connect(lambda: push_with_confirm(self, state))
        self.b_start.clicked.connect(lambda: self.send_mode_cmd("start"))
        self.b_stop.clicked.connect(lambda: self.send_mode_cmd("stop"))
        self.b_estop.clicked.connect(self.estop)
        self.b_kick.clicked.connect(self.kick)
        self.b_friction.clicked.connect(self.measure_friction)
        self.b_step.clicked.connect(self.step_test)
        self.b_pause.toggled.connect(self.toggle_pause)
        self.b_reset.clicked.connect(self.reset_sim)
        self.b_xref.clicked.connect(self.send_xref)
        self.swing_cb.toggled.connect(self.set_swingup)
        self.b_rec.toggled.connect(self.toggle_record)
        state.log.connect(self.append_log)
        state.connection_changed.connect(self._on_conn)
        state.params_changed.connect(self._on_params)
        self._on_params()
        self._on_conn(False)

    # ------------------------------------------------------------ eylemler
    def _send_gyro_mix(self):
        """Karışımı gönder; durumda tutulur, kart resetlenince ayarlarla yeniden gider."""
        v = self.gyro_mix.value()
        if self.state.send("set_param", gyro_mix=v):
            self.state.gyro_mix = v

    def _end_step_rate(self):
        """Basamak testi bitti / reddedildi / iptal oldu: telemetriyi varsayılan hızına döndür (bir kez)."""
        if self._step_fast:
            self._step_fast = False
            self.state.send("set_param", telemetry_hz=DEFAULT_TELEMETRY_HZ)

    def _confirm_rig_calib_cmd(self, label: str) -> bool:
        """Gerçek Rig hareketli moddayken (BALANCE/SWING_UP) sıfırlama/homing komutlarına onay ister."""
        if not self.state.is_rig_csv:
            return True
        reader = self.state.reader
        last = reader.last if reader is not None else None
        if last is None or last.mode not in ("BALANCE", "SWING_UP"):
            return True
        ans = QtWidgets.QMessageBox.warning(
            self,
            "Calibration during active motion",
            f"The physical rig appears to be in {last.mode} mode.\n\n"
            f"Sending '{label}' during active balance/swing-up can cause an abrupt state jump and "
            "violent cart motion. Press STOP (x) first.\n\n"
            "Send anyway?",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No,
        )
        return ans == QtWidgets.QMessageBox.Yes

    def send_calib(self):
        if not self._confirm_rig_calib_cmd("Zero Angle (c)"):
            return
        self.state.send("calib")

    def send_mode_cmd(self, cmd: str):
        if cmd == "home" and not self._confirm_rig_calib_cmd("CALIBRATE / Homing (h)"):
            return
        if cmd == "stop":
            self._end_step_rate()
        fields = {"swingup": self.swing_cb.isChecked()} if (cmd == "start" and self.state.is_rig_csv) else {}
        # start reddedilebilir: kabul edilirse mod zaten IDLE'dan çıkar, "Durduruldu" burada silinmez
        ok = self.state.send(cmd, **fields)
        if ok and cmd != "start":
            self._stopped = cmd == "stop"
        if ok and cmd == "start" and self.state.is_rig_csv:
            ch = "s" if self.swing_cb.isChecked() else "b"
            self.append_log(f"→ rig '{ch}' ({RIG_COMMANDS[ch]})")

    def send_rig_cmd(self, ch: str):
        if ch in ("h", "c", "z") and not self._confirm_rig_calib_cmd(f"Single-key '{ch}' ({RIG_COMMANDS.get(ch, ch)})"):
            return
        if self.state.send("rig_cmd", ch=ch):
            self.append_log(f"→ rig '{ch}' ({RIG_COMMANDS.get(ch, ch)})")

    def measure_friction(self):
        if self.state.real_device:
            ans = QtWidgets.QMessageBox.question(
                self, "Friction measurement", "The cart will move ~8 cm right then left. Ensure the rail is clear, "
                "pendulum hangs still at bottom, and keep a hand on Emergency Stop.\n\nStart?")
            if ans != QtWidgets.QMessageBox.Yes:
                return
        self.state.send("friction")

    def step_test(self):
        """Açık çevrim gerilim basamağı (sistem tanılama). Sonuç kayıttan çözümlenir; kayıt yoksa uyarılır."""
        V, dur = self.step_V.value(), self.step_dur.value() / 1000
        if self._step_fast:                     # test sürüyor: ikinci basış reddedilir, ret 200 Hz'e döndürmesin
            self.append_log("Step test is already running (press STOP if stuck).")
            return
        if self.state.recorder is None:
            ans = QtWidgets.QMessageBox.question(
                self, "Step test", "Recording is not active: step test data will not be saved for identification.\n\n"
                "Start anyway? (No: click ● Start Recording first)")
            if ans != QtWidgets.QMessageBox.Yes:
                return
        if self.state.real_device:
            ans = QtWidgets.QMessageBox.question(
                self, "Step test", f"Open-loop {V:.1f} V will be applied to the motor: cart will move right then left "
                f"up to {ST.ST_TRAVEL * 100:.0f} cm. Ensure the rail is clear, pendulum hangs still, and keep a hand "
                "on Emergency Stop.\n\nStart?")
            if ans != QtWidgets.QMessageBox.Yes:
                return
        # gerilim geçişleri kayıtta tam görünsün: test süresince 500 Hz telemetri. Test bitince, reddedilince,
        # FAULT'ta ya da DURDUR'da 200 Hz'e döner (_end_step_rate)
        if self.state.send("set_param", telemetry_hz=ST_TELEMETRY_HZ):
            self._step_fast = True
            # step olayı kaybolursa ya da cihaz teste hiç girmezse bayrak takılı kalmasın: testin en uzun süresi
            # (iki yön × (dur + durma bekleme sınırı)) + pay sonra kendiliğinden 200 Hz'e dönülür (refresh)
            self._step_deadline = time.monotonic() + 2 * (dur + ST.ST_SETTLE_TIMEOUT) + 2.0
            if not self.state.send("step", V=V, dur=dur):
                self._end_step_rate()

    def on_friction(self, data: dict):
        """Ölçüm sonucu: göster; onaylanırsa T_f'yi parametrelere yaz ve telafiyi cihaza gönder."""
        st = self.state
        if not data.get("ok"):
            self.append_log(f"✗ friction measurement: {data.get('reason', '?')}")
            return
        m, p = st.p.motor, st.p
        v_c = float(data["v_c"])
        F_c = max(0.0, v_c) * m.alpha
        T_f = F_c * m.r_pulley / m.gear
        k_model = (m.beta + p.b_cart) / m.alpha
        text = (f"Breakaway friction voltage: V_c = {v_c:.3f} V  (+x {data['v_pos']:.3f} V, −x {data['v_neg']:.3f} V)\n"
                f"With current motor constants: F_c ≈ {F_c:.2f} N on cart, T_f ≈ {T_f:.5f} N·m\n"
                f"Slope (β+b)/α: measured {data['slope']:.2f}, model {k_model:.2f} V·s/m "
                "(check motor constants if discrepancy is large)")
        self.append_log("● friction measurement: " + text.replace("\n", " | "))
        ans = QtWidgets.QMessageBox.question(
            self, "Friction measurement", text + "\n\nApply T_f to model parameters and send compensation to device?")
        if ans != QtWidgets.QMessageBox.Yes:
            return
        st.p = copy.deepcopy(st.p)
        st.p.motor.T_f = T_f
        st.params_replaced.emit()
        st.send("set_param", fc_volt=min(6.0, max(0.0, v_c)))
        st.log.emit(f"Applied T_f = {T_f:.5f} N·m and sent compensation. Use Save Parameters in the Design tab "
                    "to persist, or Export gains.h to embed in firmware.")

    def toggle_pause(self, on: bool):
        if not self.state.send("pause", on=int(on)):
            on = not on                          # gönderilemedi: buton eski hâline dönsün
        self._set_paused(on)

    def reset_sim(self):
        if self.state.send("reset", th0_deg=self.th0.value()):
            self._stopped = False
            self._set_paused(False)              # cihaz sıfırlamada duraklatmayı da kaldırır

    def set_swingup(self, on: bool):
        self.state.swingup_enabled = on          # bağlı değilken de saklanır, bağlanınca gönderilir
        if self.state.connected:
            if self.state.is_rig_csv:
                ch = "s" if on else "b"
                self.append_log(f"Real Rig: START will send '{ch}' ({RIG_COMMANDS[ch]}).")
            else:
                self.state.send("set_param", swingup=int(on))

    def send_xref(self):
        self.state.x_ref = self.state.clamp_xref(self.xref.value())
        self.xref.setValue(self.state.x_ref)
        self.state.send("set_param", x_ref=self.state.x_ref)

    def estop(self):
        if self.state.send("estop"):
            self.append_log("!!! EMERGENCY STOP sent")

    def toggle_record(self, on: bool):
        st = self.state
        if on:
            if st.reader is None:
                self.b_rec.setChecked(False)
                st.log.emit("Connect to a device before recording.")
                return
            if not st.device_info_seen:        # θ kuralı bilinmeden başlığa yanlış işaret yazılmasın (#50)
                self.b_rec.setChecked(False)
                st.send("ping")
                st.log.emit("Recording not started: device info (ping reply) not received yet; retry in a moment.")
                return
            real = st.real_device              # kaynak dosya adında ve başlıkta: kayıtlar karışmasın
            path = Recorder.default_path(st.base_dir / "kayitlar", prefix="real" if real else "sim")
            source = f"real device ({st.reader.transport.name})" if real else "simulation (Virtual ESP32)"
            try:
                st.recorder = Recorder(path, meta={"kaynak": source, **st.get_metadata()})
            except OSError as e:                # klasör oluşturulamadı / yazma izni yok
                self.b_rec.setChecked(False)
                st.log.emit(f"✗ Could not start recording: {e}")
                return
            st.reader.sinks.append(st.recorder)
            self.b_rec.setText("■ Stop Recording")
            st.log.emit(f"Recording started: {path}")
        else:
            if st.recorder is not None:
                if st.reader is not None and st.recorder in st.reader.sinks:
                    st.reader.sinks.remove(st.recorder)
                st.recorder.close()
                st.log.emit(f"Recording saved: {st.recorder.path} ({st.recorder.rows} rows)")
                st.recorder = None
            self.b_rec.setText("● Start Recording")

    def append_log(self, text: str):
        self.log.appendPlainText(text)

    def handle_message(self, msg):
        if isinstance(msg, P.Ack):
            if msg.cmd == "step" and not msg.ok:
                self._end_step_rate()
            if not msg.ok:
                self.append_log(f"✗ {msg.cmd}: {msg.msg}")
            elif msg.cmd not in ("set_param",):
                self.append_log(f"✓ {msg.cmd} {msg.msg}".rstrip())
        elif isinstance(msg, P.Event):
            if msg.name == "rig_msg":
                self.append_log(f"← rig: {msg.data.get('msg', '')}")
                return
            if msg.name == "protocol_mismatch":
                self.append_log(
                    "!!! PROTOCOL MISMATCH: Real Rig (CSV/#) data detected on port — "
                    "JSON transmission blocked to prevent unintended single-key commands. "
                    "Disconnect and switch Protocol to 'Real Rig (SwingUp_LQR_Final)'."
                )
                return
            if msg.name == "friction":
                self.on_friction(msg.data)
                return
            if msg.name in ("step", "fault", "boot"):   # basamak testi bitti/kesildi: telemetri varsayılan hızına
                self._end_step_rate()
            if msg.name == "recorder_error":
                self.append_log(f"!!! Recording stopped: {msg.data.get('msg')}")
                self.b_rec.setChecked(False)
                return
            extra = " ".join(f"{k}={v}" for k, v in msg.data.items())
            note = P.EVENT_TEXT.get(msg.name, "")
            if msg.name == "fault":
                note = P.FAULT_REASON_TEXT.get(str(msg.data.get("reason")), "")
            self.append_log(f"● event: {msg.name} {extra}".rstrip() + (f" — {note}" if note else ""))

    # ------------------------------------------------------------ güncelleme (60 FPS)
    def refresh(self, reader):
        if self._step_fast and time.monotonic() > self._step_deadline:
            self.append_log("Step test result timed out: telemetry restored to 200 Hz.")
            self._end_step_rate()
        self.refresh_summary(reader)
        if reader is None:
            return
        last = reader.last
        if last is not None:
            self._show_mode(last.mode)
            # cihazın ONAYLADIĞI hedef (gönderilmediyse kartın varsayılanı 0)
            reader = self.state.reader
            x_ref = reader.applied_settings.get("x_ref", 0.0) if reader is not None else self.state.x_ref
            self.view.set_state(last.x, last.th, x_ref)
            self.values.setText(
                f"t={last.t:8.3f} s   θ={math.degrees(last.th):+7.2f}°   θ̇={last.dth:+6.2f} rad/s\n"
                f"x={last.x:+.4f} m   ẋ={last.dx:+.3f} m/s   u={last.u:+6.2f}")
        if self.pause_cb.isChecked():          # "Dondur" yalnız grafikleri dondurur; mod/animasyon/sayılar canlı
            return
        rate = max(reader.rate_hz, 1.0)
        data = reader.buffer.latest(int(self.window.value() * rate * 1.2) + 10)
        if len(data) < 2:
            return
        t = data[:, C["t"]] - data[-1, C["t"]]
        keep = t >= -self.window.value()
        t = t[keep]
        th = data[keep, C["th"]]
        dth = data[keep, C["dth"]]
        gy = data[keep, C["gy"]] if data.shape[1] > C["gy"] else np.full(int(keep.sum()), np.nan)
        has_gy = bool(np.isfinite(gy).any())
        if has_gy == self.gyro_mix.isHidden():
            for w in (self.gyro_lbl, self.gyro_mix, self.b_gyro_mix):
                w.setVisible(has_gy)
        frame = PlotFrame(
            t=t,
            x=data[keep, C["x"]],
            dx=data[keep, C["dx"]],
            th=th,
            dth=dth,
            u=data[keep, C["u"]],
            mode=data[keep, C["mode"]],
            params=self.state.p,
            gy=gy,
            t_raw=data[keep, C["t"]],
            is_live=True,
        )
        self.plot_stack.update(frame)
        self.plot_stack.set_x_range(-self.window.value(), 0)

    # ------------------------------------------------------------ yardımcılar
    def _show_mode(self, mode: str):
        if mode == "IDLE" and self._stopped:     # yalnız arayüzde; cihazda ayrı bir mod yok
            text, color = "STOPPED", STOPPED_COLOR
        else:
            text, color = MODE_TR.get(mode, mode), MODE_COLORS.get(mode, "#bdc3c7")
        if self.b_pause.isChecked():
            text = "⏸ " + text
        self.mode_lbl.setText(text)
        self._set_mode_style(color)

    def _set_paused(self, on: bool):
        self.b_pause.blockSignals(True)          # komut göndermeden yalnız butonu güncelle
        self.b_pause.setChecked(on)
        self.b_pause.blockSignals(False)
        self.b_pause.setText("Resume" if on else "Pause")

    def _set_mode_style(self, color: str):
        self.mode_lbl.setStyleSheet(
            f"QLabel{{background:{color};color:white;font-size:20px;font-weight:bold;border-radius:6px}}")

    def _on_params(self):
        p = self.state.p
        lim = max(0.0, p.rail_half - 0.1)
        self.xref.setRange(-lim, lim)
        self.view.set_geometry(p.rail_half, p.visual_length, com_length=p.l)
        for ln, v in zip(self.rail_lines, (-p.rail_half, p.rail_half)):
            ln.setValue(v)
        for ln, v in zip(self.catch_lines, (-self.state.catch_deg, self.state.catch_deg)):
            ln.setValue(v)

    def kick(self):
        """Sanal ESP32'de girilen kuvvet [N] ve süreyle dürt; "arabaya" seçiliyse Matlab'daki "Apply push" ile aynı."""
        self.state.send("kick", F=self.kick_F.value(), dur=self.kick_dur.value() / 1000,
                        at=self.kick_at.currentData())

    def _on_conn(self, connected: bool):
        rig = connected and self.state.is_rig_csv
        for b in (self.b_home, self.b_calib, self.b_start, self.b_stop, self.b_estop, self.b_rec):
            b.setEnabled(connected)
        for b in (self.b_push, self.b_xref, self.b_friction, self.b_step):
            b.setEnabled(connected and not rig)
        self.rig_box.setVisible(rig)
        for b in self.rig_btns.values():
            b.setEnabled(rig)
        reader = self.state.reader
        sim = connected and isinstance(getattr(reader, "transport", None), SimTransport)
        for w in (self.b_kick, self.kick_F, self.kick_dur, self.kick_at, self.b_pause, self.b_reset, self.th0):
            w.setEnabled(sim)
        self._stopped = False
        if not connected and self._step_fast:
            self._step_rate_dirty = True         # test sırasında koptu: cihaz resetlenmezse 500 Hz'de kalır
        self._step_fast = False
        if connected and self._step_rate_dirty and not rig:
            self._step_rate_dirty = False
            self.state.send("set_param", telemetry_hz=DEFAULT_TELEMETRY_HZ)
        self._set_paused(False)                  # yeni bağlantıda sanal cihaz duraklatılmamış başlar
        if not connected:
            if self.b_rec.isChecked():
                self.b_rec.setChecked(False)
            self.mode_lbl.setText("DISCONNECTED")
            self._set_mode_style("#bdc3c7")
            self.refresh_summary(self._trial_reader, force=True)
        else:
            self._trial_reader = reader
            self.summary_lbl.setText("Waiting for trial (starts on START)")

    def refresh_summary(self, reader, force=False):
        """Thread-güvenli O(1) anlık görüntüyü yazar; veri toplama çizime hiç bağlı değildir."""
        if reader is None or not hasattr(reader, "trials"):
            return
        now = time.monotonic()
        if not force and now - self._last_summary_render < 0.25:
            return
        self._last_summary_render = now
        summary, active = reader.trials.snapshot()
        if summary is None:
            return
        p = self.state.p
        title = "Live Trial Running:" if active else "Last Trial Summary:"
        lines = summary.format_lines(rail_half=p.rail_half, u_max=reader.trials.u_max)
        self.summary_lbl.setText(title + "\n" + "\n".join(lines))
