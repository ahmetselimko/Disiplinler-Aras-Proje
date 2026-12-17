"""Kayıt oynatma ve simülasyonla model doğrulama sekmesi (Issue #15)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from PyQt5 import QtCore, QtWidgets

from pendulum_lab.comm.reader import COLUMNS, OLD_COLUMNS
from pendulum_lab.comm.rig_protocol import RIG_COLUMNS, parse_rig_csv_row
from pendulum_lab.control.supervisor import MODE_CODES, Mode
from pendulum_lab.recorder import (
    RecordedSession,
    ReplayComparison,
    compare_recording_with_simulation,
    load_recording,
)

from .plot_registry import PlotFrame, PlotStack, default_plot_specs
from .widgets import PendulumView, mono_font

NO_NATIVE = QtWidgets.QFileDialog.DontUseNativeDialog


class PlaybackTab(QtWidgets.QWidget):
    """Kaydedilmiş CSV telemetrilerini açar, animasyonla oynatır ve simülasyonla karşılaştırır."""

    def __init__(self, state, parent=None):
        super().__init__(parent)
        self.state = state
        self.session: RecordedSession | None = None
        self.comparison: ReplayComparison | None = None

        root = QtWidgets.QHBoxLayout(self)

        # ---- sol: dosya seçimi, ayarlar ve özet metrikler
        left_w = QtWidgets.QWidget()
        left_w.setMaximumWidth(360)
        left_l = QtWidgets.QVBoxLayout(left_w)

        file_row = QtWidgets.QHBoxLayout()
        self.file_cb = QtWidgets.QComboBox()
        self.file_cb.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.b_open = QtWidgets.QPushButton("📂 Open Log…")
        self.b_open.setToolTip("Open a standard CSV recording or Real Rig (SwingUp_LQR_Final_log.ino) CSV/TXT log")
        self.b_refresh = QtWidgets.QPushButton("↻")
        self.b_refresh.setFixedWidth(30)
        self.b_refresh.setToolTip("Refresh kayitlar/ folder")
        file_row.addWidget(self.file_cb, 1)
        file_row.addWidget(self.b_refresh)
        file_row.addWidget(self.b_open)
        left_l.addLayout(file_row)

        form = QtWidgets.QFormLayout()
        self.active_cb = QtWidgets.QCheckBox("Align active trial only (START → end)")
        self.active_cb.setChecked(True)
        self.rec_cfg_cb = QtWidgets.QCheckBox("Use recorded model and K settings")
        self.rec_cfg_cb.setChecked(True)
        self.real_cb = QtWidgets.QCheckBox("Realistic sensor (12-bit AS5600, encoder)")
        self.real_cb.setChecked(True)
        self.kalman_cb = QtWidgets.QCheckBox("Kalman filter velocity estimator")
        self.kalman_cb.setChecked(True)
        self.anim_src = QtWidgets.QComboBox()
        self.anim_src.addItems(["Recording", "Simulation"])
        self.b_run = QtWidgets.QPushButton("▶ Compare / Refresh")
        self.b_run.setStyleSheet("QPushButton{font-weight:bold;padding:6px}")

        form.addRow(self.active_cb)
        form.addRow(self.rec_cfg_cb)
        form.addRow(self.real_cb)
        form.addRow(self.kalman_cb)
        form.addRow("Animation source:", self.anim_src)
        form.addRow(self.b_run)
        left_l.addLayout(form)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        self.info = QtWidgets.QLabel("Select a CSV/TXT file from kayitlar/ or click 'Open Log…'.")
        self.info.setWordWrap(True)
        self.info.setAlignment(QtCore.Qt.AlignTop | QtCore.Qt.AlignLeft)
        self.info.setFont(mono_font())
        self.info.setMargin(4)
        scroll.setWidget(self.info)
        left_l.addWidget(scroll, 1)
        root.addWidget(left_w)

        # ---- orta: üst üste karşılaştırma grafikleri (Grafikler menüsünden dinamik aç/kapa)
        mid = QtWidgets.QVBoxLayout()
        root.addLayout(mid, 1)
        self.plot_stack = PlotStack(
            default_plot_specs("playback"),
            x_label="t [s]",
            live_mode=False,
            with_cursor=True,
            tab_name="playback",
        )
        self.glw = self.plot_stack.glw
        self.p_th = self.plot_stack.panel("theta").plot
        self.p_x = self.plot_stack.panel("x").plot
        self.p_v = self.plot_stack.panel("velocity").plot
        self.p_u = self.plot_stack.panel("u").plot
        self.p_e = self.plot_stack.panel("energy").plot
        self.p_m = self.plot_stack.panel("mode").plot
        self.p_w = self.plot_stack.panel("gyro").plot
        self.c_rec_th = self.plot_stack.panel("theta").curves["rec"]
        self.c_sim_th = self.plot_stack.panel("theta").curves["sim"]
        self.c_rec_x = self.plot_stack.panel("x").curves["rec"]
        self.c_sim_x = self.plot_stack.panel("x").curves["sim"]
        self.c_rec_dth = self.plot_stack.panel("velocity").curves["rec_dth"]
        self.c_sim_dth = self.plot_stack.panel("velocity").curves["sim_dth"]
        self.c_rec_dx = self.plot_stack.panel("velocity").curves["rec_dx"]
        self.c_sim_dx = self.plot_stack.panel("velocity").curves["sim_dx"]
        self.c_rec_u = self.plot_stack.panel("u").curves["rec"]
        self.c_sim_u = self.plot_stack.panel("u").curves["sim"]
        self.c_rec_e = self.plot_stack.panel("energy").curves["rec"]
        self.c_sim_e = self.plot_stack.panel("energy").curves["sim"]
        self.c_rec_m = self.plot_stack.panel("mode").curves["rec"]
        self.c_sim_m = self.plot_stack.panel("mode").curves["sim"]
        self.c_rec_w = self.plot_stack.panel("gyro").curves["rec_w"]
        self.c_rec_gy = self.plot_stack.panel("gyro").curves["rec_gy"]
        self.c_sim_w = self.plot_stack.panel("gyro").curves["sim_w"]
        mid.addWidget(self.plot_stack)

        # ---- sağ: sarkaç animasyonu + oynatma kontrolleri
        right = QtWidgets.QVBoxLayout()
        root.addLayout(right, 1)
        self.view = PendulumView(state.p.rail_half, state.p.visual_length, com_length=state.p.l)
        right.addWidget(self.view, 1)
        pl_ctrl = QtWidgets.QHBoxLayout()
        self.play_btn = QtWidgets.QPushButton("▶ Play")
        self.speed = QtWidgets.QComboBox()
        self.speed.addItems(["0.25x", "0.5x", "1x", "2x"])
        self.speed.setCurrentText("1x")
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        pl_ctrl.addWidget(self.play_btn)
        pl_ctrl.addWidget(self.speed)
        pl_ctrl.addWidget(self.slider, 1)
        right.addLayout(pl_ctrl)

        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(16)
        self.timer.timeout.connect(self._advance)
        self._clock = QtCore.QElapsedTimer()
        self._play_t0 = 0.0                       # oynatmanın başladığı kayıt zamanı [s]
        self.speed.currentIndexChanged.connect(self._rebase_clock)
        self.slider.sliderReleased.connect(self._rebase_clock)   # oynatırken elle sarma
        # çubuğa tıklama / ok tuşları: değer actionTriggered'dan SONRA değişir → saat bir sonraki olayda kurulur
        self.slider.actionTriggered.connect(lambda *_: QtCore.QTimer.singleShot(0, self._rebase_clock))

        self.b_refresh.clicked.connect(self.refresh_file_list)
        self.b_open.clicked.connect(self.open_dialog)
        self.b_run.clicked.connect(self._on_run_clicked)
        self.play_btn.clicked.connect(self.toggle_play)
        self.slider.valueChanged.connect(self._show_frame)
        self.anim_src.currentIndexChanged.connect(lambda: self._show_frame(self.slider.value()))

        self.refresh_file_list()

    @property
    def cursor(self):
        return self.plot_stack.cursors

    @staticmethod
    def _looks_like_recording_txt(path: Path) -> bool:
        """kayitlar/*.txt içinden yalnızca gerçek kayıt gibi görünenleri listele (not/hata loglarını ele)."""
        try:
            with open(path, encoding="utf-8", errors="replace") as f:
                for _ in range(30):
                    line = f.readline()
                    if not line:
                        break
                    s = line.strip()
                    if not s or s.startswith("#"):
                        continue
                    cols = [c.strip() for c in s.split(",")]
                    if cols in (list(COLUMNS), list(OLD_COLUMNS)) or tuple(cols) == RIG_COLUMNS:
                        return True
                    if parse_rig_csv_row(s, strict_mode=True) is not None:
                        return True
        except OSError:
            return False
        return False

    def refresh_file_list(self):
        """kayitlar/ klasöründeki CSV ve Gerçek Rig TXT kayıtlarını listeler."""
        cur = self.file_cb.currentData()
        rec_dir = self.state.base_dir / "kayitlar"
        if rec_dir.exists():
            txts = [f for f in rec_dir.glob("*.txt") if self._looks_like_recording_txt(f)]
            files = sorted((*rec_dir.glob("*.csv"), *txts), key=lambda p: p.name, reverse=True)
        else:
            files = []
        self.file_cb.blockSignals(True)
        self.file_cb.clear()
        for f in files:
            self.file_cb.addItem(f.name, str(f))
        if cur:
            idx = self.file_cb.findData(cur)
            if idx >= 0:
                self.file_cb.setCurrentIndex(idx)
        self.file_cb.blockSignals(False)

    def open_dialog(self):
        rec_dir = self.state.base_dir / "kayitlar"
        start_dir = str(rec_dir if rec_dir.exists() else self.state.base_dir)
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Open recording (CSV / Real Rig TXT)", start_dir,
            "Recordings (*.csv *.txt);;CSV (*.csv);;Real Rig Log (*.txt)", options=NO_NATIVE
        )
        if path:
            self.load_file(path)

    def _on_run_clicked(self):
        data = self.file_cb.currentData()
        if self.session is None or (data and Path(data) != self.session.path):
            if data:
                self.load_file(data)
            else:
                self.open_dialog()
            return
        self.run_comparison()

    def load_file(self, path: str | Path):
        """Seçilen CSV kaydını yükler ve simülasyonla karşılaştırmayı çalıştırır."""
        p = Path(path)
        try:
            self.session = load_recording(p)
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Could not load recording", str(exc))
            return

        if self.file_cb.findData(str(p)) < 0:
            self.file_cb.addItem(p.name, str(p))
        self.file_cb.setCurrentIndex(self.file_cb.findData(str(p)))
        self.run_comparison()

    def run_comparison(self):
        """Yüklü kayıt için aynı başlangıç koşullu simülasyonu koşup grafikleri günceller."""
        if self.session is None:
            return
        if self.timer.isActive():
            self.toggle_play()

        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            comp = compare_recording_with_simulation(
                self.session,
                active_only=self.active_cb.isChecked(),
                use_recorded_config=self.rec_cfg_cb.isChecked(),
                fallback_state=self.state,
                realistic_sensor=self.real_cb.isChecked(),
                use_kalman=self.kalman_cb.isChecked(),
            )
        except Exception as exc:
            QtWidgets.QMessageBox.warning(self, "Comparison error", str(exc))
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()

        self.comparison = comp
        p, sim = comp.params, comp.sim
        self.view.set_geometry(p.rail_half, p.visual_length, com_length=p.l)

        rec_codes = np.array([MODE_CODES.get(Mode(m), -1) if m in Mode._value2member_map_ else -1 for m in comp.mode], dtype=float)
        sim_codes = np.array([MODE_CODES.get(Mode(m), -1) if m else -1 for m in sim.mode], dtype=float)
        sim_frame = PlotFrame(
            t=sim.t, x=sim.x, dx=sim.s[:, 1], th=sim.th, dth=sim.s[:, 3],
            u=sim.u, mode=sim_codes, params=p,
        )
        frame = PlotFrame(
            t=comp.t, x=comp.x, dx=comp.dx, th=comp.th, dth=comp.dth,
            u=comp.u, mode=rec_codes, params=p, gy=comp.gy, sim=sim_frame,
        )
        self.plot_stack.update(frame)

        src_lbl = self.session.meta.get("kaynak", "unspecified")
        lines = [
            f"File: {self.session.path.name}  ({len(comp.t)} samples, {comp.t[-1]:.2f} s)",
            f"Source: {src_lbl}",
        ]
        if comp.t_start > 0:
            lines.append(f"Simulation starts at START: t = {comp.t_start:.2f} s")
        if self.session.meta.get("rig_log"):
            model_note = "Real Rig (params_gercek_rig.json)" if self.rec_cfg_cb.isChecked() else "Design tab"
            lines.append(f"Note: Real Rig (SwingUp_LQR_Final_log) 50 Hz CSV log; θ=+left preserved "
                         f"(comparison model: {model_note}).")
        if self.session.meta.get("coklu_kosu_son"):
            lines.append("Note: multiple runs found in file; loaded the last valid run.")
        if self.session.meta.get("theta_isareti_donusturuldu"):
            lines.append("Note: legacy θ=+right recording; θ, θ̇, and K gains were converted to θ=+left on load.")
        elif self.session.meta.get("cihaz_theta_donusturuldu"):
            lines.append("Note: recorded with legacy θ=+right firmware; θ and θ̇ were converted to θ=+left. "
                         "Board did not use PC's K during this trial.")
        if comp.changed_during_trial:
            lines += [
                f"WARNING: setting(s) changed mid-trial: {', '.join(comp.changed_during_trial)}",
                "  simulation ran with the settings active at START; later segments may differ.",
            ]
        if comp.k_unconfirmed:
            if self.session.meta.get("rig_log") or self.session.meta.get("protocol_mode") == "rig_csv":
                lines += [
                    "WARNING: Real Rig (SwingUp_LQR_Final) runs with fixed on-board K and its own swing-up logic; "
                    "simulation uses PC design K, so RMSE is indicative only.",
                ]
            else:
                lines += [
                    "WARNING: device had not acknowledged K during this trial (e.g. placeholder params); "
                    "board may have used compiled gains.h. Simulation uses recorded PC K, so RMSE may be misleading.",
                ]
        if comp.sim_actions_during_trial:
            lines += [
                f"WARNING: recording includes {', '.join(comp.sim_actions_during_trial)}; comparison simulation "
                "does not model these actions, so RMSE may be misleading.",
            ]
        lines += [
            "Metrics computed over the active trial window.",
            f"RMSE(θ) = {comp.rmse_th_deg:.2f}°   max|Δθ| = {comp.max_err_th_deg:.2f}°",
            f"RMSE(x) = {comp.rmse_x:.4f} m   max|Δx| = {comp.max_err_x:.4f} m",
            f"RMSE(u) = {comp.rmse_u:.3f}",
            "",
            "--- RECORDING SUMMARY ---",
            *comp.rec_summary.format_lines(rail_half=p.rail_half, u_max=p.u_max),
            "",
            "--- SIMULATION SUMMARY ---",
            *comp.sim_summary.format_lines(rail_half=p.rail_half, u_max=p.u_max),
        ]
        self.info.setText("\n".join(lines))

        self.slider.setRange(0, len(comp.t) - 1)
        self.slider.setValue(0)
        self._show_frame(0)

    def toggle_play(self):
        if self.comparison is None:
            return
        if self.timer.isActive():
            self.timer.stop()
            self.play_btn.setText("▶ Play")
        else:
            if self.slider.value() >= self.slider.maximum():
                self.slider.setValue(0)
            self._rebase_clock()
            self.timer.start()
            self.play_btn.setText("❚❚ Pause")

    def _speed_factor(self) -> float:
        return float(self.speed.currentText().rstrip("x"))

    def _rebase_clock(self, *_):
        """Oynatma saatini şu anki kareye sabitler (başlat / hız değişimi)."""
        if self.comparison is not None:
            self._play_t0 = float(self.comparison.t[self.slider.value()])
        self._clock.restart()

    def frame_at(self, elapsed_s: float) -> int:
        """Başlangıçtan elapsed_s gerçek saniye sonra gösterilecek kare: CSV zaman damgalarına göre
        (örnek aralıkları düzensiz olsa da) t = t0 + hız × geçen süre olan son satır."""
        t = self.comparison.t
        target = self._play_t0 + elapsed_s * self._speed_factor()
        return int(min(max(np.searchsorted(t, target, side="right") - 1, 0), len(t) - 1))

    def _advance(self):
        comp = self.comparison
        if comp is None or len(comp.t) < 2:
            return
        v = self.frame_at(self._clock.elapsed() / 1000.0)
        if v >= self.slider.maximum():
            v = self.slider.maximum()
            self.toggle_play()
        if v != self.slider.value():
            self.slider.setValue(v)

    def _show_frame(self, i: int):
        comp = self.comparison
        if comp is None or i >= len(comp.t):
            return
        ti = float(comp.t[i])
        if self.anim_src.currentText() == "Simulation":
            x = float(np.interp(ti, comp.sim.t, comp.sim.x))
            th = float(np.interp(ti, comp.sim.t, comp.sim.th))
        else:
            x = float(comp.x[i])
            th = float(comp.th[i])
        self.view.set_state(x, th, comp.x_ref)
        self.plot_stack.set_cursor(ti)
