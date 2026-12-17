"""Çevrimdışı analiz: lineer olmayan simülasyon (+animasyon), basamak yanıtı, kök eğrisi."""

from __future__ import annotations

import copy
import math

import numpy as np
import pyqtgraph as pg
from PyQt5 import QtCore, QtWidgets

from pendulum_lab.analysis.linear import StateSpace, rlocus, step_info
from pendulum_lab.analysis.summary import compute_trial_summary
from pendulum_lab.control.lqr import design_lqr
from pendulum_lab.control.supervisor import MODE_CODES, Mode, Supervisor
from pendulum_lab.sim.matlab_compat import (MATLAB_DT, MATLAB_F_MAX, MATLAB_Q, MATLAB_R, MATLAB_RAIL_LIMIT,
                                            force_model,
                                            matlab_reference_params,
                                            simulate_matlab_compatible)
from pendulum_lab.sim.simulator import SensorModel, simulate_closed_loop

from .plot_registry import PlotFrame, PlotStack, default_plot_specs
from .widgets import PendulumView, mono_font, spin


def pulse_disturbance(t_start: float, force: float, duration: float):
    """t_start anından itibaren duration saniye boyunca force [N] uygulayan bozucu; force = 0 ise None."""
    if not force:
        return None
    return lambda t: force if t_start <= t < t_start + duration else 0.0


class AnalysisTab(QtWidgets.QTabWidget):
    def __init__(self, state, parent=None):
        super().__init__(parent)
        self.state = state
        self.addTab(SimulationPage(state), "Nonlinear Simulation")
        self.addTab(StepPage(state), "Step Response")
        self.addTab(RootLocusPage(state), "Root Locus (rlocus)")



def dth_rmse_lines(r, gyro_mix) -> list[str]:
    """θ̇ kestirimlerinin gerçek θ̇'ye göre RMSE'si (yalnız AS5600 türevi / jiroskop karışımı / Kalman), yan yana.
    Kalman yalnız etkin olduğu adımlarda; karşılaştırma adil olsun diye diğerleri de o adımlarda ayrıca verilir."""
    if r.dth_diff is None:
        return []
    true = r.s[:, 3]

    def rmse(est, mask):
        e = est[mask] - true[mask]
        return float(np.sqrt(np.mean(e ** 2))) if mask.any() else float("nan")
    allm = np.isfinite(r.dth_diff)
    kfm = np.isfinite(r.dth_kf)
    kf = kfm.any()                               # Kalman kapalıysa (ya da hiç etkin olmadıysa) o sütun yazılmaz

    def pair(est):
        return f"{rmse(est, allm):.3f}" + (f" | {rmse(est, kfm):.3f}" if kf else "")
    head = "θ̇ RMSE [rad/s] (full run | Kalman region):" if kf else "θ̇ RMSE [rad/s] (full run):"
    cells = [f"AS5600 diff {pair(r.dth_diff)}"]
    if r.gy is not None:
        cells.append(f"mix γ={gyro_mix:.2f} {pair(r.dth_mix)}")
        cells.append(f"gyro only {rmse(r.gy, allm):.3f}")
    if kf:
        cells.append(f"Kalman — | {rmse(r.dth_kf, kfm):.3f}")
    return [head, "  " + " · ".join(cells)]


class SimulationPage(QtWidgets.QWidget):
    def __init__(self, state):
        super().__init__()
        self.state = state
        self.result = None
        root = QtWidgets.QHBoxLayout(self)

        form_w = QtWidgets.QWidget()
        form_w.setMaximumWidth(330)
        f = QtWidgets.QFormLayout(form_w)
        self.th0 = spin(180.0, -180, 180, 1, 1, "°")
        self.th0.setToolTip("0 = upright, + = leaning left, 180 = hanging down")
        self.x0 = spin(0.0, -0.3, 0.3, 3, 0.01, "m")
        self.dx0 = spin(0.0, -2.0, 2.0, 3, 0.05, "m/s")
        self.dx0.setToolTip("Initial cart velocity ẋ₀")
        self.dth0 = spin(0.0, -1000.0, 1000.0, 1, 10.0, "°/s")
        self.dth0.setToolTip("Initial pendulum angular velocity θ̇₀ (+ = toward left)")
        self.T = spin(15.0, 0.5, 120, 1, 1, "s")
        self.real_cb = QtWidgets.QCheckBox("Realistic sensor (12-bit AS5600, encoder, filtered diff)")
        self.real_cb.setChecked(True)
        self.kalman_cb = QtWidgets.QCheckBox("Kalman filter velocity estimator")
        self.kalman_cb.setChecked(True)
        # MPU6050 (#50 Aşama 5; mekatronik raporunun "sensör füzyonu karşılaştırma" amacı)
        self.gyro_cb = QtWidgets.QCheckBox("Gyroscope (MPU6050)")
        self.gyro_cb.setToolTip("Adds MPU6050 gyro to realistic sensor: ~0.005 °/s/√Hz noise, bias removed, ±2000 °/s limit")
        self.gyro_mix = spin(0.5, 0.0, 1.0, 2, 0.05)
        self.gyro_mix.setToolTip("Mix γ: θ̇ = γ·gyro + (1 − γ)·AS5600 diff (outside Kalman region)")
        self.noise = spin(0.05, 0, 5, 3, 0.01, "°")
        self.delay = QtWidgets.QSpinBox()
        self.delay.setRange(0, 20)
        self.delay.setSuffix(" steps")
        self.swing_cb = QtWidgets.QCheckBox("Swing-up enabled")
        self.swing_cb.setChecked(True)
        self.dist_t = spin(0.0, 0, 120, 2, 0.5, "s")
        self.dist_F = spin(0.0, -20, 20, 2, 0.5, "N")
        self.dist_dur = spin(50.0, 1, 2000, 0, 10, "ms")
        self.dist_dur.setToolTip("Duration of disturbance force pulse")
        self.dist_at = QtWidgets.QComboBox()
        self.dist_at.addItem("on pole", "pole")
        self.dist_at.addItem("on cart", "cart")
        self.dist_at.setToolTip("on pole: horizontal force at pendulum CoM\n"
                                "on cart: horizontal force on cart (same as MATLAB 'Apply push'; "
                                "always cart in MATLAB-compatible mode)")
        self.mismatch = spin(0.0, -50, 50, 0, 5, "%")
        self.mismatch.setToolTip("Plant m and l perturbation relative to controller design model")
        self.matlab_cb = QtWidgets.QCheckBox("MATLAB-compatible (cart_pendulum_application.m)")
        self.matlab_cb.setToolTip(
            "Matches the mechatronics MATLAB script: continuous-time LQR, force input (no motor),\n"
            f"ideal sensor, RK4 dt = {MATLAB_DT * 1000:g} ms; stops if |x| ≥ {MATLAB_RAIL_LIMIT:g} m or |θ| ≥ 90°. No swing-up.")
        self.matlab_ref_cb = QtWidgets.QCheckBox("Use MATLAB reference settings (params, Q, R)")
        self.matlab_ref_cb.setChecked(True)
        self.matlab_ref_cb.setEnabled(False)
        p_ref = matlab_reference_params()
        self.matlab_ref_cb.setToolTip(
            f"On: uses cart_pendulum_lqr.m values (M={p_ref.M:g}, m={p_ref.m:g}, l={p_ref.l:g}, I={p_ref.I:g}, "
            f"b={p_ref.b:g}; Q=diag(25, 4, 32.83, 1), R={MATLAB_R:g}, force limit ±{MATLAB_F_MAX:g} N).\n"
            "Off: uses project parameters and Design tab Q, R (force model, unconstrained).")
        self.run_btn = QtWidgets.QPushButton("▶ Simulate")
        self.run_btn.setStyleSheet("QPushButton{font-weight:bold;padding:6px}")
        f.addRow(self.matlab_cb)
        f.addRow(self.matlab_ref_cb)
        f.addRow("Initial θ₀", self.th0)
        f.addRow("Initial x₀", self.x0)
        f.addRow("Initial velocity ẋ₀", self.dx0)
        f.addRow("Initial ang. vel θ̇₀", self.dth0)
        f.addRow("Duration", self.T)
        f.addRow(self.real_cb)
        f.addRow(self.kalman_cb)
        gyro_row = QtWidgets.QHBoxLayout()
        gyro_row.addWidget(self.gyro_cb)
        gyro_row.addWidget(QtWidgets.QLabel("mix γ:"))
        gyro_row.addWidget(self.gyro_mix)
        gyro_row.addStretch(1)
        f.addRow(gyro_row)
        f.addRow("Angle noise (σ)", self.noise)
        f.addRow("Input delay", self.delay)
        f.addRow(self.swing_cb)
        f.addRow("Push time", self.dist_t)
        f.addRow("Push force", self.dist_F)
        f.addRow("Push duration", self.dist_dur)
        f.addRow("Push target", self.dist_at)
        f.addRow("Model mismatch", self.mismatch)
        f.addRow(self.run_btn)
        self.info = QtWidgets.QLabel("")
        self.info.setWordWrap(True)
        self.info.setFont(mono_font())
        f.addRow(self.info)
        root.addWidget(form_w)

        mid = QtWidgets.QVBoxLayout()
        root.addLayout(mid, 1)
        self.plot_stack = PlotStack(
            default_plot_specs("analysis"),
            x_label="t [s]",
            live_mode=False,
            with_cursor=True,
            tab_name="analysis",
        )
        self.glw = self.plot_stack.glw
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
        mid.addWidget(self.plot_stack)

        right = QtWidgets.QVBoxLayout()
        root.addLayout(right, 1)
        self.view = PendulumView(state.p.rail_half, state.p.visual_length, com_length=state.p.l)
        right.addWidget(self.view, 1)
        pl = QtWidgets.QHBoxLayout()
        self.play_btn = QtWidgets.QPushButton("▶ Play")
        self.speed = QtWidgets.QComboBox()
        self.speed.addItems(["0.25x", "0.5x", "1x", "2x"])
        self.speed.setCurrentText("1x")
        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        pl.addWidget(self.play_btn)
        pl.addWidget(self.speed)
        pl.addWidget(self.slider, 1)
        right.addLayout(pl)

        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(16)
        self.timer.timeout.connect(self._advance)
        self.run_btn.clicked.connect(self.run)
        self.matlab_cb.toggled.connect(self._on_matlab_toggled)
        self.play_btn.clicked.connect(self.toggle_play)
        self.slider.valueChanged.connect(self._show_frame)
        state.params_changed.connect(
            lambda: self.view.set_geometry(state.p.rail_half, state.p.visual_length, com_length=state.p.l)
        )

    def _on_matlab_toggled(self, on: bool):
        """Matlab denemesinde olmayan ayarları kapat; θ₀'ı Matlab'ın durma sınırının içine al.
        Dürtme açık kalır ama Matlab'daki "Apply push" gibi hep arabaya uygulanır."""
        for w in (self.real_cb, self.kalman_cb, self.gyro_cb, self.gyro_mix, self.noise, self.delay, self.swing_cb,
                  self.dist_at):
            w.setEnabled(not on)
        self.matlab_ref_cb.setEnabled(on)
        if on:
            self.dist_at.setCurrentIndex(self.dist_at.findData("cart"))
        if on and abs(self.th0.value()) >= 90:
            self.th0.setValue(10.0)

    def _run_matlab(self, mismatch: float):
        """Matlab uyumlu deneme: K, kuvvet girişli model için sürekli LQR ile (cart_pendulum_lqr.m gibi).

        Matlab ayarları seçiliyse model, Q ve R cart_pendulum_lqr.m'dekilerdir (sonuç Matlab'ınkiyle
        karşılaştırılabilir); değilse projenin parametreleri ve Tasarım sekmesindeki Q, R kullanılır.
        Dönüş: (sonuç, bilgi satırları, gerçek sistem parametreleri, kuvvet sınırı [N] veya None)."""
        st = self.state
        th0 = self.th0.value()
        if abs(th0) >= 90:
            QtWidgets.QMessageBox.warning(self, "Simulation",
                                          "In MATLAB-compatible mode |θ₀| must be < 90° (no swing-up).")
            return None, None, None, None
        if self.matlab_ref_cb.isChecked():
            design, Q, R, x_ref, f_max = matlab_reference_params(), MATLAB_Q, MATLAB_R, 0.0, MATLAB_F_MAX
            source = "MATLAB reference settings (cart_pendulum_lqr.m)"
        else:
            design, Q, R, x_ref, f_max = force_model(st.p), st.Q, st.R, st.x_ref, None
            source = "project parameters + Design tab Q, R (not MATLAB's K)"
        real = copy.deepcopy(design)
        real.m, real.l = real.m * mismatch, real.l * mismatch
        K, _, _ = design_lqr(design, Q, [[R]])
        K = K.ravel()
        s0 = [self.x0.value(), self.dx0.value(), math.radians(th0), math.radians(self.dth0.value())]
        dist = pulse_disturbance(self.dist_t.value(), self.dist_F.value(), self.dist_dur.value() / 1000)
        r = simulate_matlab_compatible(real, K, s0, self.T.value(), x_ref=x_ref, f_max=f_max,
                                       disturbance=dist)       # arabaya (Matlab'daki "Apply push")
        self._xref = x_ref                                     # simülasyon başarılıysa (eski sonuçla karışmasın)
        reason = {"time": "time elapsed", "rail": f"|x| ≥ {MATLAB_RAIL_LIMIT:g} m", "angle": "|θ| ≥ 90°"}[r.stop_reason]
        head = [f"MATLAB-compatible run — stop: {reason} (t = {r.t[-1]:.2f} s)",
                f"Settings: {source}",
                "K (θ +left, same sign as MATLAB) = [" + ", ".join(f"{v:.2f}" for v in K) + "]",
                "Input is force [N], " + (f"limited to ±{f_max:g} N." if f_max else "unconstrained.")]
        return r, head, real, f_max

    def run(self):
        st = self.state
        k = 1 + self.mismatch.value() / 100
        if self.matlab_cb.isChecked():
            try:
                r, head, real, f_max = self._run_matlab(k)
            except FloatingPointError as e:
                QtWidgets.QMessageBox.warning(self, "Simulation", str(e))
                return
            if r is not None:
                self._show_result(r, real, head, u_max=f_max or 1e6, rail_half=MATLAB_RAIL_LIMIT)
            return
        real = copy.deepcopy(st.p)
        real.m, real.l = real.m * k, real.l * k
        sup = Supervisor(st.p, st.K, swingup=copy.deepcopy(st.swingup), catch_deg=st.catch_deg,
                         catch_dth=st.catch_dth, catch_x=st.catch_x, catch_dx=st.catch_dx,
                         release_deg=st.release_deg, swingup_enabled=self.swing_cb.isChecked(),
                         Ki=st.Ki, lqi_ulim=st.lqi_ulim, Ts=st.Ts)   # LQI kapalıyken Ki = 0
        sup.x_ref = st.x_ref   # cihaza gönderilen hedef konumla aynı (Matlab dalı da kullanıyor)
        sup.start()
        use_gyro = self.real_cb.isChecked() and self.gyro_cb.isChecked()
        sensor = (SensorModel.for_params(st.p, th_noise_std=math.radians(self.noise.value()), gyro=use_gyro)
                  if self.real_cb.isChecked() else None)
        dist = pulse_disturbance(self.dist_t.value(), self.dist_F.value(), self.dist_dur.value() / 1000)
        s0 = [self.x0.value(), self.dx0.value(), math.radians(self.th0.value()), math.radians(self.dth0.value())]
        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        try:
            r = simulate_closed_loop(real, sup, s0,
                                     self.T.value(), dt=st.Ts, sensor=sensor, delay_steps=self.delay.value(),
                                     disturbance=dist, use_kalman=self.kalman_cb.isChecked(),
                                     disturbance_target=self.dist_at.currentData(),
                                     gyro_mix=self.gyro_mix.value() if use_gyro else 0.0)
        except FloatingPointError as e:
            QtWidgets.QMessageBox.warning(self, "Simulation", str(e))
            return
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        self._xref = st.x_ref                                  # simülasyon başarılıysa (eski sonuçla karışmasın)
        self._show_result(r, real, dth_rmse_lines(r, self.gyro_mix.value() if use_gyro else None),
                          u_max=st.p.u_max, rail_half=st.p.rail_half)

    @property
    def cursor(self):
        return self.plot_stack.cursors

    def _show_result(self, r, real, head_lines, u_max, rail_half):
        self.result = r
        codes = np.array([MODE_CODES.get(Mode(m), -1) if m else -1 for m in r.mode], dtype=float)
        frame = PlotFrame(
            t=r.t,
            x=r.x,
            dx=r.s[:, 1],
            th=r.th,
            dth=r.s[:, 3],
            u=r.u,
            mode=codes,
            params=real,
            gy=getattr(r, "gy", None),
            is_live=False,
            extra={
                "dth_diff": getattr(r, "dth_diff", None),
                "dth_used": getattr(r, "dth_used", None),
            },
        )
        self.plot_stack.update(frame)
        summary = compute_trial_summary(
            r.t, r.x, r.th, r.u, modes=r.mode,
            u_max=u_max, rail_half=rail_half
        )
        self.info.setText("\n".join(head_lines + summary.format_lines(rail_half=rail_half, u_max=u_max)))
        self.slider.setRange(0, len(r.t) - 1)
        self.slider.setValue(0)
        self._show_frame(0)

    def toggle_play(self):
        if self.result is None:
            return
        if self.timer.isActive():
            self.timer.stop()
            self.play_btn.setText("▶ Play")
        else:
            if self.slider.value() >= self.slider.maximum():
                self.slider.setValue(0)
            self.timer.start()
            self.play_btn.setText("❚❚ Pause")

    def _advance(self):
        r = self.result
        step = max(1, round(0.016 * float(self.speed.currentText()[:-1]) / (r.t[1] - r.t[0])))
        v = self.slider.value() + step
        if v >= self.slider.maximum():
            v = self.slider.maximum()
            self.toggle_play()
        self.slider.setValue(v)

    def _show_frame(self, i: int):
        r = self.result
        if r is None or i >= len(r.t):
            return
        self.view.set_state(r.s[i, 0], r.s[i, 2], getattr(self, "_xref", 0.0))
        self.plot_stack.set_cursor(float(r.t[i]))


class StepPage(QtWidgets.QWidget):
    def __init__(self, state):
        super().__init__()
        self.state = state
        lay = QtWidgets.QVBoxLayout(self)
        top = QtWidgets.QHBoxLayout()
        self.amp = spin(0.1, -0.3, 0.3, 3, 0.01, "m")
        self.T = spin(6.0, 0.5, 60, 1, 0.5, "s")
        self.btn = QtWidgets.QPushButton("Compute")
        for w in (QtWidgets.QLabel("Cart position reference step:"), self.amp, QtWidgets.QLabel("Duration:"),
                  self.T, self.btn):
            top.addWidget(w)
        top.addStretch(1)
        lay.addLayout(top)
        self.plot_x = pg.PlotWidget(title="x(t) — closed-loop (linearized, discrete LQR at Ts)")
        self.plot_th = pg.PlotWidget(title="θ(t) [°]")
        for pw in (self.plot_x, self.plot_th):
            pw.showGrid(x=True, y=True, alpha=0.3)
        self.plot_th.setXLink(self.plot_x)
        self.plot_th.setLabel("bottom", "t [s]")
        self.cx = self.plot_x.plot(pen=pg.mkPen("#16a085", width=2))
        self.cth = self.plot_th.plot(pen=pg.mkPen("#2980b9", width=2))
        lay.addWidget(self.plot_x)
        lay.addWidget(self.plot_th)
        self.info = QtWidgets.QLabel("")
        self.info.setFont(mono_font())
        lay.addWidget(self.info)
        self.btn.clicked.connect(self.compute)
        state.gains_changed.connect(self.compute)
        self.compute()

    def compute(self):
        st = self.state
        t, y = StateSpace.from_params(st.p).closed_loop_step_discrete(st.K, st.Ts, self.T.value(), self.amp.value(),
                                                                        Ki=st.Ki)   # LQI kapalıyken 0
        self.cx.setData(t, y[:, 0])
        self.cth.setData(t, np.degrees(y[:, 1]))
        i = step_info(t, y[:, 0])
        if "overshoot_pct" in i:
            self.info.setText(
                f"overshoot = {i['overshoot_pct']:.1f}%   undershoot = {i['undershoot_pct']:.1f}% "
                f"(cart moves opposite first: non-minimum phase)   rise = {i['rise_time']:.2f} s   "
                f"2% settling = {i['settling_time']:.2f} s   max|θ| = {np.degrees(np.abs(y[:, 1]).max()):.2f}°")


class RootLocusPage(QtWidgets.QWidget):
    def __init__(self, state):
        super().__init__()
        self.state = state
        lay = QtWidgets.QVBoxLayout(self)
        top = QtWidgets.QHBoxLayout()
        self.neg_cb = QtWidgets.QCheckBox("Negative gain (k < 0)")
        # u = −k·θ: θ sola + iken (#50) sola yatan sarkacı yakalamak için araba sola (u < 0) gitmeli → k > 0
        # sarkacı düzelten yöndür; varsayılan bu. Eski kuralda (θ sağa +) bu yön k < 0'dı.
        self.neg_cb.setChecked(False)
        self.btn = QtWidgets.QPushButton("Plot")
        top.addWidget(QtWidgets.QLabel("1 + k·G(s) = 0,  G(s) = θ(s)/u(s)  — proportional feedback on θ only"))
        top.addWidget(self.neg_cb)
        top.addWidget(self.btn)
        top.addStretch(1)
        lay.addLayout(top)
        self.pw = pg.PlotWidget()
        self.pw.showGrid(x=True, y=True, alpha=0.3)
        self.pw.setLabel("bottom", "Re")
        self.pw.setLabel("left", "Im")
        self.pw.addItem(pg.InfiniteLine(angle=90, pos=0, pen=pg.mkPen("#7f8c8d")))
        self.locus = pg.ScatterPlotItem(size=3, brush=pg.mkBrush("#2980b9"), pen=None)
        self.poles = pg.ScatterPlotItem(symbol="x", size=14, pen=pg.mkPen("#c0392b", width=2))
        self.zeros = pg.ScatterPlotItem(symbol="o", size=12, brush=None, pen=pg.mkPen("#27ae60", width=2))
        for it in (self.locus, self.poles, self.zeros):
            self.pw.addItem(it)
        lay.addWidget(self.pw)
        self.info = QtWidgets.QLabel("")
        self.info.setWordWrap(True)
        self.info.setFont(mono_font())
        lay.addWidget(self.info)
        self.btn.clicked.connect(self.compute)
        self.neg_cb.toggled.connect(self.compute)
        state.params_changed.connect(self.compute)
        self.compute()

    def compute(self):
        num, den = StateSpace.from_params(self.state.p).tf(output=1)
        sign = -1 if self.neg_cb.isChecked() else 1
        gains, roots = rlocus(num, den, sign * np.concatenate([[0], np.logspace(-3, 4, 600)]))
        rr = roots.ravel()
        self.locus.setData(rr.real, rr.imag)
        pz = np.roots(den)
        z = np.roots(num) if len(num) > 1 else np.array([])
        self.poles.setData(pz.real, pz.imag)
        self.zeros.setData(z.real, z.imag)
        stable_any = np.any(np.all(roots.real < 0, axis=1))
        self.info.setText(
            f"num = {np.array2string(num, precision=3)}   den = {np.array2string(den, precision=3)}\n"
            + ("A gain k in this direction moves all roots into the left half-plane." if stable_any else
               "No proportional gain k stabilizes all roots: the pole at s=0 (cart position) cannot be "
               "stabilized with θ-only feedback, so the cart drifts → full-state LQR (x, ẋ, θ, θ̇) is required."))
