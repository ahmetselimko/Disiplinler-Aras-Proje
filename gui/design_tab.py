"""Model parametreleri + LQR tasarım sekmesi."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PyQt5 import QtWidgets

from pendulum_lab.analysis.linear import StateSpace
from pendulum_lab.control.lqr import design_lqi, design_lqr
from pendulum_lab.control.swingup import EnergySwingUp
from pendulum_lab.export import write_gains_header
from pendulum_lab.model.motor import max_cart_force, max_cart_speed
from pendulum_lab.model.params import (INPUT_MODES, MotorParams, PendulumParams, load_params,
                                       pendulum_from_geometry, save_params)

from .widgets import mono_font, push_with_confirm, spin

PARAM_FIELDS = [  # field, label, unit, min, max, decimals
    ("M", "Cart mass M", "kg", 0.01, 50, 3),
    ("m", "Pendulum mass m", "kg", 0.001, 10, 4),
    ("l", "Pivot → CoM distance l", "m", 0.01, 3, 4),
    ("I", "Inertia about CoM I", "kg·m²", 0, 1, 6),
    ("b", "Cart viscous friction b", "N·s/m", 0, 200, 4),
    ("c", "Pivot viscous friction c", "N·m·s/rad", 0, 1, 5),
    ("c_coulomb", "Pivot Coulomb friction T_piv", "N·m", 0, 1, 5),
    ("g", "Gravity g", "m/s²", 1, 20, 3),
    ("rail_half", "Rail half-length", "m", 0.05, 5, 3),
    ("u_max", "Input limit u_max", "", 0.1, 48, 2),   # protocol: set_param u_max 0–48 V
]
MOTOR_FIELDS = [
    ("R", "Winding resistance R", "Ω", 0.01, 100, 3),
    ("Kt", "Torque constant Kt", "N·m/A", 1e-5, 5, 5),
    ("Ke", "Back-EMF constant Ke", "V·s/rad", 1e-5, 5, 5),
    ("gear", "Gear ratio", "", 1, 1000, 1),
    ("r_pulley", "Pulley radius", "m", 0.001, 0.2, 5),
    ("V_max", "Supply voltage", "V", 1, 60, 2),
    ("J_rotor", "Rotor inertia (motor shaft)", "kg·m²", 0, 1e-2, 8),
    ("T_f", "Coulomb friction torque T_f (shaft)", "N·m", 0, 0.1, 6),
    ("B_m", "Viscous friction B_m (motor shaft)", "N·m·s/rad", 0, 1e-2, 8),
]

PRESET_PROFILES = [
    ("params_gercek_rig.json", "Real Rig (Measured, Dec 2026)"),
    ("params.json", "Design (+20 g — default)"),
    ("params_ucsuz.json", "Design (No tip mass)"),
    ("params_50g.json", "Design (+50 g)"),
    ("params_mekatronik_tasarim.json", "Mechatronics Report (Full)"),
]


# Qt'nin kendi diyaloğu: Windows'un yerel diyaloğunda tuş olayları Qt'ye ulaşmaz ve Esc acil stop'u çalışmaz
NO_NATIVE = QtWidgets.QFileDialog.DontUseNativeDialog


def _fmt(a) -> str:
    return np.array2string(np.asarray(a), precision=4, suppress_small=True, max_line_width=110)


class DesignTab(QtWidgets.QWidget):
    def __init__(self, state, parent=None):
        super().__init__(parent)
        self.state = state
        root = QtWidgets.QHBoxLayout(self)

        # ------------------------------------------------ sol: girişler (kaydırılabilir)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        left_w = QtWidgets.QWidget()
        left = QtWidgets.QVBoxLayout(left_w)
        scroll.setWidget(left_w)
        scroll.setMinimumWidth(400)
        root.addWidget(scroll, 0)

        p = state.p
        self._extra_L_rod = p.L_rod
        self._extra_encoder_m_per_tick = p.encoder_m_per_tick
        self._extra_note = p.note

        g_prof = QtWidgets.QGroupBox("Preset parameter profile (one-click load)")
        prof_l = QtWidgets.QHBoxLayout(g_prof)
        prof_l.setContentsMargins(6, 4, 6, 4)
        self.w_profile = QtWidgets.QComboBox()
        self.w_profile.setToolTip(
            "Select a preset parameter profile from config/ and click Load Profile.\n"
            "'Real Rig (Measured, Dec 2026)' loads the physical rig measurements."
        )
        cfg_dir = state.params_path.parent
        for fname, label in PRESET_PROFILES:
            fpath = cfg_dir / fname
            if fpath.exists():
                self.w_profile.addItem(label, str(fpath))
        cur_idx = self.w_profile.findData(str(state.params_path))
        if cur_idx >= 0:
            self.w_profile.setCurrentIndex(cur_idx)
        self.b_load_profile = QtWidgets.QPushButton("Load Profile")
        prof_l.addWidget(self.w_profile, 1)
        prof_l.addWidget(self.b_load_profile)
        left.addWidget(g_prof)

        g_par = QtWidgets.QGroupBox("Physical parameters (mechatronics team)")
        f = QtWidgets.QFormLayout(g_par)
        self.w_par = {}
        # Kutular değeri ondalık sayısına yuvarlar; kullanıcı değiştirmediyse dosyadaki TAM değer korunur
        # (ör. r_pulley 0.009549 → 0.00955 olup K ve gains.h'i sessizce değiştirmesin)
        self._exact: dict = {}       # kutu → dosyadan/durumdan gelen tam değer
        self._shown: dict = {}       # kutu → o tam değer yazıldığında kutunun gösterdiği değer
        for key, label, unit, lo, hi, dec in PARAM_FIELDS:
            self.w_par[key] = spin(getattr(p, key), lo, hi, dec, suffix=unit)
            self._exact[self.w_par[key]] = float(getattr(p, key))
            self._shown[self.w_par[key]] = self.w_par[key].value()
            f.addRow(label, self.w_par[key])
        self.w_mode = QtWidgets.QComboBox()
        self.w_mode.addItems(INPUT_MODES)
        self.w_mode.setCurrentText(p.input_mode)
        self.w_mode.setToolTip("voltage: DC motor (BTS7960)  ·  force: ideal force  ·  acceleration: stepper motor")
        f.addRow("Input mode", self.w_mode)
        self.w_measured = QtWidgets.QCheckBox("Measured real values (not placeholder)")
        self.w_measured.setChecked(not p.placeholder)
        self.w_measured.setToolTip("When unchecked, K is not auto-sent to real hardware without confirmation "
                                   "and gains.h emits a compiler warning")
        f.addRow(self.w_measured)
        left.addWidget(g_par)

        g_mot = QtWidgets.QGroupBox("DC motor (input mode = voltage)")
        f = QtWidgets.QFormLayout(g_mot)
        self.w_mot = {}
        for key, label, unit, lo, hi, dec in MOTOR_FIELDS:
            self.w_mot[key] = spin(getattr(p.motor, key), lo, hi, dec, suffix=unit)
            self._exact[self.w_mot[key]] = float(getattr(p.motor, key))
            self._shown[self.w_mot[key]] = self.w_mot[key].value()
            f.addRow(label, self.w_mot[key])
        left.addWidget(g_mot)

        g_geo = QtWidgets.QGroupBox("Geometry calculator (sphere vs cube)")
        f = QtWidgets.QFormLayout(g_geo)
        self.g_rod_m = spin(0.05, 0, 5, 4, suffix="kg")
        self.g_rod_l = spin(0.40, 0.01, 3, 3, suffix="m")
        self.g_bob_m = spin(0.15, 0, 5, 4, suffix="kg")
        self.g_shape = QtWidgets.QComboBox()
        self.g_shape.addItems(["sphere", "cube", "point"])
        self.g_size = spin(0.025, 0, 0.5, 4, suffix="m")
        self.g_size.setToolTip("sphere: radius, cube: side length")
        self.g_btn = QtWidgets.QPushButton("Compute → fill m, l, I fields")
        f.addRow("Rod mass", self.g_rod_m)
        f.addRow("Rod length", self.g_rod_l)
        f.addRow("Tip mass (bob)", self.g_bob_m)
        f.addRow("Tip mass shape", self.g_shape)
        f.addRow("Radius / side", self.g_size)
        f.addRow(self.g_btn)
        left.addWidget(g_geo)

        g_lqr = QtWidgets.QGroupBox("LQR weights  ·  J = ∫ (sᵀQs + Ru²) dt")
        f = QtWidgets.QFormLayout(g_lqr)
        names = ["Q[x]  position", "Q[ẋ]  velocity", "Q[θ]  angle", "Q[θ̇]  angular vel"]
        self.w_Q = [spin(q, 0, 1e6, 3) for q in state.Q]
        for n, w in zip(names, self.w_Q):
            f.addRow(n, w)
        self.w_R = spin(state.R, 1e-6, 1e6, 4)
        f.addRow("R  (input penalty)", self.w_R)
        self.w_Ts = spin(state.Ts * 1000, 1, 20, 0, 1, "ms")   # firmware 1 ms FreeRTOS tikiyle çalışır
        f.addRow("ESP32 control period Ts", self.w_Ts)
        # LQI: araba konum hatasının integrali (Coulomb sürtünmesinin dengedeki limit çevrimini küçültür)
        self.w_lqi = QtWidgets.QCheckBox("Integral action (LQI) — cart position")
        self.w_lqi.setChecked(state.lqi_enabled)
        self.w_lqi.setToolTip("Off: pure LQR (default). On: designs K and Ki jointly on augmented state "
                              "[x, ẋ, θ, θ̇, ∫(x−x_ref)]. K is not sent unless device reports LQI support.")
        f.addRow(self.w_lqi)
        self.w_qi = spin(state.q_i, 1e-3, 1e5, 3)
        self.w_qi.setToolTip("Q weight on ∫(x − x_ref). Larger values close cart offset faster but increase "
                             "overshoot on disturbances; very large values destabilize friction systems")
        f.addRow("q_i  integral weight", self.w_qi)
        self.w_lqi_ulim = spin(state.lqi_ulim, 0, 24, 2, suffix="V")
        self.w_lqi_ulim.setToolTip("Anti-windup clamp on |Ki·z|. Should exceed breakaway friction voltage")
        f.addRow("Integral clamp |Ki·z|", self.w_lqi_ulim)
        self.w_qi.setEnabled(state.lqi_enabled)
        self.w_lqi_ulim.setEnabled(state.lqi_enabled)
        self.w_lqi.toggled.connect(self.w_qi.setEnabled)
        self.w_lqi.toggled.connect(self.w_lqi_ulim.setEnabled)
        left.addWidget(g_lqr)

        g_su = QtWidgets.QGroupBox("Swing-up & switching")
        f = QtWidgets.QFormLayout(g_su)
        su = state.swingup
        self.w_su = {
            "k_E": spin(su.k_E, 0, 1e4, 2), "a_max": spin(su.a_max, 0, 50, 2, suffix="m/s²"),
            "k_x": spin(su.k_x, 0, 1e3, 2), "k_v": spin(su.k_v, 0, 1e3, 2),
            "E_ratio": spin(su.E_ratio, 0.5, 1.5, 3, 0.01),
        }
        self.w_su["E_ratio"].setToolTip("Target energy / upright potential energy (2mgl from bottom). "
                                        "1 = exact upright rest; >1 arrives at top with extra speed")
        su_labels = {"E_ratio": "Target energy ratio"}
        for k, w in self.w_su.items():
            f.addRow(su_labels.get(k, k), w)
        self.w_catch = spin(state.catch_deg, 1, 45, 1, suffix="°")
        self.w_release = spin(state.release_deg, 2, 90, 1, suffix="°")
        self.w_catch_dth = spin(state.catch_dth, 0.5, 50, 2, 0.5, "rad/s")
        self.w_catch_x = spin(state.catch_x, 0.01, 1.0, 3, 0.01, "m")
        self.w_catch_dx = spin(state.catch_dx, 0.01, 5.0, 2, 0.1, "m/s")
        self.w_catch_x.setToolTip("LQR does not engage while cart is outside this position window")
        self.w_catch_dx.setToolTip("LQR does not engage while cart speed exceeds this threshold")
        f.addRow("LQR catch: angle |θ| <", self.w_catch)
        f.addRow("  and angular vel <", self.w_catch_dth)
        f.addRow("  and cart pos |x| <", self.w_catch_x)
        f.addRow("  and cart vel <", self.w_catch_dx)
        f.addRow("LQR release |θ| >", self.w_release)
        left.addWidget(g_su)

        bl = QtWidgets.QGridLayout()
        self.b_calc = QtWidgets.QPushButton("Compute K")
        self.b_calc.setStyleSheet("QPushButton{font-weight:bold;padding:6px}")
        self.b_send = QtWidgets.QPushButton("Send to Device")
        self.b_export = QtWidgets.QPushButton("Export gains.h")
        self.b_load = QtWidgets.QPushButton("Load Parameters…")
        self.b_save = QtWidgets.QPushButton("Save Parameters…")
        bl.addWidget(self.b_calc, 0, 0, 1, 2)
        bl.addWidget(self.b_send, 1, 0)
        bl.addWidget(self.b_export, 1, 1)
        bl.addWidget(self.b_load, 2, 0)
        bl.addWidget(self.b_save, 2, 1)
        left.addLayout(bl)
        left.addStretch(1)

        # ------------------------------------------------ sağ: sonuçlar
        right = QtWidgets.QVBoxLayout()
        root.addLayout(right, 1)
        self.report = QtWidgets.QPlainTextEdit()
        self.report.setReadOnly(True)
        self.report.setFont(mono_font())
        right.addWidget(self.report, 3)
        self.pz = pg.PlotWidget(title="Pole-zero map (s-plane):  × open-loop   ● closed-loop (LQR)")
        self.pz.showGrid(x=True, y=True, alpha=0.3)
        self.pz.setLabel("bottom", "Re")
        self.pz.setLabel("left", "Im")
        self.pz.getAxis("left").enableAutoSIPrefix(False)
        self.pz.addItem(pg.InfiniteLine(angle=90, pos=0, pen=pg.mkPen("#7f8c8d")))
        self.pz.addItem(pg.InfiniteLine(angle=0, pos=0, pen=pg.mkPen("#7f8c8d")))
        self.ol = pg.ScatterPlotItem(symbol="x", size=14, pen=pg.mkPen("#c0392b", width=2))
        self.cl = pg.ScatterPlotItem(symbol="o", size=10, brush=pg.mkBrush("#2980b9"))
        self.pz.addItem(self.ol)
        self.pz.addItem(self.cl)
        right.addWidget(self.pz, 2)

        self.b_calc.clicked.connect(self.calculate)
        self.b_load_profile.clicked.connect(self.load_selected_profile)
        self.w_measured.toggled.connect(self._on_measured)
        self.b_send.clicked.connect(self.send)
        self.b_export.clicked.connect(self.export)
        self.b_load.clicked.connect(self.load)
        self.b_save.clicked.connect(self.save)
        self.g_btn.clicked.connect(self.apply_geometry)
        state.connection_changed.connect(self._on_conn)
        state.params_replaced.connect(self._on_params_replaced)
        self.b_send.setEnabled(False)
        self._remember_motor()                   # açılıştaki hesap başarısız olsa da sürtünme senkronu çalışsın
        self.calculate()

    # ------------------------------------------------------------ girişler → durum
    def _val(self, w) -> float:
        """Kutunun değeri; kutu hâlâ tam değer yazıldığında GÖSTERDİĞİ (Qt'nin yuvarladığı) değerdeyse tam değer.
        Qt'nin kendi yuvarlaması kullanıldığı için 0.0625 gibi tam ortadaki değerlerde de doğru çalışır."""
        exact = self._exact.get(w)
        # aralık dışı tam değer kullanılmaz: kutu onu sınıra kırpmıştır, görünen ile kullanılan aynı olmalı
        if exact is not None and w.minimum() <= exact <= w.maximum() and w.value() == self._shown.get(w):
            return exact
        return w.value()

    def _set(self, w, value: float):
        w.setValue(value)
        self._exact[w] = float(value)
        self._shown[w] = w.value()

    def _on_measured(self, checked: bool):
        """'Ölçülmüş' kutusu. Güvenli yön hemen uygulanır: işaret kaldırılınca durum, hesap başarısız olsa da
        yer tutucu olur (K gerçek karta onaysız gitmesin). İşaretlenip hesap başarısız olursa kutu geri alınır."""
        if not checked:
            self.state.p.placeholder = True
        if not self.calculate() and checked:
            self.w_measured.blockSignals(True)
            self.w_measured.setChecked(False)
            self.w_measured.blockSignals(False)

    def _on_params_replaced(self):
        """Parametreler dışarıdan değişti (sürtünme ölçümü T_f'yi yazdı). Yalnız değişen motor değerleri kutulara
        yazılır; Tasarım'da kaydedilmemiş Q/R/swing-up/geçiş düzenlemeleri UYGULANMAZ (cihaza giden K değişmesin)."""
        st = self.state
        synced = getattr(self, "_motor_synced", {})
        for k, w in self.w_mot.items():
            # yalnız DURUMDA değişen alan (son uygulanan/eşitlenen değere göre); kutudaki kaydedilmemiş
            # düzenleme (K Hesapla'dan SONRA yapılmış olsa da) korunur
            new = getattr(st.p.motor, k)
            if abs(new - synced.get(k, new)) > 1e-15:
                self._set(w, new)
        self._remember_motor()
        st.compute_gains()

    def _remember_motor(self):
        """Durumdaki (uygulanmış) motor değerlerinin kopyası; dışarıdan gelen değişikliği ayırt etmek için."""
        self._motor_synced = {k: getattr(self.state.p.motor, k) for k in self.w_mot}

    def _on_conn(self, connected: bool):
        self.b_send.setEnabled(connected and not self.state.is_rig_csv)

    def _params_from_widgets(self) -> PendulumParams:
        motor = MotorParams(**{k: self._val(w) for k, w in self.w_mot.items()})
        vals = {k: self._val(w) for k, w in self.w_par.items()}
        l_rod = self._extra_L_rod
        if l_rod is not None and vals["l"] > l_rod + 1e-9:
            # Kullanıcı l değerini eski görsel çubuk boyundan büyük girdiyse eski L_rod geçersizdir
            l_rod = None
            self._extra_L_rod = None
        return PendulumParams(
            **vals,
            input_mode=self.w_mode.currentText(),
            motor=motor,
            note=self._extra_note,
            placeholder=not self.w_measured.isChecked(),
            L_rod=l_rod,
            encoder_m_per_tick=self._extra_encoder_m_per_tick,
        )

    def _params_to_widgets(self, p: PendulumParams):
        self._extra_L_rod = p.L_rod
        self._extra_encoder_m_per_tick = p.encoder_m_per_tick
        self._extra_note = p.note
        for k, w in self.w_par.items():
            self._set(w, getattr(p, k))
        for k, w in self.w_mot.items():
            self._set(w, getattr(p.motor, k))
        self.w_mode.setCurrentText(p.input_mode)
        self.w_measured.blockSignals(True)
        self.w_measured.setChecked(not p.placeholder)
        self.w_measured.blockSignals(False)

    def apply_geometry(self):
        rod_l = self.g_rod_l.value()
        m, l, I = pendulum_from_geometry(self.g_rod_m.value(), rod_l, self.g_bob_m.value(),
                                         self.g_shape.currentText(), self.g_size.value())
        self._extra_L_rod = rod_l
        self._extra_note = f"Derived from geometry calculator ({self.g_shape.currentText()}, L={rod_l:.3f} m)"
        self._set(self.w_par["m"], m)          # hesaplanan TAM değerler (kutu yuvarlasa da)
        self._set(self.w_par["l"], l)
        self._set(self.w_par["I"], I)
        self.state.log.emit(f"Geometry: m={m:.4f} kg, l={l:.4f} m, I={I:.6f} kg·m², L_rod={rod_l:.3f} m ({self.g_shape.currentText()})")
        self.calculate()

    def calculate(self):
        st = self.state
        try:
            p = self._params_from_widgets()
            if self.w_release.value() <= self.w_catch.value():
                raise ValueError("Release angle must be greater than catch angle (hysteresis).")
            Q = [w.value() for w in self.w_Q]
            R, Ts = self.w_R.value(), self.w_Ts.value() / 1000
            Kc, _, evc = design_lqr(p, Q, [[R]])
            lqi, q_i = self.w_lqi.isChecked(), self.w_qi.value()
            if lqi:
                Kd, Ki, _, evd = design_lqi(p, Q, [[R]], q_i, Ts)
            else:
                (Kd, _, evd), Ki = design_lqr(p, Q, [[R]], Ts=Ts), 0.0
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Design error", str(e))
            return False
        st.p, st.Q, st.R, st.Ts = p, Q, R, Ts
        st.swingup = EnergySwingUp(**{k: w.value() for k, w in self.w_su.items()})
        st.catch_deg, st.release_deg = self.w_catch.value(), self.w_release.value()
        st.catch_dth, st.catch_x, st.catch_dx = self.w_catch_dth.value(), self.w_catch_x.value(), self.w_catch_dx.value()
        st.K, st.cl_poles = Kd.ravel(), evd
        st.lqi_enabled, st.q_i, st.Ki, st.lqi_ulim = lqi, q_i, float(Ki), self.w_lqi_ulim.value()
        self._remember_motor()
        st.params_changed.emit()
        st.gains_changed.emit()

        ss = StateSpace.from_params(p)
        ol = ss.poles()
        lines = [
            f"Input mode: {p.input_mode}    J = I + m l² = {p.J:.6f} kg·m²    ω_n = {p.omega_n:.2f} rad/s",
        ]
        if p.placeholder:
            lines.insert(0, "WARNING: PLACEHOLDER parameters — K is for simulation only; do not upload to "
                            "real hardware without measured values.")
        if p.input_mode == "voltage":
            lines.append(f"Motor: α = {p.motor.alpha:.3f} N/V, β = {p.motor.beta:.3f} N·s/m, "
                         f"max cart speed ≈ {max_cart_speed(p):.2f} m/s, stall force ≈ {max_cart_force(p):.1f} N")
            if p.motor.T_f or p.motor.B_m:
                lines.append(f"Motor friction at cart: Coulomb F_c = T_f·N/r = {p.F_coulomb:.3f} N "
                             f"(omitted in LQR), viscous B_m·N²/r² = {p.motor.viscous_cart:.3f} N·s/m (added to b)")
        if p.c_coulomb > 0:
            lines.append(f"Pivot Coulomb friction: T_piv = {p.c_coulomb:.4f} N·m (active in sim, omitted in LQR)")
        if p.L_rod is not None or p.encoder_m_per_tick is not None:
            extras = []
            if p.L_rod is not None:
                extras.append(f"visual rod length L_rod = {p.L_rod:.3f} m (CoM l = {p.l:.3f} m)")
            if p.encoder_m_per_tick is not None:
                extras.append(f"measured encoder scale = {p.encoder_m_per_tick * 1e6:.3f} µm/tick")
            lines.append("Real rig extensions: " + " · ".join(extras))
        lines += [
            "", "A =", _fmt(ss.A), "", "B =", _fmt(ss.B.ravel()), "",
            f"Open-loop poles: {_fmt(ol)}",
            f"  → {'UNSTABLE (expected: inverted pendulum falls)' if np.any(ol.real > 1e-9) else 'stable'}",
            f"Controllability: rank {np.linalg.matrix_rank(ss.ctrb())}/4    "
            f"Observability (measuring x, θ): rank {np.linalg.matrix_rank(ss.obsv())}/4",
            "", f"Continuous LQR  K = {_fmt(Kc.ravel())}",
            f"Closed-loop poles: {_fmt(evc)}",
            "", f"Discrete {'LQI' if lqi else 'LQR'} (Ts = {Ts * 1000:.2f} ms)  K = {_fmt(Kd.ravel())}"
                + (f"  Ki = {Ki:.4f}" if lqi else "") + "   ← uploaded to ESP32",
            f"|z| = {_fmt(np.abs(evd))}  → {'stable' if np.all(np.abs(evd) < 1) else 'UNSTABLE'}",
            "", "Control law: u = −(K0·(x−x_ref) + K1·ẋ + K2·θ + K3·θ̇)"
                + ("  − Ki·z,  z = Σ Ts·(x − x_ref)  (|Ki·z| ≤ clamp; z = 0 on BALANCE entry)" if lqi else ""),
        ]
        if p.input_mode == "voltage" and max_cart_speed(p) < 0.8:
            lines.append("WARNING: max cart speed is low (<0.8 m/s); review gear ratio / pulley for swing-up.")
        self.report.setPlainText("\n".join(lines))
        self.ol.setData(ol.real, ol.imag)
        self.cl.setData(evc.real, evc.imag)
        return True

    # ------------------------------------------------------------ dosya / cihaz
    def send(self):
        if not self.calculate():   # tasarım hatası: eski K/ayarlar gönderilmesin
            return
        push_with_confirm(self, self.state)

    def export(self):
        if not self.calculate():
            return
        st = self.state
        if st.params_fallback:
            QtWidgets.QMessageBox.warning(self, "gains.h not exported",
                                          "Parameter file could not be loaded; generic fallback defaults are active. "
                                          "Load a parameter file first.")
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save gains.h", str(st.base_dir / "firmware" / "esp32_pendulum" / "gains.h"), "C header (*.h)", options=NO_NATIVE)
        if path:
            try:
                write_gains_header(path, st.p, st.K, st.Ts, Q=st.Q, R=st.R, swingup=st.swingup,
                                   catch_deg=st.catch_deg, release_deg=st.release_deg,
                                   catch_dth=st.catch_dth, catch_x=st.catch_x, catch_dx=st.catch_dx,
                                   Ki=st.Ki, lqi_ulim=st.lqi_ulim)
            except (OSError, ValueError) as e:  # yazma izni yok / Ts aralık dışı
                QtWidgets.QMessageBox.warning(self, "Could not write gains.h", str(e))
                return
            st.log.emit(f"Exported gains.h: {path}")

    def load_from_path(self, path: str | Path) -> bool:
        try:
            loaded = load_params(path)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Load failed", str(e))
            return False
        self._params_to_widgets(loaded)
        self.state.clear_params_fallback()       # gerçek bir parametre dosyası okundu
        ok = self.calculate()
        if ok:
            self.state.log.emit(f"Loaded parameter file: {Path(path).name}")
        return ok

    def load_selected_profile(self):
        path = self.w_profile.currentData()
        if path:
            self.load_from_path(path)

    def load(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load parameter file", str(self.state.params_path.parent),
                                                        "JSON (*.json)", options=NO_NATIVE)
        if path:
            self.load_from_path(path)

    def save(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save parameters", str(self.state.params_path),
                                                        "JSON (*.json)", options=NO_NATIVE)
        if path:
            if not self.calculate():
                return
            try:
                save_params(self.state.p, path)
            except OSError as e:
                QtWidgets.QMessageBox.warning(self, "Save failed", str(e))
                return
            # kaydetmek bayrağı KALDIRMAZ: genel varsayılanlar kaydedilmiş olabilir (yalnız Yükle kaldırır)
            self.state.log.emit(f"Saved parameters: {path}")
