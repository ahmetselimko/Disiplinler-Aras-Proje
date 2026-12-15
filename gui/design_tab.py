"""Model parametreleri + LQR tasarım sekmesi."""

from __future__ import annotations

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

PARAM_FIELDS = [  # alan, etiket, birim, min, max, ondalık
    ("M", "Araba kütlesi M", "kg", 0.01, 50, 3),
    ("m", "Sarkaç kütlesi m", "kg", 0.001, 10, 4),
    ("l", "Pivot → ağırlık merkezi l", "m", 0.01, 3, 4),
    ("I", "Ağırlık merkezi ataleti I", "kg·m²", 0, 1, 6),
    ("b", "Araba sürtünmesi b", "N·s/m", 0, 200, 4),
    ("c", "Pivot sürtünmesi c", "N·m·s/rad", 0, 1, 5),
    ("g", "Yerçekimi ivmesi g", "m/s²", 1, 20, 3),
    ("rail_half", "Ray yarı boyu", "m", 0.05, 5, 3),
    ("u_max", "Giriş sınırı u_max", "", 0.1, 48, 2),   # protokol: set_param u_max 0–48 V
]
MOTOR_FIELDS = [
    ("R", "Sargı direnci R", "Ω", 0.01, 100, 3),
    ("Kt", "Tork sabiti Kt", "N·m/A", 1e-5, 5, 5),
    ("Ke", "Zıt EMK sabiti Ke", "V·s/rad", 1e-5, 5, 5),
    ("gear", "Redüktör oranı", "", 1, 1000, 1),
    ("r_pulley", "Kasnak yarıçapı", "m", 0.001, 0.2, 5),
    ("V_max", "Besleme gerilimi", "V", 1, 60, 1),
    ("J_rotor", "Rotor ataleti (motor mili)", "kg·m²", 0, 1e-2, 8),
    ("T_f", "Coulomb sürtünme torku T_f (motor mili)", "N·m", 0, 0.1, 5),
    ("B_m", "Viskoz sürtünme B_m (motor mili)", "N·m·s/rad", 0, 1e-2, 8),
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
        g_par = QtWidgets.QGroupBox("Fiziksel parametreler (mekatronik ekibinden)")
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
        self.w_mode.setToolTip("voltage: DC motor (BTS7960)  ·  force: ideal kuvvet  ·  acceleration: step motor")
        f.addRow("Giriş türü", self.w_mode)
        self.w_measured = QtWidgets.QCheckBox("Ölçülmüş gerçek değerler (yer tutucu değil)")
        self.w_measured.setChecked(not p.placeholder)
        self.w_measured.setToolTip("İşaretli değilken arayüz gerçek karta K'yı onay almadan göndermez "
                                   "ve gains.h derlenirken uyarı verir")
        f.addRow(self.w_measured)
        left.addWidget(g_par)

        g_mot = QtWidgets.QGroupBox("DC motor (giriş türü = voltage)")
        f = QtWidgets.QFormLayout(g_mot)
        self.w_mot = {}
        for key, label, unit, lo, hi, dec in MOTOR_FIELDS:
            self.w_mot[key] = spin(getattr(p.motor, key), lo, hi, dec, suffix=unit)
            self._exact[self.w_mot[key]] = float(getattr(p.motor, key))
            self._shown[self.w_mot[key]] = self.w_mot[key].value()
            f.addRow(label, self.w_mot[key])
        left.addWidget(g_mot)

        g_geo = QtWidgets.QGroupBox("Geometri hesaplayıcı (küre mi küp mü?)")
        f = QtWidgets.QFormLayout(g_geo)
        self.g_rod_m = spin(0.05, 0, 5, 4, suffix="kg")
        self.g_rod_l = spin(0.40, 0.01, 3, 3, suffix="m")
        self.g_bob_m = spin(0.15, 0, 5, 4, suffix="kg")
        self.g_shape = QtWidgets.QComboBox()
        self.g_shape.addItems(["sphere", "cube", "point"])
        self.g_size = spin(0.025, 0, 0.5, 4, suffix="m")
        self.g_size.setToolTip("küre: yarıçap, küp: kenar uzunluğu")
        self.g_btn = QtWidgets.QPushButton("Hesapla → m, l, I alanlarına aktar")
        f.addRow("Çubuk kütlesi", self.g_rod_m)
        f.addRow("Çubuk boyu", self.g_rod_l)
        f.addRow("Uç kütle", self.g_bob_m)
        f.addRow("Uç kütle şekli", self.g_shape)
        f.addRow("Yarıçap / kenar", self.g_size)
        f.addRow(self.g_btn)
        left.addWidget(g_geo)

        g_lqr = QtWidgets.QGroupBox("LQR ağırlıkları  ·  J = ∫ (sᵀQs + Ru²) dt")
        f = QtWidgets.QFormLayout(g_lqr)
        names = ["Q[x]  konum", "Q[ẋ]  hız", "Q[θ]  açı", "Q[θ̇]  açısal hız"]
        self.w_Q = [spin(q, 0, 1e6, 3) for q in state.Q]
        for n, w in zip(names, self.w_Q):
            f.addRow(n, w)
        self.w_R = spin(state.R, 1e-6, 1e6, 4)
        f.addRow("R  (giriş cezası)", self.w_R)
        self.w_Ts = spin(state.Ts * 1000, 1, 20, 0, 1, "ms")   # firmware 1 ms FreeRTOS tikiyle çalışır
        f.addRow("ESP32 kontrol periyodu Ts", self.w_Ts)
        # LQI: araba konum hatasının integrali (Coulomb sürtünmesinin dengedeki limit çevrimini küçültür)
        self.w_lqi = QtWidgets.QCheckBox("İntegral etki (LQI) — araba konumu")
        self.w_lqi.setChecked(state.lqi_enabled)
        self.w_lqi.setToolTip("Kapalıyken saf LQR (varsayılan). Açıkken K ve Ki birlikte, genişletilmiş durumla "
                              "[x, ẋ, θ, θ̇, ∫(x−x_ref)] ayrık olarak tasarlanır. Cihaz LQI desteği bildirmezse K gönderilmez.")
        f.addRow(self.w_lqi)
        self.w_qi = spin(state.q_i, 1e-3, 1e5, 3)
        self.w_qi.setToolTip("∫(x − x_ref) durumunun Q ağırlığı. Büyüdükçe konum hatası daha hızlı kapanır ama "
                             "dürtmede aşma artar; çok büyükse (binler) sürtünmeli sistem bozulur")
        f.addRow("q_i  integral ağırlığı", self.w_qi)
        self.w_lqi_ulim = spin(state.lqi_ulim, 0, 24, 2, suffix="V")
        self.w_lqi_ulim.setToolTip("Anti-windup: integral katkısının sınırı |Ki·z|. Sürtünmeyi yenen gerilimden büyük olmalı")
        f.addRow("İntegral sınırı |Ki·z|", self.w_lqi_ulim)
        self.w_qi.setEnabled(state.lqi_enabled)
        self.w_lqi_ulim.setEnabled(state.lqi_enabled)
        self.w_lqi.toggled.connect(self.w_qi.setEnabled)
        self.w_lqi.toggled.connect(self.w_lqi_ulim.setEnabled)
        left.addWidget(g_lqr)

        g_su = QtWidgets.QGroupBox("Swing-up ve geçiş")
        f = QtWidgets.QFormLayout(g_su)
        su = state.swingup
        self.w_su = {
            "k_E": spin(su.k_E, 0, 1e4, 2), "a_max": spin(su.a_max, 0, 50, 2, suffix="m/s²"),
            "k_x": spin(su.k_x, 0, 1e3, 2), "k_v": spin(su.k_v, 0, 1e3, 2),
            "E_ratio": spin(su.E_ratio, 0.5, 1.5, 3, 0.01),
        }
        self.w_su["E_ratio"].setToolTip("Swing-up'ın hedeflediği enerji / dik konum enerjisi (2mgl, aşağıdan "
                                        "ölçülen). 1 = tam dik konum; 1'den büyükse sarkaç daha hızlı gelir")
        su_labels = {"E_ratio": "Hedef enerji oranı"}
        for k, w in self.w_su.items():
            f.addRow(su_labels.get(k, k), w)
        self.w_catch = spin(state.catch_deg, 1, 45, 1, suffix="°")
        self.w_release = spin(state.release_deg, 2, 90, 1, suffix="°")
        self.w_catch_dth = spin(state.catch_dth, 0.5, 50, 2, 0.5, "rad/s")
        self.w_catch_x = spin(state.catch_x, 0.01, 1.0, 3, 0.01, "m")
        self.w_catch_dx = spin(state.catch_dx, 0.01, 5.0, 2, 0.1, "m/s")
        self.w_catch_x.setToolTip("Araba bu konum sınırının dışındaysa LQR devreye girmez (swing-up sürer)")
        self.w_catch_dx.setToolTip("Araba bundan hızlıysa LQR devreye girmez (swing-up sürer)")
        f.addRow("LQR devreye girme: açı |θ| <", self.w_catch)
        f.addRow("  ve açısal hız <", self.w_catch_dth)
        f.addRow("  ve araba konumu |x| <", self.w_catch_x)
        f.addRow("  ve araba hızı <", self.w_catch_dx)
        f.addRow("LQR bırakma |θ| >", self.w_release)
        left.addWidget(g_su)

        bl = QtWidgets.QGridLayout()
        self.b_calc = QtWidgets.QPushButton("K Hesapla")
        self.b_calc.setStyleSheet("QPushButton{font-weight:bold;padding:6px}")
        self.b_send = QtWidgets.QPushButton("Cihaza Gönder")
        self.b_export = QtWidgets.QPushButton("gains.h Dışa Aktar")
        self.b_load = QtWidgets.QPushButton("Parametre Yükle…")
        self.b_save = QtWidgets.QPushButton("Parametre Kaydet…")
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
        self.pz = pg.PlotWidget(title="Kutup haritası (s-düzlemi):  × açık çevrim   ● kapalı çevrim (LQR)")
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
        self.w_measured.toggled.connect(self._on_measured)
        self.b_send.clicked.connect(self.send)
        self.b_export.clicked.connect(self.export)
        self.b_load.clicked.connect(self.load)
        self.b_save.clicked.connect(self.save)
        self.g_btn.clicked.connect(self.apply_geometry)
        state.connection_changed.connect(self.b_send.setEnabled)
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

    def _params_from_widgets(self) -> PendulumParams:
        motor = MotorParams(**{k: self._val(w) for k, w in self.w_mot.items()})
        return PendulumParams(**{k: self._val(w) for k, w in self.w_par.items()},
                              input_mode=self.w_mode.currentText(), motor=motor, note=self.state.p.note,
                              placeholder=not self.w_measured.isChecked())

    def _params_to_widgets(self, p: PendulumParams):
        for k, w in self.w_par.items():
            self._set(w, getattr(p, k))
        for k, w in self.w_mot.items():
            self._set(w, getattr(p.motor, k))
        self.w_mode.setCurrentText(p.input_mode)
        self.w_measured.setChecked(not p.placeholder)

    def apply_geometry(self):
        m, l, I = pendulum_from_geometry(self.g_rod_m.value(), self.g_rod_l.value(), self.g_bob_m.value(),
                                         self.g_shape.currentText(), self.g_size.value())
        self._set(self.w_par["m"], m)          # hesaplanan TAM değerler (kutu yuvarlasa da)
        self._set(self.w_par["l"], l)
        self._set(self.w_par["I"], I)
        self.state.log.emit(f"Geometri: m={m:.4f} kg, l={l:.4f} m, I={I:.6f} kg·m² ({self.g_shape.currentText()})")
        self.calculate()

    def calculate(self):
        st = self.state
        try:
            p = self._params_from_widgets()
            if self.w_release.value() <= self.w_catch.value():
                raise ValueError("Bırakma açısı, devreye girme açısından büyük olmalı (histerezis).")
            Q = [w.value() for w in self.w_Q]
            R, Ts = self.w_R.value(), self.w_Ts.value() / 1000
            Kc, _, evc = design_lqr(p, Q, [[R]])
            lqi, q_i = self.w_lqi.isChecked(), self.w_qi.value()
            if lqi:
                Kd, Ki, _, evd = design_lqi(p, Q, [[R]], q_i, Ts)
            else:
                (Kd, _, evd), Ki = design_lqr(p, Q, [[R]], Ts=Ts), 0.0
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Tasarım hatası", str(e))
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
            f"Giriş türü: {p.input_mode}    J = I + m l² = {p.J:.6f} kg·m²    ω_n = {p.omega_n:.2f} rad/s",
        ]
        if p.placeholder:
            lines.insert(0, "UYARI: YER TUTUCU parametreler — K yalnız simülasyon içindir; gerçek karta "
                            "ölçülmüş değerler girilmeden gönderilmemeli.")
        if p.input_mode == "voltage":
            lines.append(f"Motor: α = {p.motor.alpha:.3f} N/V, β = {p.motor.beta:.3f} N·s/m, "
                         f"en yüksek araba hızı ≈ {max_cart_speed(p):.2f} m/s, kuvvet ≈ {max_cart_force(p):.1f} N")
            if p.motor.T_f or p.motor.B_m:
                lines.append(f"Motor sürtünmesi arabada: Coulomb F_c = T_f·N/r = {p.F_coulomb:.3f} N "
                             f"(LQR'da ihmal), viskoz B_m·N²/r² = {p.motor.viscous_cart:.3f} N·s/m (b'ye eklendi)")
        lines += [
            "", "A =", _fmt(ss.A), "", "B =", _fmt(ss.B.ravel()), "",
            f"Açık çevrim kutupları: {_fmt(ol)}",
            f"  → {'KARARSIZ (beklenen: sarkaç dik konumda düşer)' if np.any(ol.real > 1e-9) else 'kararlı'}",
            f"Kontrol edilebilirlik: rank {np.linalg.matrix_rank(ss.ctrb())}/4    "
            f"Gözlenebilirlik (x, θ ölçülerek): rank {np.linalg.matrix_rank(ss.obsv())}/4",
            "", f"Sürekli LQR  K = {_fmt(Kc.ravel())}",
            f"Kapalı çevrim kutupları: {_fmt(evc)}",
            "", f"Ayrık {'LQI' if lqi else 'LQR'} (Ts = {Ts * 1000:.2f} ms)  K = {_fmt(Kd.ravel())}"
                + (f"  Ki = {Ki:.4f}" if lqi else "") + "   ← ESP32'ye gönderilecek",
            f"|z| = {_fmt(np.abs(evd))}  → {'kararlı' if np.all(np.abs(evd) < 1) else 'KARARSIZ'}",
            "", "Kontrol kanunu: u = −(K0·(x−x_ref) + K1·ẋ + K2·θ + K3·θ̇)"
                + ("  − Ki·z,  z = Σ Ts·(x − x_ref)  (|Ki·z| ≤ sınır; BALANCE'a girişte z = 0)" if lqi else ""),
        ]
        if p.input_mode == "voltage" and max_cart_speed(p) < 0.8:
            lines.append("UYARI: araba en yüksek hızı düşük (<0.8 m/s); swing-up için redüktör oranı / kasnak gözden geçirilmeli.")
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
            QtWidgets.QMessageBox.warning(self, "gains.h dışa aktarılmadı",
                                          "Parametre dosyası okunamadı; genel varsayılanlar kullanılıyor (motor ve "
                                          "kasnak projeninkinden farklı). Önce bir parametre dosyası yükleyin.")
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "gains.h kaydet", str(st.base_dir / "firmware" / "esp32_pendulum" / "gains.h"), "C header (*.h)", options=NO_NATIVE)
        if path:
            try:
                write_gains_header(path, st.p, st.K, st.Ts, Q=st.Q, R=st.R, swingup=st.swingup,
                                   catch_deg=st.catch_deg, release_deg=st.release_deg,
                                   catch_dth=st.catch_dth, catch_x=st.catch_x, catch_dx=st.catch_dx,
                                   Ki=st.Ki, lqi_ulim=st.lqi_ulim)
            except (OSError, ValueError) as e:  # yazma izni yok / Ts aralık dışı
                QtWidgets.QMessageBox.warning(self, "gains.h yazılamadı", str(e))
                return
            st.log.emit(f"gains.h yazıldı: {path}")

    def load(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Parametre dosyası", str(self.state.params_path.parent),
                                                        "JSON (*.json)", options=NO_NATIVE)
        if path:
            try:
                self._params_to_widgets(load_params(path))
            except Exception as e:
                QtWidgets.QMessageBox.warning(self, "Yüklenemedi", str(e))
                return
            self.state.clear_params_fallback()       # gerçek bir parametre dosyası okundu
            self.calculate()

    def save(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Parametreleri kaydet", str(self.state.params_path),
                                                        "JSON (*.json)", options=NO_NATIVE)
        if path:
            if not self.calculate():
                return
            try:
                save_params(self.state.p, path)
            except OSError as e:
                QtWidgets.QMessageBox.warning(self, "Kaydedilemedi", str(e))
                return
            # kaydetmek bayrağı KALDIRMAZ: genel varsayılanlar kaydedilmiş olabilir (yalnız Yükle kaldırır)
            self.state.log.emit(f"Parametreler kaydedildi: {path}")
