"""Gerçek düzenek (interface_model.json / SwingUp_LQR_Final_log.ino) arayüz entegrasyon ve güvenlik testleri.

Kapsam:
1. 50 Hz CSV + tek-tuş seri protokol adaptörü (RigCsvParser, encode_rig_command, TelemetryReader, ConnectionPanel, LiveTab)
2. Kritik güvenlik kontrolleri: protokol uyuşmazlığı koruması (K1), hata anında x\\n durdurma (K2),
   IDLE/HOMING/SWING_UP/WAIT mod takibi (K3), gains.h enkoder ölçeği uyuşmazlık engeli (K4), EscFilter ve hareketli mod kalibrasyon onayı (O10)
3. Ölçülmüş gerçek düzenek profili (config/params_gercek_rig.json), pivot Coulomb sürtünmesi, L_rod + CoM çizimi, enkoder ölçeği, DesignTab profil & geometri hesaplayıcı
4. Kayıt Oynatma sekmesi ve recorder.py'de SwingUp_LQR_Final_log.ino CSV/TXT (b/s koşuları, çoklu koşu, bozuk zaman damgası, '#' yorumları, false-positive reddi)
"""

from __future__ import annotations

import math
import os
from pathlib import Path

import numpy as np
import pytest
from PyQt5 import QtCore, QtGui, QtWidgets

from gui.main_window import MainWindow
from gui.state import AppState
from pendulum_lab.comm import protocol as P
from pendulum_lab.comm.reader import TelemetryReader
from pendulum_lab.comm.rig_protocol import (
    PROTOCOL_JSON,
    PROTOCOL_RIG_CSV,
    RIG_COLUMNS,
    RigCsvParser,
    encode_rig_command,
)
from pendulum_lab.comm.transport import SerialTransport, classify_port
from pendulum_lab.export import gains_header
from pendulum_lab.filters import ENC_CPR_MOTOR, encoder_resolution
from pendulum_lab.model.dynamics import accelerations, pivot_coulomb_torque
from pendulum_lab.model.motor import max_cart_force, max_cart_speed
from pendulum_lab.model.params import PendulumParams, load_params, save_params
from pendulum_lab.recorder import Recorder, compare_recording_with_simulation, load_recording
from pendulum_lab.sim.simulator import SensorModel, simulate_closed_loop

ROOT = Path(__file__).resolve().parents[1]
PARAMS_JSON = ROOT / "config" / "params.json"
RIG_CONFIG = ROOT / "config" / "params_gercek_rig.json"


@pytest.fixture(scope="module")
def qapp():
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    app = QtWidgets.QApplication.instance()
    if app is None:
        app = QtWidgets.QApplication(["test"])
    yield app


# ------------------------------------------------------------------ 1. Protokol adaptörü, K3, O6, O7, S2, S6

def test_rig_csv_parser_and_command_encoder():
    parser = RigCsvParser()
    # Yorum ve durum metinleri hata vermeden rig_msg olayına dönüşür
    ev = parser.parse_line(b"# SwingUp_LQR_Final ready\n")
    assert isinstance(ev, P.Event) and ev.name == "rig_msg" and "ready" in ev.data["msg"]
    assert parser.parse_line(",".join(RIG_COLUMNS)) is None
    st_ev = parser.parse_line("STATUS: x=0.000 trim=0.10")
    assert isinstance(st_ev, P.Event) and st_ev.name == "rig_msg"

    # K3: Başlangıçta durgun satır (|V| < 0.15) IDLE olmalı (sahte SWING_UP göstermemeli)
    t_idle = parser.parse_line("0.000,0.000,0.000,3.140,0.000,0.00,0")
    assert isinstance(t_idle, P.Telemetry) and t_idle.mode == "IDLE"

    # 's' sonrası SWING_UP, 'b' sonrası WAIT, 'h' sonrası HOMING, 'x'/'c' sonrası IDLE, mode=1 → BALANCE
    parser.note_command("s")
    t0 = parser.parse_line("0.020,0.015,-0.120,0.250,-1.400,5.50,0")
    assert isinstance(t0, P.Telemetry)
    assert t0.t == pytest.approx(0.02) and t0.x == pytest.approx(0.015) and t0.th == pytest.approx(0.25)
    assert t0.u == pytest.approx(5.5) and t0.mode == "SWING_UP"

    parser.note_command("b")
    t1 = parser.parse_line("0.040,0.016,-0.050,0.120,-0.300,0.00,0")
    assert isinstance(t1, P.Telemetry) and t1.mode == "WAIT"

    t2 = parser.parse_line("0.060,0.014,0.020,0.040,-0.100,-2.10,1")
    assert isinstance(t2, P.Telemetry) and t2.mode == "BALANCE"

    parser.note_command("x")
    t3 = parser.parse_line("0.080,0.014,0.000,0.040,0.000,0.00,0")
    assert isinstance(t3, P.Telemetry) and t3.mode == "IDLE"

    parser.note_command("h")
    t4 = parser.parse_line("0.100,0.010,-0.050,3.140,0.000,-1.20,0")
    assert isinstance(t4, P.Telemetry) and t4.mode == "HOMING"

    parser.note_command("c")
    t5 = parser.parse_line("0.120,0.000,0.000,3.140,0.000,0.00,0")
    assert isinstance(t5, P.Telemetry) and t5.mode == "IDLE"

    # Komut kodlaması (S2: swingup belirtilmezse güvenli varsayılan 'b')
    assert encode_rig_command("hb") == (None, None, None)
    assert encode_rig_command("home") == (b"h\n", "h", None)
    assert encode_rig_command("calib") == (b"c\n", "c", None)
    assert encode_rig_command("stop") == (b"x\n", "x", None)
    assert encode_rig_command("estop") == (b"x\n", "x", None)
    assert encode_rig_command("ping") == (b"p\n", "p", None)
    assert encode_rig_command("start") == (b"b\n", "b", None)
    assert encode_rig_command("start", swingup=True) == (b"s\n", "s", None)
    assert encode_rig_command("start", swingup=False) == (b"b\n", "b", None)
    assert encode_rig_command("rig_cmd", ch="+") == (b"+\n", "+", None)
    raw, ch, reason = encode_rig_command("set_gain", K=[1, 2, 3, 4])
    assert raw is None and ch is None and reason is not None


class _FakeRigTransport:
    """Açma/kapama/yazma/okuma işlemlerini bellekte tutan sahte seri port."""

    def __init__(self, port: str = "COM7", baud: int = 115200, rx_chunks: list[bytes] | None = None):
        self.name = f"{port}@{baud}"
        self.baud = baud
        self.is_open = False
        self.sent: list[bytes] = []
        self._rx = list(rx_chunks or [])

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    def read(self, timeout: float = 0.05) -> bytes:
        import time
        if self._rx:
            return self._rx.pop(0)
        time.sleep(min(timeout, 0.01))
        return b""

    def write(self, data: bytes):
        self.sent.append(data)


def test_telemetry_reader_rig_csv_reset_drops_and_garbage(tmp_path):
    tr = _FakeRigTransport()
    rd = TelemetryReader(tr, u_max=11.76, heartbeat_s=0.1, protocol_mode=PROTOCOL_RIG_CSV)
    assert rd.heartbeat_s is None

    rec_path = tmp_path / "rig_live.csv"
    rec = Recorder(rec_path, meta={"kaynak": "gerçek rig test", "protocol_mode": PROTOCOL_RIG_CSV})
    rd.sinks.append(rec)

    rd.send("hb")                     # sessizce yoksayılır, byte gitmez
    rd.send("set_gain", K=[1, 2, 3, 4])   # desteklenmez: byte gitmez, Ack(ok=False) kuyruğa düşer
    rd.send("start", swingup=False)   # 'b\n'
    assert tr.sent == [b"b\n"]

    ack = rd.messages.get_nowait()
    assert isinstance(ack, P.Ack) and ack.cmd == "set_gain" and not ack.ok

    # O7: yanlış baud çöp baytları parse_errors artırmalı, yoğun ASCII satırlar hız sınırlanmalı
    rd._handle_lines([
        b"\xff\xfe\x01\x02\x80\x81\n",
        b"# SwingUp_LQR_Final_log\n",
        b"t_s,x_m,v_m_s,e_rad,om_rad_s,V,mode\n",
        b"0.000,0.000,0.000,0.100,-0.200,0.00,0\n",
        b"0.020,0.005,0.250,0.050,-0.400,-3.10,1\n",
        # S6: 0.02 -> 0.12 (0.10 s = 5 adım → 4 paket kayıp)
        b"0.120,0.010,0.200,0.020,-0.100,-1.50,1\n",
        b"STATUS ok\n",
    ])
    assert rd.parse_errors == 1
    assert rd.dropped == 4
    assert rd.last is not None and rd.last.mode == "BALANCE" and rd.last.u == pytest.approx(-1.50)

    # O6: kart reseti (t = 0.12 → 0.00, 5.0 → 0.0) sentetik boot üretip buffer'ı temizlemeli
    rd._handle_lines([
        b"5.000,0.010,0.000,0.010,0.000,0.00,1\n",
        b"0.000,0.000,0.000,3.140,0.000,0.00,0\n",
        b"0.020,0.000,0.000,3.140,0.000,0.00,0\n",
    ])
    assert len(rd.buffer) == 2   # yalnız reset sonrası 2 satır kaldı
    rec.close()

    # Yoğun rig_msg akışı 10/s hız sınırına takılmalı
    while not rd.messages.empty():
        rd.messages.get_nowait()
    rd._handle_lines([f"NOISE LINE {i}\n".encode() for i in range(40)])
    queued = 0
    while not rd.messages.empty():
        rd.messages.get_nowait()
        queued += 1
    assert queued <= 10


def test_k1_json_protocol_mismatch_blocks_bytes_and_port_proto_memory(qapp, monkeypatch, tmp_path):
    """K1: JSON seçili gerçek COM'dan Gerçek Rig CSV gelirse hiç JSON baytı gitmez; SIM↔COM protokolü hatırlar."""
    fake_tr_holder: list[_FakeRigTransport] = []

    def _fake_serial(port: str, baud: int = 921600, timeout: float = 0.05):
        # Gerçek Rig bağlanır bağlanmaz CSV satırı basıyor olsun
        tr = _FakeRigTransport(port, baud, rx_chunks=[
            b"# SwingUp_LQR_Final_log ready\n0.000,0.000,0.000,3.140,0.000,0.00,0\n"
        ])
        fake_tr_holder.append(tr)
        return tr

    ports = [classify_port("COM7", "Silicon Labs CP210x USB to UART Bridge (COM7)", vid=0x10C4, pid=0xEA60)]
    _fake_serial.list_port_infos = staticmethod(lambda: list(ports))
    monkeypatch.setattr("gui.connection_panel.SerialTransport", _fake_serial)
    monkeypatch.setattr(QtWidgets.QMessageBox, "warning", lambda *a, **kw: QtWidgets.QMessageBox.Ok)

    st = AppState(PARAMS_JSON)
    st.base_dir = tmp_path
    win = MainWindow(st)
    try:
        # COM7 → Gerçek Rig seç → SIM'e geç → tekrar COM7 seç: Gerçek Rig seçimi hatırlanmalı!
        win.conn.port.setCurrentIndex(win.conn.port.findData("COM7"))
        win.conn.proto.setCurrentIndex(win.conn.proto.findData(PROTOCOL_RIG_CSV))
        assert win.conn.baud.currentText() == "115200"
        win.conn.port.setCurrentIndex(win.conn.port.findData("SIM"))
        assert win.conn.proto.currentData() == PROTOCOL_JSON
        win.conn.port.setCurrentIndex(win.conn.port.findData("COM7"))
        assert win.conn.proto.currentData() == PROTOCOL_RIG_CSV
        assert win.conn.baud.currentText() == "115200"

        # Şimdi bilerek yanlış protokolle (JSON) COM7'ye bağlan
        win.conn.proto.setCurrentIndex(win.conn.proto.findData(PROTOCOL_JSON))
        win.conn.connect()
        tr = fake_tr_holder[-1]
        # Okuyucu thread'inin ilk rig satırını işlemesini bekle (maks 0.5 s)
        import time
        deadline = time.monotonic() + 0.5
        while not st.reader.protocol_mismatch_detected and time.monotonic() < deadline:
            time.sleep(0.01)
        assert st.reader.protocol_mismatch_detected is True
        # Ertelenmiş ping ateşlense ve kullanıcı komut gönderse bile TEK BİR JSON baytı gitmemeli!
        win.conn._send_deferred_ping()
        st.send("start")
        win._tick()
        assert tr.sent == []
        assert "Real Rig (CSV) detected" in win.conn.conn_hint.text()
        win.conn.disconnect()
        assert tr.sent == []   # disconnect de JSON stop göndermemeli!
    finally:
        win.close()


def test_gui_rig_csv_mode_safety_guards_k2_o10_and_esc_filter(qapp, monkeypatch, tmp_path):
    """K2 (reader.error varken x\\n), O7 (rozet), O10 (hareketli modda h/c/z onayı) ve EscFilter."""
    fake_tr_holder: list[_FakeRigTransport] = []

    def _fake_serial(port: str, baud: int = 115200, timeout: float = 0.05):
        tr = _FakeRigTransport(port, baud)
        fake_tr_holder.append(tr)
        return tr

    ports = [classify_port("COM7", "Silicon Labs CP210x USB to UART Bridge (COM7)", vid=0x10C4, pid=0xEA60)]
    _fake_serial.list_port_infos = staticmethod(lambda: list(ports))
    monkeypatch.setattr("gui.connection_panel.SerialTransport", _fake_serial)

    confirm_answers = [QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.Yes]
    confirm_calls: list[str] = []

    def _mock_warn(parent, title, text, *args, **kwargs):
        confirm_calls.append(title)
        return confirm_answers.pop(0) if confirm_answers else QtWidgets.QMessageBox.No

    monkeypatch.setattr(QtWidgets.QMessageBox, "warning", _mock_warn)
    monkeypatch.setattr(QtWidgets.QMessageBox, "critical", lambda *a, **kw: None)

    st = AppState(PARAMS_JSON)
    st.base_dir = tmp_path
    win = MainWindow(st)
    try:
        win.conn.port.setCurrentIndex(win.conn.port.findData("COM7"))
        win.conn.proto.setCurrentIndex(win.conn.proto.findData(PROTOCOL_RIG_CSV))
        assert win.conn.baud.currentText() == "115200"
        assert "115200" in win.conn.conn_hint.text()

        win.conn.connect()
        tr = fake_tr_holder[-1]
        assert st.connected and st.is_rig_csv and st.device_info_seen
        assert tr.baud == 115200 and tr.sent == [b"p\n"]
        assert not win.live.rig_box.isHidden()
        # O7: veri gelmeden önce "waiting for Real Rig" uyarısı görünmeli
        assert "waiting for Real Rig" in win.conn.conn_hint.text()
        assert "fixed on-board K" in win.s_K.text()
        for b in (win.live.b_push, win.live.b_xref, win.live.b_friction, win.live.b_step, win.design.b_send):
            assert not b.isEnabled()

        # Gerçek telemetri gelince rozet "Ready"ye dönmeli
        st.reader._handle_lines([b"0.020,0.000,0.000,0.050,0.000,-1.00,1\n"])
        win.conn.update_status_hint()
        assert "Ready" in win.conn.conn_hint.text()
        assert st.reader.last.mode == "BALANCE"

        # O10: BALANCE modundayken 'z' basılırsa onay istenir; No → gitmez, Yes → gider
        before_len = len(tr.sent)
        win.live.rig_btns["z"].click()
        assert len(confirm_calls) == 1 and len(tr.sent) == before_len
        win.live.rig_btns["z"].click()
        assert len(confirm_calls) == 2 and tr.sent[-1] == b"z\n"

        # EscFilter üzerinden gerçek Esc tuşu olayı x\n göndermeli
        ev = QtGui.QKeyEvent(QtCore.QEvent.KeyPress, QtCore.Qt.Key_Escape, QtCore.Qt.NoModifier)
        win._esc.eventFilter(win, ev)
        assert tr.sent[-1] == b"x\n"

        # K2: reader.error dolsa bile transport açıksa disconnect() doğrudan x\n göndermeli!
        win.live.rig_btns["+"].click()
        assert tr.sent[-1] == b"+\n"
        st.reader.error = RuntimeError("okuyucu istisnası")
        win.conn.disconnect()
        assert tr.sent[-1] == b"x\n"
        assert win.live.rig_box.isHidden()
    finally:
        win.close()


# ------------------------------------------------------------------ 2. Ölçülmüş gerçek düzenek modeli, K4, O9, S11

def test_real_rig_params_match_interface_model_and_k4_export_guard(tmp_path):
    p = load_params(RIG_CONFIG)
    assert p.placeholder is False
    assert p.M == pytest.approx(1.25) and p.M_eff == pytest.approx(1.25)
    assert p.m == pytest.approx(0.25) and p.l == pytest.approx(0.11) and p.I == pytest.approx(0.00193)
    assert p.J == pytest.approx(0.004955, rel=1e-9)
    assert 2 * math.pi / p.omega_n == pytest.approx(0.851531753, rel=1e-6)
    assert p.L_rod == pytest.approx(0.27) and p.visual_length == pytest.approx(0.27)
    assert p.rail_half == pytest.approx(0.60) and p.u_max == pytest.approx(11.76)
    assert p.c_coulomb == pytest.approx(0.0034)
    assert p.motor.alpha == pytest.approx(0.6577730478, rel=1e-6)
    assert p.motor.beta == pytest.approx(4.725, rel=1e-6)
    assert p.F_coulomb == pytest.approx(0.5638054696, rel=1e-6)
    assert max_cart_force(p) == pytest.approx(7.735411, rel=1e-5)
    assert p.motor.alpha * p.motor.V_max / p.motor.beta == pytest.approx(1.637124, rel=1e-5)
    assert max_cart_speed(p) == pytest.approx((7.7354110423 - 0.5638054696) / 4.725, rel=1e-5)
    assert encoder_resolution(p) == pytest.approx(0.000218531, rel=1e-9)
    assert SensorModel.for_params(p).x_resolution == pytest.approx(0.000218531, rel=1e-9)

    # K4: ölçülen encoder_m_per_tick (218.5 µm) ile firmware formülü (71.8 µm) 3x farklı → gains.h reddedilmeli
    with pytest.raises(ValueError, match="encoder_m_per_tick"):
        gains_header(p, [0, 0, 0, 0], 0.002)

    # Uyumlu encoder_m_per_tick ile gains.h başarıyla üretilmeli ve yeni alanlar yorumda görünmeli
    fw_res = 2.0 * math.pi * p.motor.r_pulley / (ENC_CPR_MOTOR * p.motor.gear)
    p_compat = PendulumParams.from_dict({**p.to_dict(), "encoder_m_per_tick": fw_res})
    h = gains_header(p_compat, [0, 0, 0, 0], 0.002)
    assert "c_coulomb=0.0034" in h and "L_rod=0.27" in h and "encoder_m_per_tick=" in h

    # O9: L_rod < l reddedilmeli
    with pytest.raises(ValueError, match="L_rod"):
        PendulumParams(l=0.30, L_rod=0.20)

    # save_params → load_params ekleri korumalı
    saved = tmp_path / "rig_roundtrip.json"
    save_params(p, saved)
    assert load_params(saved) == p

    # Varsayılan params.json ek anahtar üretmemeli
    p_def = load_params(PARAMS_JSON)
    d_def = p_def.to_dict()
    assert "L_rod" not in d_def and "encoder_m_per_tick" not in d_def and "c_coulomb" not in d_def


def test_pivot_coulomb_friction_damps_free_swing():
    p_real = load_params(RIG_CONFIG)
    p_free = PendulumParams.from_dict({**p_real.to_dict(), "c_coulomb": 0.0})
    assert pivot_coulomb_torque(p_free, 1.0) == 0.0
    assert pivot_coulomb_torque(p_real, 1.0) == pytest.approx(0.0034, rel=1e-4)
    assert pivot_coulomb_torque(p_real, -1.0) == pytest.approx(-0.0034, rel=1e-4)

    s0 = [0.0, 0.0, math.pi - math.radians(10.0), 0.0]
    r_damped = simulate_closed_loop(p_real, lambda s: 0.0, s0, 4.0, dt=0.002)
    r_undamped = simulate_closed_loop(p_free, lambda s: 0.0, s0, 4.0, dt=0.002)

    tail = r_damped.t >= 3.2
    hang_err_damped = np.degrees(np.abs(np.arctan2(np.sin(r_damped.th[tail] - math.pi),
                                                   np.cos(r_damped.th[tail] - math.pi))))
    hang_err_undamped = np.degrees(np.abs(np.arctan2(np.sin(r_undamped.th[tail] - math.pi),
                                                     np.cos(r_undamped.th[tail] - math.pi))))
    assert float(np.max(hang_err_damped)) < 2.0
    assert float(np.max(hang_err_undamped)) > 7.5

    p_acc = PendulumParams(input_mode="acceleration", c=0.0, c_coulomb=0.0034)
    _, ddth_c = accelerations(p_acc, [0.0, 0.0, 0.0, 1.0], 0.0)
    assert ddth_c < 0.0


def test_design_tab_profile_geometry_and_pendulum_view_s11(qapp, tmp_path):
    st = AppState(PARAMS_JSON)
    st.base_dir = tmp_path
    win = MainWindow(st)
    try:
        # S11: params.json'da l = 0.0992 < 0.1 ve L_rod=None iken sahte CoM noktası çizilmemeli
        win.live.view.set_state(0.0, math.radians(20.0))
        assert len(win.live.view.com_dot.getData()[0]) == 0

        # Gerçek Rig profili yükle
        idx = win.design.w_profile.findData(str(RIG_CONFIG))
        assert idx >= 0
        win.design.w_profile.setCurrentIndex(idx)
        win.design.b_load_profile.click()

        assert st.p.placeholder is False
        assert st.p.rail_half == pytest.approx(0.6)
        assert st.p.c_coulomb == pytest.approx(0.0034)
        assert st.p.L_rod == pytest.approx(0.27)
        assert st.p.encoder_m_per_tick == pytest.approx(0.000218531)
        assert win.design.calculate()
        assert st.p.L_rod == pytest.approx(0.27)
        assert "T_piv = 0.0034" in win.design.report.toPlainText()

        # PendulumView çubuğu 0.27 m, CoM işaretini 0.11 m'de çizmeli
        assert win.live.view.length == pytest.approx(0.27)
        assert win.live.view.com_length == pytest.approx(0.11)
        win.live.view.set_state(0.0, math.radians(30.0))
        cx, cy = win.live.view.com_dot.getData()
        assert len(cx) == 1
        assert cx[0] == pytest.approx(-0.11 * math.sin(math.radians(30.0)))
        assert cy[0] == pytest.approx(0.11 * math.cos(math.radians(30.0)))

        # O9: Geometri hesaplayıcı L_rod ve note değerlerini yeni çubuk boyuyla güncellemeli
        win.design.g_rod_l.setValue(0.40)
        win.design.apply_geometry()
        assert st.p.L_rod == pytest.approx(0.40)
        assert "Derived from geometry calculator" in st.p.note
    finally:
        win.close()


# ------------------------------------------------------------------ 3. Gerçek Rig logları: O1, O2, O3, O4, O5, S13, S14

def _write_rig_serial_log(path: Path, *, with_header: bool = True, multi_run: bool = False,
                          hand_lift: bool = False) -> None:
    lines = [
        "ESP-ROM:esp32s3-20210327",
        "# SwingUp_LQR_Final_log ready",
        "# Ts: 2 ms",               # O5: meta['Ts']'yi bozmamalı!
        "# K: 1, 2, 3, 4",          # O5: meta['K']'yı bozmamalı!
    ]
    if multi_run:
        lines.append("t_s,x_m,v_m_s,e_rad,om_rad_s,V,mode")
        lines.append("0.000,0.000,0.000,3.140,0.000,0.00,0")
        lines.append("0.020,0.010,0.500,3.100,-1.000,8.50,0")
        lines.append("# second run started")
    if with_header:
        lines.append("t_s,x_m,v_m_s,e_rad,om_rad_s,V,mode")
    for k in range(51):
        t = k * 0.02
        x = 0.02 * math.sin(2.0 * t)
        v = 0.04 * math.cos(2.0 * t)
        th = 0.08 * math.exp(-1.5 * t)
        om = -0.12 * math.exp(-1.5 * t)
        mode = 0 if k < 5 else 1
        volt = (0.0 if (hand_lift and mode == 0) else -4.0 * th)
        lines.append(f"{t:.3f},{x:.5f},{v:.5f},{th:.5f},{om:.5f},{volt:.3f},{mode}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def test_load_recording_rig_logs_o1_o2_o3_o4_o5(tmp_path):
    # O5 + O1: '#' yorumlarında Ts/K geçse bile çökmeden yüklenir; k_unconfirmed=True döner
    txt_path = tmp_path / "serial_capture.txt"
    _write_rig_serial_log(txt_path, with_header=False, multi_run=True)
    s2 = load_recording(txt_path)
    assert s2.meta["rig_log"] is True and s2.meta["coklu_kosu_son"] is True
    assert s2.meta["Ts"] == pytest.approx(0.002)
    assert "K" not in s2.meta
    assert any("Ts: 2 ms" in c for c in s2.meta["rig_yorumlar"])
    assert s2.th[0] == pytest.approx(0.08)   # işaret çevrilmedi!
    assert s2.mode[0] == "SWING_UP" and s2.mode[-1] == "BALANCE"

    st_placeholder = AppState(PARAMS_JSON)
    comp = compare_recording_with_simulation(s2, fallback_state=st_placeholder)
    assert comp.params.placeholder is False and comp.params.rail_half == pytest.approx(0.6)
    assert comp.k_unconfirmed is True        # O1: kart içi sabit K uyarısı verilmeli

    # O2: 'b' (elle kaldır) koşusunda mode=0 iken V=0 → WAIT etiketlenir (simülasyon swing-up yapmaz)
    b_path = tmp_path / "hand_lift.txt"
    _write_rig_serial_log(b_path, with_header=True, hand_lift=True)
    sb = load_recording(b_path)
    assert sb.mode[0] == "WAIT" and sb.mode[-1] == "BALANCE"

    # O3: Başlıksız, 0/1 dışında mod kodu (3, 4) içeren 7 sütunlu dosya reddedilmeli
    bad_7col = tmp_path / "matlab_numeric_modes.csv"
    bad_7col.write_text(
        "0.00,0.0,0.0,0.1,0.0,0.0,0\n"
        "0.02,0.0,0.0,0.1,0.0,1.0,3\n"
        "0.04,0.0,0.0,0.1,0.0,1.0,4\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError):
        load_recording(bad_7col)

    # O4: Koşu ortasındaki tek bozuk zaman damgası (12.34 → 1.34 → 12.36) veriyi atmamalı;
    # dosya sonundaki 2 satırlık reset artığı asıl uzun koşuyu silmemeli
    glitch_path = tmp_path / "glitch.txt"
    rows = ["t_s,x_m,v_m_s,e_rad,om_rad_s,V,mode"]
    for k in range(20):
        t = 12.0 + k * 0.02
        if k == 10:
            rows.append("1.200,0.0,0.0,0.05,0.0,-1.0,1")   # bozuk tek satır
        rows.append(f"{t:.3f},0.0,0.0,0.05,0.0,-1.0,1")
    rows.append("0.000,0.0,0.0,3.14,0.0,0.0,0")            # sonda 2 satırlık reset artığı
    rows.append("0.020,0.0,0.0,3.14,0.0,0.0,0")
    glitch_path.write_text("\n".join(rows) + "\n", encoding="utf-8")
    sg = load_recording(glitch_path)
    assert len(sg.t) == 20 and sg.t[0] == pytest.approx(12.0) and sg.t[-1] == pytest.approx(12.38)


def test_playback_tab_filters_unrelated_txt_and_renders_rig_warnings(qapp, tmp_path, monkeypatch):
    rec_dir = tmp_path / "kayitlar"
    rec_dir.mkdir()
    txt_path = rec_dir / "gercek_rig_capture.txt"
    _write_rig_serial_log(txt_path, with_header=False, multi_run=True)
    notes_path = rec_dir / "notlar.txt"
    notes_path.write_text("Bugün laboratuvarda kabloları kontrol ettik.\n", encoding="utf-8")

    monkeypatch.setattr(QtWidgets.QMessageBox, "warning", lambda *a, **kw: (_ for _ in ()).throw(AssertionError(a)))

    st = AppState(PARAMS_JSON)
    st.base_dir = tmp_path
    win = MainWindow(st)
    try:
        # S13: İlgisiz notlar.txt listede görünmemeli, gerçek rig kaydı görünmeli
        win.playback.refresh_file_list()
        listed = [win.playback.file_cb.itemText(i) for i in range(win.playback.file_cb.count())]
        assert "gercek_rig_capture.txt" in listed
        assert "notlar.txt" not in listed

        win.playback.load_file(txt_path)
        t_th, y_th = win.playback.c_rec_th.getData()
        assert len(t_th) == 51 and float(y_th[0]) > 0.0
        info_txt = win.playback.info.text()
        assert "Real Rig (SwingUp_LQR_Final_log)" in info_txt
        assert "loaded the last valid run" in info_txt
        assert "fixed on-board K" in info_txt   # O1 / S14 uyarısı
        assert win.playback.view.length == pytest.approx(0.27)
        assert win.playback.view.com_length == pytest.approx(0.11)
    finally:
        win.close()


def test_gui_recorded_rig_csv_with_time_reset_replays_cleanly(tmp_path):
    """GUI kaydı IDLE'da başlayıp 's' komutuyla t_s sıfırlanınca (69.5 s → 0.02 s) replay çökmemeli."""
    from pendulum_lab.recorder import Recorder
    st = AppState(ROOT / "config" / "params_gercek_rig.json")
    csv_path = tmp_path / "real_rig_reset.csv"
    rec = Recorder(csv_path, meta={"kaynak": "real device (COM6 @ 115200)", "protocol_mode": PROTOCOL_RIG_CSV,
                                   **st.get_metadata()})
    # Kayıt IDLE'dayken t=69.46..69.50; son satır 's' gönderildiği an SWING_UP etiketli, ardından t_s sıfırlanır
    rec.write_rows([
        (69.46, 0.0, 0.0, math.pi, 0.0, 0.0, 0.0),
        (69.48, 0.0, 0.0, math.pi, 0.0, 0.0, 0.0),
        (69.50, 0.0, 0.0, math.pi, 0.0, 0.0, 3.0),   # SWING_UP ama t_s henüz sıfırlanmadı
    ])
    for k in range(30):
        t = 0.02 * (k + 1)
        th = 0.05 * math.exp(-2.0 * t)
        mode_code = 3.0 if k < 4 else 4.0            # SWING_UP -> BALANCE
        rec.write_rows([(t, 0.0, 0.0, th, 0.0, -2.0 * th, mode_code)])
    rec.close()

    session = load_recording(csv_path)
    for active_only in (True, False):
        comp = compare_recording_with_simulation(session, active_only=active_only, fallback_state=st)
        assert comp.k_unconfirmed is True
        assert comp.rec_summary.final_mode == "BALANCE"
        assert comp.t[0] == pytest.approx(0.0)

