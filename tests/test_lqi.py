"""LQI (araba konumuna integral etki) — tasarım, anti-windup, protokol, sanal ESP32, gains.h, kanıt simülasyonu.

Özellik varsayılan KAPALI (Ki = 0): kapalıyken davranış, mesajlar ve gains.h eskisiyle birebir aynı olmalı.
"""

import json
import math
import re
import types
from pathlib import Path

import numpy as np
import pytest

from pendulum_lab.comm import protocol as P
from pendulum_lab.comm.mock_device import MockDevice
from pendulum_lab.control.lqr import LQI_QI, c2d, design_lqi, design_lqr, dlqr, lqi_augment
from pendulum_lab.control.supervisor import LQI_ULIM, Mode, Supervisor
from pendulum_lab.export import gains_header
from pendulum_lab.model.linearize import linearize
from pendulum_lab.model.params import load_params
from pendulum_lab.recorder import _lqi_settings
from pendulum_lab.sim.simulator import SensorModel, simulate_closed_loop

ROOT = Path(__file__).resolve().parents[1]
FW = (ROOT / "firmware" / "esp32_pendulum" / "esp32_pendulum.ino").read_text(encoding="utf-8")
Q, R, TS = [10.0, 1.0, 100.0, 1.0], [[0.1]], 0.002


@pytest.fixture(scope="module")
def p():
    return load_params(ROOT / "config" / "params.json")     # Coulomb sürtünmeli (F_c ≈ 3 N)


@pytest.fixture(scope="module")
def gains(p):
    K0 = design_lqr(p, Q, R, Ts=TS)[0].ravel()
    K1, Ki, _, ev = design_lqi(p, Q, R, LQI_QI, TS)
    return K0, K1.ravel(), Ki, ev


# ------------------------------------------------------------------ tasarım
def test_design_lqi_stable_and_sign(gains):
    K0, K1, Ki, ev = gains
    assert K1.shape == (4,) and ev.shape == (5,)
    assert np.all(np.abs(ev) < 1)
    # θ sola + kuralında K0 < 0; integral x hatasını K0 ile aynı yönde etkiler → Ki < 0
    assert K0[0] < 0 and K1[0] < 0 and Ki < 0
    assert K1[2] > 0 and K1[3] > 0


def test_design_lqi_augmentation_matches_firmware_order(p):
    """z[k+1] = z[k] + Ts·x[k] (ileri Euler: önce u, sonra z) — Supervisor/firmware sırası."""
    Ad, Bd = c2d(*linearize(p), TS)
    Aa, Ba = lqi_augment(Ad, Bd, TS)
    s = np.array([0.1, 0.2, 0.03, -0.1, 0.5])
    nxt = Aa @ s + Ba.ravel() * 1.0
    assert nxt[4] == pytest.approx(0.5 + TS * 0.1)
    np.testing.assert_allclose(nxt[:4], Ad @ s[:4] + Bd.ravel())


def test_design_lqi_small_qi_tends_to_lqr(p, gains):
    K0 = gains[0]
    K1, Ki, _, _ = design_lqi(p, Q, R, 1e-9, TS)
    np.testing.assert_allclose(K1.ravel(), K0, rtol=1e-3, atol=1e-3)
    assert abs(Ki) < 1e-2


def test_design_lqi_rejects_bad_qi(p):
    for q in (0.0, -1.0, float("nan")):
        with pytest.raises(ValueError):
            design_lqi(p, Q, R, q, TS)


def test_design_lqr_unchanged_reference(p):
    """MATLAB uyumu: design_lqr / dlqr dokunulmadı (README'deki K, θ sola + kuralı)."""
    K = design_lqr(p, Q, R, Ts=TS)[0].ravel()
    np.testing.assert_allclose(K, dlqr(*c2d(*linearize(p), TS), Q, R)[0].ravel())


# ------------------------------------------------------------------ Supervisor
def _old_law(K, s, x_ref=0.0):
    th = math.atan2(math.sin(s[2]), math.cos(s[2]))
    return -(K[0] * (s[0] - x_ref) + K[1] * s[1] + K[2] * th + K[3] * s[3])


def test_ki_zero_identical_to_lqr(p, gains):
    K0 = gains[0]
    rng = np.random.default_rng(0)
    sup = Supervisor(p, K0)
    sup.mode = Mode.BALANCE
    for _ in range(300):
        s = [rng.uniform(-0.3, 0.3), rng.uniform(-1, 1), rng.uniform(-0.4, 0.4), rng.uniform(-3, 3)]
        u, m = sup.update(s)
        if m != Mode.BALANCE:
            sup.mode = Mode.BALANCE
            continue
        assert u == max(-p.u_max, min(p.u_max, _old_law(K0, s)))
        assert sup.z == 0.0


def test_integrator_reset_on_balance_entry(p, gains):
    _, K1, Ki, _ = gains
    sup = Supervisor(p, K1, Ki=Ki, swingup_enabled=False)
    sup.mode = Mode.WAIT
    sup.z = 0.05                                # önceki denemeden kalmış birikim
    s = [0.1, 0.0, 0.01, 0.0]
    u, m = sup.update(s)
    assert m == Mode.BALANCE
    assert u == pytest.approx(max(-p.u_max, min(p.u_max, _old_law(K1, s))))   # z = 0 ile
    assert sup.z == pytest.approx(TS * 0.1)
    u2, _ = sup.update(s)
    assert u2 == pytest.approx(_old_law(K1, s) - Ki * TS * 0.1)


def test_conditional_integration_freezes_in_saturation(p, gains):
    _, K1, Ki, _ = gains
    sup = Supervisor(p, K1, Ki=Ki)
    s = [0.2, 0.0, 0.0, 0.0]                    # dz > 0, −Ki·dz > 0 → integral u'yu artırır
    sup.lqi_input(s, +50.0)                     # zaten +doyumda: z donar
    assert sup.z == 0.0
    sup.lqi_input(s, -50.0)                     # −doyumda: integral doyumdan çıkarır → işler
    assert sup.z == pytest.approx(TS * 0.2)
    sup.lqi_input(s, 1.0)                       # doyum yok → işler
    assert sup.z == pytest.approx(2 * TS * 0.2)


def test_integral_clamp(p):
    sup = Supervisor(p, [0, 0, 0, 0], Ki=-10.0, lqi_ulim=1.0)
    for _ in range(5000):
        sup.lqi_input([0.3, 0, 0, 0], 0.0)
    assert sup.z == pytest.approx(0.1)          # |Ki·z| = 1 V
    sup.lqi_ulim = 0.0
    sup.lqi_input([0.3, 0, 0, 0], 0.0)
    assert sup.z == 0.0


def test_set_gain_ki_change_resets(p, gains):
    _, K1, Ki, _ = gains
    sup = Supervisor(p, K1, Ki=Ki)
    sup.z = 0.01
    sup.set_gain(K1, Ki)                        # aynı Ki: korunur
    assert sup.z == 0.01
    sup.set_gain(K1, Ki * 2)
    assert sup.z == 0.0 and sup.Ki == Ki * 2
    sup.set_gain(K1)                            # Ki'siz = LQR
    assert sup.Ki == 0.0
    with pytest.raises(ValueError):
        sup.set_gain(K1, float("inf"))


# ------------------------------------------------------------------ kanıt (sürtünmeli simülasyon, telafi yok)
def _run(p, K, Ki, sensor=None, T=40.0, dist=None):
    sup = Supervisor(p, K, Ki=Ki, Ts=TS)
    sup.mode = Mode.BALANCE
    return simulate_closed_loop(p, sup, [0.2, 0.0, 0.0, 0.0], T, dt=TS, sensor=sensor, disturbance=dist)


def test_lqi_shrinks_friction_limit_cycle(p, gains):
    """LQR: Coulomb sürtünmesi dengede ±~0.115 m limit çevrim (ölü bant) bırakır. LQI: ~±0.034 m."""
    K0, K1, Ki, _ = gains
    r0, r1 = _run(p, K0, 0.0), _run(p, K1, Ki)
    a0 = np.abs(r0.x[r0.t > 20]).max()
    a1 = np.abs(r1.x[r1.t > 20]).max()
    assert a0 > 0.10
    assert a1 < 0.04 and a1 < a0 / 3
    assert set(r1.mode[:-1]) == {"BALANCE"}


def test_lqi_with_sensor_model_and_kick(p, gains):
    """Gerçekçi sensör + Kalman ile de genlik küçülür; 0.5 N·50 ms sarkaç dürtmesinden sonra düşmez,
    ray sınırına (rail_half − 3 cm) yaklaşmaz ve LQR'dan daha az uzaklaşır."""
    K0, K1, Ki, _ = gains
    dist = lambda t: 0.5 if 30.0 <= t < 30.05 else 0.0           # noqa: E731
    res = {}
    for name, K, ki in (("lqr", K0, 0.0), ("lqi", K1, Ki)):
        r = _run(p, K, ki, sensor=SensorModel.for_params(p, seed=1), T=36.0, dist=dist)
        assert set(r.mode[:-1]) == {"BALANCE"}
        res[name] = (np.abs(r.x[(r.t > 15) & (r.t < 30)]).max(), np.abs(r.x[r.t >= 30]).max())
    assert res["lqr"][0] > 0.10 and res["lqi"][0] < 0.05
    assert res["lqi"][1] < p.rail_half - 0.03 - 0.1
    assert res["lqi"][1] < res["lqr"][1]


# ------------------------------------------------------------------ protokol
def test_set_gain_without_ki_is_byte_identical():
    K = [-9.83, -46.64, 101.47, 14.36]
    assert P.encode_command("set_gain", K=K) == (json.dumps({"cmd": "set_gain", "K": K}, separators=(",", ":"))
                                                 + "\n").encode()
    assert json.loads(P.encode_command("set_gain", K=K, Ki=-31.0))["Ki"] == -31.0
    for bad in (float("nan"), 1e5):
        with pytest.raises(P.ProtocolError):
            P.encode_command("set_gain", K=K, Ki=bad)


def test_lqi_ulim_param_limits():
    assert P.SET_PARAM_LIMITS["lqi_ulim"] == (0.0, 24.0)
    P.validate_params({"lqi_ulim": 3.0})
    with pytest.raises(P.ProtocolError):
        P.validate_params({"lqi_ulim": 30.0})


# ------------------------------------------------------------------ sanal ESP32
def _mock():
    out = []
    dev = MockDevice(seed=1, realtime=False)
    dev.output = out.append
    dev.start()
    return dev, out


def _acks(out, cmd):
    return [json.loads(o) for o in out if o.startswith(b'{"ack":"' + cmd.encode())]


def test_mock_reports_lqi_capability():
    dev, out = _mock()
    assert json.loads(out[0])["lqi"] == 1                           # boot
    dev.feed(P.encode_command("ping"))
    dev.step()
    assert _acks(out, "ping")[-1]["lqi"] == 1


def test_mock_set_gain_ki():
    dev, out = _mock()
    K = dev.sup.K.tolist()
    dev.feed(P.encode_command("set_gain", K=K, Ki=-20.0))
    dev.feed(P.encode_command("set_param", lqi_ulim=2.5))
    dev.step()
    assert dev.sup.Ki == -20.0 and dev.sup.lqi_ulim == 2.5
    dev.feed(P.encode_command("set_gain", K=K))                     # Ki'siz → LQR
    dev.step()
    assert dev.sup.Ki == 0.0
    dev.feed(b'{"cmd":"set_gain","K":' + json.dumps(K).encode() + b',"Ki":null}\n')   # firmware: null = yok
    dev.feed(b'{"cmd":"set_gain","K":' + json.dumps(K).encode() + b',"Ki":"a"}\n')
    dev.feed(b'{"cmd":"set_gain","K":' + json.dumps(K).encode() + b',"Ki":1e9}\n')
    dev.step()
    a = _acks(out, "set_gain")
    assert [x["ok"] for x in a[-3:]] == [True, False, False]
    assert dev.sup.Ki == 0.0


# ------------------------------------------------------------------ firmware (metin denetimi; derleme CI'da)
def test_firmware_lqi_matches_supervisor():
    assert '"lqi_ulim", 0.0f, 24.0f' in FW
    assert "KI_LIMIT = 1e4f" in FW and P.KI_LIMIT == 1e4
    assert "#define LQR_KI_INIT 0.0f" in FW                          # eski gains.h → LQI kapalı
    body = FW[FW.index("if (p.Ki != 0.0f)"):]
    body = body[:body.index("lqi_ki_prev = p.Ki;")]
    # Supervisor.lqi_input ile aynı adımlar, aynı sırada
    order = ["prev_mode != BALANCE || p.Ki != lqi_ki_prev", "u -= p.Ki * lqi_z",
             "dt * (x - p.x_ref)", "fabsf(u) >= p.u_max && -p.Ki * dz * u > 0", "p.lqi_ulim / fabsf(p.Ki)"]
    idx = [body.index(o) for o in order]
    assert idx == sorted(idx)
    # sıfırlama ve kıstırma ifadelerinin kendisi (yalnız sıra değil)
    assert "lqi_z = 0;" in body and "clampf(lqi_z + dz, -zmax, zmax)" in body
    assert "const float dz = dt * (x - p.x_ref);" in body
    assert re.search(r'\\"theta\\":\\"sol\\",\\"lqi\\":1', FW)          # ping
    assert re.search(r'\\"Ts\\":%\.4f,\\"lqi\\":1\}', FW)                # boot


# ------------------------------------------------------------------ gains.h
def test_gains_header_unchanged_when_off(p, gains):
    K0, K1, Ki, _ = gains
    off = gains_header(p, K0, TS, Q=Q, R=R)
    assert "LQR_KI_INIT" not in off and "LQI_ULIM" not in off
    strip = lambda h: [ln for ln in h.splitlines() if not re.match(r"// \d{4}-", ln)]     # noqa: E731
    assert strip(gains_header(p, K0, TS, Q=Q, R=R, Ki=0.0)) == strip(off)
    on = gains_header(p, K1, TS, Q=Q, R=R, Ki=Ki, lqi_ulim=2.5)
    assert re.search(rf"#define LQR_KI_INIT\s+{Ki:.6f}f", on)
    assert re.search(r"#define LQI_ULIM\s+2\.5000f", on)


# ------------------------------------------------------------------ kayıttan oynatma
def test_replay_lqi_settings():
    assert _lqi_settings({}) == (0.0, LQI_ULIM)
    assert _lqi_settings({"Ki": -5.0, "lqi_ulim": 2.0}) == (-5.0, 2.0)
    assert _lqi_settings({"Ki": -5.0, "device_acknowledged_settings": {"K": [1, 2, 3, 4]}})[0] == 0.0
    assert _lqi_settings({"device_acknowledged_settings": {"K": [1, 2, 3, 4], "Ki": -7.0}})[0] == -7.0


# ------------------------------------------------------------------ arayüz durumu
def test_appstate_lqi_push(monkeypatch):
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    QtWidgets = pytest.importorskip("PyQt5.QtWidgets")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    from gui.state import AppState

    st = AppState(ROOT / "config" / "params.json")
    assert st.lqi_enabled is False and st.Ki == 0.0
    assert "Ki" not in st.get_metadata()
    sent = []
    monkeypatch.setattr(st, "send", lambda cmd, **f: sent.append((cmd, f)) or True)
    st.reader = types.SimpleNamespace(transport=None)
    st.device_info_seen, st.device_theta, st.device_Ts = True, P.THETA_CONVENTION, st.Ts

    assert st.push_to_device(force=True)
    assert ("set_gain", {"K": st.K.tolist()}) in sent                 # kapalı: Ki gitmez
    assert not any("lqi_ulim" in f for _, f in sent)

    st.lqi_enabled = True
    st.compute_gains()
    assert st.Ki < 0 and st.get_metadata()["Ki"] == st.Ki
    sent.clear()
    st.device_lqi = False
    assert not st.push_to_device(force=True)                         # cihaz LQI bilmiyor: K gitmez
    assert not any(c == "set_gain" for c, _ in sent)
    st.on_device_info({"Ts": st.Ts, "theta": P.THETA_CONVENTION, "lqi": 1}, boot=False)
    assert st.device_lqi
    sent.clear()
    assert st.push_to_device(force=True)
    assert ("set_gain", {"K": st.K.tolist(), "Ki": st.Ki}) in sent
    assert ("set_param", {"lqi_ulim": st.lqi_ulim}) in sent
    assert app is not None


def test_design_tab_lqi_toggle():
    import os
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    QtWidgets = pytest.importorskip("PyQt5.QtWidgets")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    from gui import design_tab
    from gui.state import AppState

    st = AppState(ROOT / "config" / "params.json")
    tab = design_tab.DesignTab(st)
    K_lqr = st.K.copy()
    assert not tab.w_lqi.isChecked() and not tab.w_qi.isEnabled()
    tab.w_lqi.setChecked(True)
    assert tab.w_qi.isEnabled()
    assert tab.calculate()
    assert st.lqi_enabled and st.Ki < 0 and not np.allclose(st.K, K_lqr)
    assert "Ki =" in tab.report.toPlainText()
    tab.w_lqi.setChecked(False)
    assert tab.calculate()
    assert st.Ki == 0.0 and np.allclose(st.K, K_lqr)
    assert app is not None


def test_step_response_with_ki(p, gains):
    """Basamak yanıtı LQI'de Ki'yi kullanır: kalıcı hata yine 0'a gider; Ki = 0 iken eski hesapla aynı."""
    from pendulum_lab.analysis.linear import StateSpace
    K0, K1, Ki, _ = gains
    ss = StateSpace.from_params(p)
    t, y0 = ss.closed_loop_step_discrete(K0, TS, 8.0, 0.1)
    _, y0b = ss.closed_loop_step_discrete(K0, TS, 8.0, 0.1, Ki=0.0)
    np.testing.assert_array_equal(y0, y0b)
    _, y1 = ss.closed_loop_step_discrete(K1, TS, 8.0, 0.1, Ki=Ki)
    assert abs(y1[-1, 0] - 0.1) < 1e-3 and np.all(np.isfinite(y1))


def test_replay_snapshot_lqi_off_clears_stale_ki():
    """Kayıt LQI açıkken başlayıp sonra LQI kapatılırsa oynatma eski Ki'yi kullanmamalı."""
    from pendulum_lab.recorder import RecordedSession, _settings_at_row
    sess = types.SimpleNamespace(meta={"Ki": -31.0, "lqi_enabled": True, "lqi_ulim": 3.0},
                                 events=[{"_row": 5, "kind": "pc_design_snapshot", "settings": {"K": [1, 2, 3, 4]}}])
    meta, _ = _settings_at_row(sess, 10)
    assert "Ki" not in meta and _lqi_settings(meta)[0] == 0.0
    meta, _ = _settings_at_row(sess, 2)           # anlık görüntüden önce: hâlâ LQI
    assert _lqi_settings(meta)[0] == -31.0
    assert RecordedSession is not None
