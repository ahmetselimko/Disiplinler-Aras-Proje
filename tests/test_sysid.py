"""Sistem tanılama: basamak testi komutu (sanal ESP32 + firmware eşliği) ve kestirim araçları.

Sentetik veri: sanal ESP32'nin fiziği bilinen 'gerçek' parametrelerle (params.json'dan kaydırılmış) çalışır,
enkoder ve AS5600 nicemlemesi + Gauss gürültüsü eklenir; araçlar parametreleri tolerans içinde geri bulmalı.
"""

import copy
import json
import math
import os
import re
from pathlib import Path

import numpy as np
import pytest

from pendulum_lab.analysis import sysid as S
from pendulum_lab.comm import protocol as P
from pendulum_lab.control import step_test as ST
from pendulum_lab.control.supervisor import MODE_CODES, Mode
from pendulum_lab.model.params import load_params
from pendulum_lab.recorder import Recorder, load_recording

from sysid_data import ROOT, make_device, run, step_recording, swing_recording, true_params

FIRMWARE = ROOT / "firmware" / "esp32_pendulum" / "esp32_pendulum.ino"


@pytest.fixture(scope="module")
def truth():
    return true_params()


@pytest.fixture(scope="module")
def steps(truth):
    return step_recording(truth)


@pytest.fixture(scope="module")
def swing(truth):
    return S.fit_free_swing(swing_recording(truth))


def _acks(out, cmd):
    return [json.loads(o) for o in out if f'"ack":"{cmd}"'.encode() in o]


def _events(out, name):
    return [json.loads(o) for o in out if f'"evt":"{name}"'.encode() in o]


# ------------------------------------------------------------ cihaz komutu
def test_step_runs_both_directions_and_returns_to_idle(truth, steps):
    session, out = steps
    assert all(a["ok"] for a in _acks(out, "step"))
    ev = _events(out, "step")
    assert len(ev) == 3 and all(e["ok"] for e in ev)
    u = session.u[np.array(session.mode) == "STEP"]
    for V in (2.0, 3.5, 5.0):
        assert np.any(np.isclose(u, V)) and np.any(np.isclose(u, -V))
    assert set(np.round(np.abs(u[u != 0]), 3)) == {2.0, 3.5, 5.0}     # yalnız ±V ve 0 (açık çevrim)
    assert session.mode[-1] == "IDLE"
    assert np.max(np.abs(session.x)) < ST.ST_TRAVEL + 0.02


@pytest.mark.parametrize("fields, msg", [
    ({"V": 7.0, "dur": 0.5}, "V aralık dışı"),
    ({"V": 0.2, "dur": 0.5}, "V aralık dışı"),
    ({"dur": 0.5}, "V aralık dışı"),
    ({"V": 3.0, "dur": 2.0}, "dur aralık dışı"),
])
def test_step_rejects_bad_fields(truth, fields, msg):
    dev, out = make_device(truth)
    dev.feed(P.encode_command("step", **fields))
    dev.step()
    a = _acks(out, "step")[-1]
    assert not a["ok"] and msg in a["msg"] and dev.sup.mode == Mode.IDLE


def test_step_rejected_unless_homed_centered_and_still(truth):
    dev, out = make_device(truth)
    dev.homed = False
    dev.feed(P.encode_command("step", V=3.0, dur=0.3))
    dev.step()
    assert "önce home" in _acks(out, "step")[-1]["msg"]

    dev, out = make_device(truth)
    dev.s[0] = truth.rail_half - ST.ST_TRAVEL - ST.ST_X_MARGIN + 0.02
    run(dev, out, 0.05)
    dev.feed(P.encode_command("step", V=3.0, dur=0.3))
    dev.step()
    assert "ortada değil" in _acks(out, "step")[-1]["msg"]

    dev, out = make_device(truth)
    dev.s[2] = math.pi - 0.8
    run(dev, out, 0.02)
    dev.feed(P.encode_command("step", V=3.0, dur=0.3))
    dev.step()
    assert "sarkaç" in _acks(out, "step")[-1]["msg"] and dev.sup.mode == Mode.IDLE

    dev, out = make_device(truth)
    dev.p.u_max = 2.0
    dev.feed(P.encode_command("step", V=3.0, dur=0.3))
    dev.step()
    assert "u_max" in _acks(out, "step")[-1]["msg"]


def test_step_rail_fault_stop_and_estop(truth):
    dev, out = make_device(truth)
    dev.feed(P.encode_command("step", V=3.0, dur=0.5))
    run(dev, out, 0.05)
    assert dev.sup.mode == Mode.STEP
    dev.s[0] = truth.rail_half - 0.02                  # araba (ör. kayış atladı) ray sınırına geldi
    run(dev, out, 0.01)
    assert dev.sup.mode == Mode.FAULT and _events(out, "fault")[-1]["reason"] == "rail"

    dev, out = make_device(truth)
    dev.feed(P.encode_command("step", V=3.0, dur=0.5))
    run(dev, out, 0.05)
    dev.feed(P.encode_command("stop"))
    dev.step()
    assert dev.sup.mode == Mode.IDLE and not _events(out, "step")

    dev, out = make_device(truth)
    dev.feed(P.encode_command("step", V=3.0, dur=0.5))
    run(dev, out, 0.05)
    dev.feed(P.encode_command("estop"))
    dev.step()
    assert dev.sup.mode == Mode.FAULT


def test_step_link_watchdog(truth):
    dev, out = make_device(truth)
    dev.link_timeout = P.LINK_TIMEOUT_S
    dev.feed(P.encode_command("step", V=2.0, dur=1.0))
    run(dev, out, P.LINK_TIMEOUT_S + 0.1)
    assert dev.sup.mode == Mode.FAULT and _events(out, "fault")[-1]["reason"] == "link"


def test_firmware_step_matches_python():
    src = FIRMWARE.read_text(encoding="utf-8")
    for name in [n for n in dir(ST) if n.startswith("ST_")]:
        m = re.search(rf"static const float {name} = ([\d.]+)f;", src)
        assert m, name
        assert float(m.group(1)) == getattr(ST, name), name
    # ret metinleri: Python check_args/start_block_reason ile aynı
    for reason in (ST.check_args(9.0, 0.5, 12.0), ST.check_args(3.0, 5.0, 12.0), ST.check_args(3.0, 0.5, 2.0),
                   "araba ortada değil: önce KALİBRE ET", "araba hareket ediyor: durmasını bekleyin",
                   "sarkaç aşağıda ve hareketsiz olmalı", ST.ERR_SWING, ST.ERR_SETTLE):
        assert f'"{reason}"' in src or f"= \"{reason}\"" in src, reason
    assert '"step"' in src and "mode == STEP" in src
    names = re.search(r"MODE_NAMES\[\] = \{([^}]*)\}", src).group(1)
    assert [s.strip().strip('"') for s in names.split(",")] == [m.value for m in Mode]
    assert "step" in P.COMMANDS and "step" not in P.SIM_ONLY_COMMANDS


# ------------------------------------------------------------ araba / motor kestirimi
def test_cart_fit_recovers_known_parameters(truth, steps):
    session, _ = steps
    segs = S.step_segments(session)
    assert len(segs) == 3
    fit = S.fit_cart_steps(segs, truth.M_eff + truth.m)
    assert fit.alpha == pytest.approx(truth.motor.alpha, rel=0.05)
    assert fit.b_t == pytest.approx(truth.motor.beta + truth.b_cart, rel=0.10)
    assert fit.F_c == pytest.approx(truth.F_coulomb, rel=0.15)
    assert fit.rmse_x < 5e-4 and not fit.warnings
    sp = S.split_motor(fit, truth, R=truth.motor.R)              # R "multimetreyle" doğru ölçüldü
    assert sp.Kt == pytest.approx(truth.motor.Kt, rel=0.05)
    assert sp.T_f == pytest.approx(truth.motor.T_f, rel=0.15)


def test_cart_fit_is_independent_of_initial_guess(truth, steps):
    segs = S.step_segments(steps[0])
    base = load_params(ROOT / "config" / "params.json")
    a = S.fit_cart_steps(segs, truth.M_eff + truth.m)
    b = S.fit_cart_steps(segs, truth.M_eff + truth.m,
                         guess=(base.motor.alpha, base.motor.beta + base.b, base.F_coulomb))
    assert b.alpha == pytest.approx(a.alpha, rel=0.01) and b.F_c == pytest.approx(a.F_c, rel=0.03)


def test_zero_friction_guess_does_not_crash(truth, steps):
    """İnceleme tur 1 (B2): parametre dosyasında T_f = 0 → ilk tahmin sınır dışı kalmamalı."""
    fit = S.fit_cart_steps(S.step_segments(steps[0]), truth.M_eff + truth.m, guess=(2.0, 50.0, 0.0))
    assert fit.F_c == pytest.approx(truth.F_coulomb, rel=0.15)


def test_mock_rejects_non_numeric_fields_like_firmware(truth):
    """İnceleme tur 1 (B5): firmware is<float>() ister; "3" ve null reddedilir, cihaz çökmez."""
    for V in ("3", None, True):
        dev, out = make_device(truth)
        dev.feed(json.dumps({"cmd": "step", "V": V, "dur": 0.3}).encode() + b"\n")
        dev.step()
        a = _acks(out, "step")[-1]
        assert not a["ok"] and "V aralık dışı" in a["msg"]


def test_single_voltage_warns(truth):
    session, _ = step_recording(truth, voltages=(3.0,))
    fit = S.fit_cart_steps(S.step_segments(session), truth.M_eff + truth.m)
    assert any("iki farklı V" in w for w in fit.warnings)


def test_split_without_R_keeps_model_behaviour(truth, steps):
    fit = S.fit_cart_steps(S.step_segments(steps[0]), truth.M_eff + truth.m)
    base = load_params(ROOT / "config" / "params.json")
    sp = S.split_motor(fit, base)
    m = copy.deepcopy(base.motor)
    m.R, m.Kt, m.Ke = sp.R, sp.Kt, sp.Ke
    assert m.alpha == pytest.approx(fit.alpha, rel=1e-9)               # model aynı α ve β'yı görür
    assert m.beta + base.b == pytest.approx(fit.b_t, rel=1e-9)
    assert not sp.R_measured and sp.warnings


def test_simulate_cart_sticks_below_friction():
    t = np.arange(0, 0.5, 0.002)
    x, v = S.simulate_cart(t, np.full_like(t, 1.0), 0.0, 0.0, a=2.0, c=30.0, f_pos=2.5, f_neg=2.5)
    assert np.all(x == 0.0) and np.all(v == 0.0)
    x, v = S.simulate_cart(t, np.full_like(t, 2.0), 0.0, 0.0, a=2.0, c=30.0, f_pos=2.5, f_neg=2.5)
    assert v[-1] == pytest.approx((4.0 - 2.5) / 30.0, rel=1e-3)


# ------------------------------------------------------------ sarkaç kestirimi
def test_swing_frequency_and_damping(truth, swing):
    assert swing.omega_n == pytest.approx(truth.omega_n, rel=0.005)
    est = S.pendulum_from_swing(swing, truth.m, l=truth.l)            # l dengeleyerek ölçüldü
    assert est.J == pytest.approx(truth.J, rel=0.01)
    assert est.I == pytest.approx(truth.I, rel=0.05)
    assert est.c == pytest.approx(truth.c, rel=0.20)
    assert swing.cart_travel < 0.002 and not swing.warnings


def test_two_swings_recover_l_and_I_without_cad(truth, swing):
    dm, L = 0.03, 0.05                                                # pivota yakın 30 g
    p2 = copy.deepcopy(truth)
    p2.m = truth.m + dm
    p2.l = (truth.m * truth.l + dm * L) / p2.m
    p2.I = truth.J + dm * L ** 2 - p2.m * p2.l ** 2
    fit2 = S.fit_free_swing(swing_recording(p2, seed=5))
    est = S.pendulum_from_two_swings(swing, fit2, truth.m, dm, L)
    assert est.l == pytest.approx(truth.l, rel=0.02)
    assert est.I == pytest.approx(truth.I, rel=0.10)
    assert not est.warnings


def test_single_swing_with_I_warns_about_conditioning(truth, swing):
    est = S.pendulum_from_swing(swing, truth.m, I=truth.I, l_hint=truth.l)
    assert est.l == pytest.approx(truth.l, rel=0.05)
    assert any("duyarlı" in w for w in est.warnings)                 # I ≈ m·l²: iki kök yakın


def test_swing_warns_when_cart_moves(truth):
    t = np.arange(0, 20, 0.002)
    th = math.pi + 0.2 * np.exp(-0.1 * t) * np.cos(6.8 * t)
    x = 0.005 * np.sin(0.3 * t)
    fit = S.fit_free_swing(t=t, th=th, x=x)
    assert fit.omega_n == pytest.approx(math.sqrt(6.8 ** 2 + 0.01), rel=0.01)
    assert any("hareket etti" in w for w in fit.warnings)


# ------------------------------------------------------------ çıktı ve uçtan uca araç
def test_propose_params_is_valid_and_clears_placeholder_only_when_complete(truth, steps, swing):
    base = load_params(ROOT / "config" / "params.json")
    fit = S.fit_cart_steps(S.step_segments(steps[0]), truth.M_eff + truth.m)
    sp = S.split_motor(fit, base, R=truth.motor.R)
    pend = S.pendulum_from_swing(swing, truth.m, l=truth.l)
    d, rows = S.propose_params(base, fit, sp, None, M=truth.M)
    assert d["placeholder"] is True and {r[0] for r in rows} >= {"M", "motor.Kt", "motor.T_f", "b"}
    d, rows = S.propose_params(base, fit, sp, pend, M=truth.M, source="x.csv", m_measured=True)
    assert d["placeholder"] is False and "x.csv" in d["_aciklama"]
    # inceleme tur 1–2: ölçülmemiş girdiyle placeholder kalkmaz
    kw = {"m_measured": True}
    assert S.propose_params(base, fit, sp, pend, M=None, **kw)[0]["placeholder"] is True            # M tartılmadı
    assert S.propose_params(base, fit, S.split_motor(fit, base), pend, M=truth.M, **kw)[0]["placeholder"] is True
    rough = S.pendulum_from_swing(swing, truth.m, I=truth.I, l_hint=truth.l)
    assert S.propose_params(base, fit, sp, rough, M=truth.M, **kw)[0]["placeholder"] is True        # l kaba
    assert S.propose_params(base, fit, sp, pend, M=truth.M)[0]["placeholder"] is True              # m tartılmadı
    assert d["motor"]["gear"] == base.motor.gear and d["l"] == truth.l


def _to_csv(session, path):
    rec = Recorder(path, {"kaynak": "sentetik (test)"})
    rec.write_rows([(t, x, dx, th, dth, u, MODE_CODES[Mode(m)], math.nan)
                    for t, x, dx, th, dth, u, m in zip(session.t, session.x, session.dx, session.th, session.dth,
                                                        session.u, session.mode)])
    rec.close()


def test_cli_end_to_end(tmp_path, truth, steps, capsys):
    import tools_path  # noqa: F401  (tools/ içe aktarılabilir)
    import sistem_tanilama

    _to_csv(steps[0], tmp_path / "basamak.csv")
    _to_csv(swing_recording(truth), tmp_path / "salinim.csv")
    rec = load_recording(tmp_path / "basamak.csv")
    assert "STEP" in rec.mode
    out = tmp_path / "params_olculen.json"
    rc = sistem_tanilama.main(["--basamak", str(tmp_path / "basamak.csv"), "--M", str(truth.M), "--m", str(truth.m),
                               "--R", str(truth.motor.R), "--salinim", str(tmp_path / "salinim.csv"),
                               "--l", str(truth.l), "--yaz", str(out)])
    assert rc == 0
    d = json.loads(out.read_text(encoding="utf-8"))
    p = load_params(out)
    assert p.motor.alpha == pytest.approx(truth.motor.alpha, rel=0.05)
    assert p.J == pytest.approx(truth.J, rel=0.01) and d["placeholder"] is False
    assert (tmp_path / "tanilama_araba.png").exists() and (tmp_path / "tanilama_sarkac.png").exists()
    assert sistem_tanilama.main(["--salinim", str(tmp_path / "salinim.csv"), "--yaz", str(out)]) == 1   # üzerine yazmaz
    # veri hatası traceback değil, açık mesaj ve çıkış kodu 2 (salınım kaydında salınım yok)
    assert sistem_tanilama.main(["--salinim", str(tmp_path / "basamak.csv"), "--l", "0.1"]) == 2
    assert "Önerilen" in capsys.readouterr().out


def test_gui_step_button_sends_command(monkeypatch):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    QtWidgets = pytest.importorskip("PyQt5.QtWidgets")
    from gui.live_tab import LiveTab
    from gui.state import AppState

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])   # referans tutulmalı (yoksa çöker)
    tab = LiveTab(AppState(ROOT / "config" / "params.json"))
    sent = []
    monkeypatch.setattr(tab.state, "send", lambda cmd, **f: sent.append((cmd, f)) or True)
    monkeypatch.setattr(QtWidgets.QMessageBox, "question", lambda *a, **k: QtWidgets.QMessageBox.Yes)
    tab.step_V.setValue(4.0)
    tab.step_dur.setValue(300)
    tab.step_test()
    assert sent == [("set_param", {"telemetry_hz": 500}), ("step", {"V": 4.0, "dur": 0.3})]
    tab.handle_message(P.Event("step", {"ok": True, "V": 4.0, "dur": 0.3}))
    assert sent[-1] == ("set_param", {"telemetry_hz": 200})
    # inceleme tur 1 (B1): reddedilen, FAULT'la ya da DURDUR'la biten testte de 200 Hz'e döner (bir kez)
    for end in (lambda: tab.handle_message(P.Ack("step", False, "araba ortada değil")),
                lambda: tab.handle_message(P.Event("fault", {"reason": "rail"})),
                lambda: tab.send_mode_cmd("stop")):
        sent.clear()
        tab.step_test()
        end()
        assert sent.count(("set_param", {"telemetry_hz": 200})) == 1
    sent.clear()
    tab.handle_message(P.Event("fault", {"reason": "rail"}))            # test yokken hız komutu gitmez
    assert sent == []
    # tur 2: test sürerken ikinci basış hiçbir şey göndermez (ret 200 Hz'e döndürüp kaydı bozmasın)
    tab.step_test()
    sent.clear()
    tab.step_test()
    assert sent == []
    # tur 2: test sırasında bağlantı koptu → yeniden bağlanınca 200 Hz gönderilir (bir kez)
    tab._on_conn(False)
    tab._on_conn(True)
    assert sent == [("set_param", {"telemetry_hz": 200})]
    tab._on_conn(False)
    tab._on_conn(True)
    assert len(sent) == 1 and tab.b_step.isEnabled()
    # tur 3: step olayı kaybolursa zaman aşımında 200 Hz'e dönülür, düğme yeniden çalışır
    tab.step_test()
    sent.clear()
    tab._step_deadline = 0.0
    tab.refresh(None)
    assert sent == [("set_param", {"telemetry_hz": 200})] and not tab._step_fast
    tab._on_conn(False)
    assert not tab.b_step.isEnabled() and app is not None             # bağlı değilken kapalı
