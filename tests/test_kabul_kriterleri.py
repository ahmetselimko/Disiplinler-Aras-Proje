"""Kabul kriterleri (docs/kabul_kriterleri.md): simülasyonla ve sanal ESP32 ile doğrulanabilenler.

Eşikler aşağıda sabit; belgedeki tabloyla aynı olmalı (test_doc_thresholds_match_tests denetler). Ayarlar arayüzün
varsayılanları (Q, R, Ts, yakalama/bırakma, E_ratio) ve config/params.json; sensör 12-bit açı + 44 CPR enkoder
kuantalaması, dik bölgede Kalman (firmware gibi). Her uzun koşu modül başına bir kez yapılır (~30 s).
"""
import copy
import inspect
import math
import re
from pathlib import Path

import numpy as np
import pytest

import tools_path  # noqa: F401  (tools/ içe aktarılabilsin)
from rapor_sekilleri import classify

from pendulum_lab import load_params
from pendulum_lab.analysis.sensitivity import evaluate_result
from pendulum_lab.comm import protocol as P
from pendulum_lab.comm.mock_device import MockDevice
from pendulum_lab.control.lqr import design_lqr
from pendulum_lab.control.supervisor import CATCH_DEG, RELEASE_DEG, Mode, Supervisor
from pendulum_lab.control.swingup import EnergySwingUp
from pendulum_lab.sim.simulator import SensorModel, simulate_closed_loop

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "docs" / "kabul_kriterleri.md"

# ------------------------------------------------------------------ eşikler (belgeyle aynı)
Q, R, TS = (10.0, 1.0, 100.0, 1.0), 0.1, 0.002     # arayüz varsayılanları (gui/state.py, rapor_sekilleri.py)
AC1_TH0_DEG = 5.0           # dengede başlangıç açısı
AC3_TH0_DEG = 180.0         # aşağıdan kalkış başlangıcı
AC1_TH_DEG = 2.0            # dengede kalıcı |θ|
AC1_T, AC1_WINDOW = 10.0, 2.0   # 10 s koşu, son 2 s değerlendirilir
AC2A_X_M = 0.15             # dengede kalıcı |x|, bugünkü kabul (Coulomb ölü bandı ≈ 0.13 m)
AC2B_X_M = 0.05             # hedef: dengede sürtünme telafisi / LQI gelince
AC3_CATCH_S = 6.0           # aşağıdan LQR'a geçiş
AC3_T = 20.0
AC4_F_N, AC4_DUR_S, AC4_AT_S = 0.5, 0.05, 1.0   # sarkaca dürtme
AC4_RECOVER_S = 1.0         # dürtme bitişinden itibaren ±2°'ye dönüş
AC4_T = 6.0
AC6_TIMEOUT_S = 1.0         # bağlantı bekçisi (protocol.LINK_TIMEOUT_S)
AC6_TOL_S = 0.01            # algılama payı: satır sonraki adımda sayılır, bekçi '>' ile tetiklenir (ölçülen 1.004 s)
AC8_DEV = (-0.05, 0.05)     # m ve l birlikte
AC8_T = 15.0
AC9_HOME_ERR_M = 0.003
SOFT_MARGIN = inspect.signature(Supervisor).parameters["soft_margin"].default   # yazılımsal ray payı


@pytest.fixture(scope="module")
def p():
    return load_params(ROOT / "config" / "params.json")


@pytest.fixture(scope="module")
def K(p):
    return design_lqr(p, Q, R, Ts=TS)[0]


def _sim(p_ctrl, K, real, s0, T, dist=None):
    sup = Supervisor(copy.deepcopy(p_ctrl), K, swingup=EnergySwingUp(), catch_deg=CATCH_DEG, release_deg=RELEASE_DEG)
    sup.start()
    r = simulate_closed_loop(real, sup, s0, T, dt=TS, sensor=SensorModel.for_params(p_ctrl, seed=0),
                             disturbance=dist, end_stops=True)
    return r, sup


def _deg(th):
    return np.abs(np.degrees(np.arctan2(np.sin(th), np.cos(th))))


@pytest.fixture(scope="module")
def balance_run(p, K):
    return _sim(p, K, p, [0.0, 0.0, math.radians(AC1_TH0_DEG), 0.0], AC1_T)[0]


@pytest.fixture(scope="module")
def swing_run(p, K):
    return _sim(p, K, p, [0.0, 0.0, math.radians(AC3_TH0_DEG), 0.0], AC3_T)[0]


@pytest.fixture(scope="module")
def push_run(p, K):
    def dist(t):
        return AC4_F_N if AC4_AT_S <= t < AC4_AT_S + AC4_DUR_S else 0.0
    return _sim(p, K, p, [0.0, 0.0, 0.0, 0.0], AC4_T, dist)[0]


def _last(r, window):
    return r.t >= r.t[-1] - window


# ------------------------------------------------------------------ AC-1 dik denge
def test_ac1_balance_steady_state_angle(balance_run):
    r = balance_run
    w = _last(r, AC1_WINDOW)
    assert _deg(r.th[w]).max() <= AC1_TH_DEG
    assert set(np.asarray(r.mode)[w]) == {"BALANCE"}
    assert "FAULT" not in r.mode


# ------------------------------------------------------------------ AC-2 dengede araba konumu
def test_ac2a_balance_cart_position_current(balance_run):
    w = _last(balance_run, AC1_WINDOW)
    assert np.abs(balance_run.x[w]).max() <= AC2A_X_M


@pytest.mark.xfail(strict=True, reason="AC-2b hedef: LQR Coulomb sürtünmesini telafi etmiyor, araba ≈ 0.13 m'de "
                                       "kalıyor. Dengede telafi/LQI gelince geçer; o zaman xfail kaldırılmalı.")
def test_ac2b_balance_cart_position_target(balance_run):
    w = _last(balance_run, AC1_WINDOW)
    assert np.abs(balance_run.x[w]).max() <= AC2B_X_M


# ------------------------------------------------------------------ AC-3 aşağıdan kalkış
def test_ac3_swing_up_from_rest(p, swing_run):
    r = swing_run
    m = np.asarray(r.mode)
    assert (m == "BALANCE").any()
    t_catch = float(r.t[np.argmax(m == "BALANCE")])
    assert t_catch <= AC3_CATCH_S
    assert classify(r, evaluate_result(r, p)) == "BAŞARILI"     # bırakmadan dengede, ray payı içinde


# ------------------------------------------------------------------ AC-4 dürtmeden toparlanma
def test_ac4_push_recovery(p, push_run):
    r = push_run
    assert "SWING_UP" not in r.mode and "FAULT" not in r.mode
    out = np.flatnonzero(_deg(r.th) > AC1_TH_DEG)
    assert len(out), "dürtme sarkacı ±2° dışına çıkarmadı: deney geçersiz"
    t_back = float(r.t[out[-1] + 1])
    assert t_back - (AC4_AT_S + AC4_DUR_S) <= AC4_RECOVER_S
    assert evaluate_result(r, p).balanced


# ------------------------------------------------------------------ AC-5 ray güvenliği
def test_ac5_rail_margin_in_nominal_runs(p, balance_run, swing_run, push_run):
    soft = Supervisor(p, np.zeros(4)).soft_margin
    for r in (balance_run, swing_run, push_run):
        assert np.abs(r.x).max() < p.rail_half - soft
        assert "FAULT" not in r.mode


def _mock(p, **kw):
    out = []
    dev = MockDevice(copy.deepcopy(p), realtime=False, seed=1, **kw)
    dev.output = out.append
    dev.start()
    return dev, out


def _steps(dev, seconds, hb_every=None, until=None):
    n_hb = int(round(hb_every / dev.Ts)) if hb_every else 0
    for i in range(int(round(seconds / dev.Ts))):
        if n_hb and i % n_hb == 0:
            dev.feed(P.encode_command("hb"))
        dev.step()
        if until and until():
            return True
    return False


def _faults(out):
    msgs = [P.parse_line(o) for o in out]
    return [m.data["reason"] for m in msgs if isinstance(m, P.Event) and m.name == "fault"]


def _home_and_start(dev, hb_every=None):
    dev.feed(P.encode_command("home"))
    assert _steps(dev, 25, hb_every, until=lambda: dev.homed)
    dev.feed(P.encode_command("start"))
    _steps(dev, 2.0, hb_every)
    assert dev.sup.mode in (Mode.SWING_UP, Mode.BALANCE)


def test_ac5_rail_soft_limit_faults_and_cuts_motor(p):
    dev, out = _mock(p, x0=0.0)
    _home_and_start(dev)
    dev.s[0] = dev.x_offset + p.rail_half - SOFT_MARGIN / 2   # araba yazılımsal sınırın içine girdi
    dev.step()
    assert dev.sup.mode == Mode.FAULT
    assert _faults(out) == ["rail"]                      # yazılımsal sınır, uç sensörü değil
    assert dev._u_prev == 0.0


# ------------------------------------------------------------------ AC-6 bağlantı kopması
def test_ac6_link_loss_faults_within_timeout(p):
    assert P.LINK_TIMEOUT_S <= AC6_TIMEOUT_S
    dev, out = _mock(p, x0=0.0, link_timeout=P.LINK_TIMEOUT_S)
    _home_and_start(dev, hb_every=P.HB_PERIOD_S)
    dev.feed(P.encode_command("hb"))                       # son satır
    k0 = dev.k
    assert _steps(dev, AC6_TIMEOUT_S + 0.5, until=lambda: dev.sup.mode == Mode.FAULT)
    assert (dev.k - k0) * dev.Ts <= AC6_TIMEOUT_S + AC6_TOL_S
    assert _faults(out) == ["link"] and dev._u_prev == 0.0


# ------------------------------------------------------------------ AC-7 acil stop
def test_ac7_estop_same_step_and_blocks_start(p):
    dev, out = _mock(p, x0=0.0)
    _home_and_start(dev)
    dev.feed(P.encode_command("estop"))
    dev.step()
    assert dev.sup.mode == Mode.FAULT and dev._u_prev == 0.0
    assert _faults(out) == ["estop"]
    dev.feed(P.encode_command("start"))
    dev.step()
    assert dev.sup.mode == Mode.FAULT


# ------------------------------------------------------------------ AC-8 model hatası
@pytest.mark.parametrize("dev_ratio", AC8_DEV)
def test_ac8_mass_length_mismatch(p, K, dev_ratio):
    real = copy.deepcopy(p)
    real.m, real.l = p.m * (1 + dev_ratio), p.l * (1 + dev_ratio)
    r = _sim(p, K, real, [0.0, 0.0, math.pi, 0.0], AC8_T)[0]
    assert classify(r, evaluate_result(r, real)) == "BAŞARILI"


# ------------------------------------------------------------------ AC-9 homing tekrarlanabilirliği
@pytest.mark.parametrize("x0", [-0.2, 0.0, 0.25])
def test_ac9_homing_zero_error(p, x0):
    dev, _ = _mock(p, x0=x0)
    dev.feed(P.encode_command("home"))
    assert _steps(dev, 25, until=lambda: dev.homed or dev.sup.mode == Mode.FAULT)
    assert dev.homed and dev.sup.mode == Mode.IDLE
    # sanal koordinatta ray ortası 0: doğru homing x_offset = 0 bırakır (test_uc_sensorleri ile aynı ölçüt).
    # Sanal switch ideal (histerezis/titreşim yok); asıl değer donanımda ölçülür (§3).
    assert abs(dev.x_offset) < AC9_HOME_ERR_M


# ------------------------------------------------------------------ izlenebilirlik: belge ↔ test
def _doc_rows():
    """Yalnız §1 kriter tablosu (§3 donanım planı da `| AC-n |` ile başlar, karıştırılmaz).
    Hücreler kaçışsız `|` ile bölünür (Markdown'daki kaçışlı |x| tek hücrede kalır)."""
    text = DOC.read_text(encoding="utf-8")
    start, end = text.index("## 1."), text.index("## 2.")
    rows = {}
    for line in text[start:end].splitlines():
        m = re.match(r"\|\s*\*{0,2}(AC-\d+[ab]?)\*{0,2}\s*\|", line)
        if m:
            assert m.group(1) not in rows, f"{m.group(1)} tabloda iki kez"
            rows[m.group(1)] = [c.strip() for c in re.split(r"(?<!\\)\|",line.strip().strip("|"))]
    return rows


DOC_COLS = 7   # AC | Ölçüt | Eşik | Gerekçe | Yöntem | Test | Durum


def test_every_automated_criterion_has_a_test():
    rows = _doc_rows()
    assert {f"AC-{n}" for n in range(1, 13) if n != 2} | {"AC-2a", "AC-2b"} == set(rows)
    names = {n for n in globals() if n.startswith("test_ac")}
    cited = set()
    for ac, cells in rows.items():
        assert len(cells) == DOC_COLS, f"{ac}: {len(cells)} sütun"
        method, test_cell = cells[4], cells[5]
        found = re.findall(r"`(test_\w+)`", test_cell)
        if not found:
            assert test_cell == "—" and method == "Donanım", f"{ac}: test yok ama yöntem {method!r}"
            continue
        assert "Simülasyon" in method or "Sanal ESP32" in method, f"{ac}: testli ama yöntem {method!r}"
        prefix = "test_ac" + ac.split("-")[1]
        for name in found:
            assert name in names, f"{ac}: {name} bu dosyada yok"
            assert name.startswith(prefix + "_"), f"{ac}: {name} adı kimlikle uyuşmuyor"
            cited.add(name)
    assert names == cited, f"belgede geçmeyen testler: {sorted(names - cited)}"


def test_doc_thresholds_match_tests():
    """Her eşik kendi AC satırının Eşik sütununda aranır (belgenin başka yerindeki aynı ifade sayılmaz)."""
    rows = _doc_rows()
    need = {
        "AC-1": [f"{AC1_TH0_DEG:g}°'den", f"≤ {AC1_TH_DEG:g}°", f"{AC1_T:g} s koşunun son {AC1_WINDOW:g} s", "mod hep BALANCE, FAULT yok"],
        "AC-2a": [f"≤ {AC2A_X_M:g} m"],
        "AC-2b": [f"≤ {AC2B_X_M * 100:g} cm"],
        "AC-3": [f"θ₀ = {AC3_TH0_DEG:g}°", f"≤ {AC3_CATCH_S:g} s", f"{AC3_T:g} s"],
        "AC-4": [f"{AC4_F_N:g} N × {AC4_DUR_S * 1000:g} ms", f"t = {AC4_AT_S:g} s",
                 f"{AC4_RECOVER_S:g} s içinde ±{AC1_TH_DEG:g}°", "swing-up'a düşmez, FAULT yok"],
        "AC-5": [f"ray − {SOFT_MARGIN:g} m", "aynı adımda FAULT ve u = 0"],
        "AC-7": ["FAULT `estop`, u = 0", "BAŞLAT reddedilir"],
        "AC-6": [f"≤ {AC6_TIMEOUT_S:g} s (+ {AC6_TOL_S * 1000:g} ms", "FAULT `link`, u = 0"],
        "AC-8": [f"±%{AC8_DEV[1] * 100:g}", f"{AC8_T:g} s"],
        "AC-9": [f"< {AC9_HOME_ERR_M * 1000:g} mm"],
    }
    assert AC8_DEV == (-AC8_DEV[1], AC8_DEV[1])
    for ac, needles in need.items():
        cells = rows[ac]
        where = cells[1] + " " + cells[2]          # Ölçüt + Eşik
        for needle in needles:
            assert needle in where, f"{ac} satırında yok: {needle!r}"


def test_doc_conditions_match_code(p):
    """Belgenin "Koşullar" paragrafındaki ayarlar kodun varsayılanlarıyla aynı."""
    from pendulum_lab.comm.mock_device import DEFAULT_Q, DEFAULT_R
    assert tuple(DEFAULT_Q) == Q and DEFAULT_R == R
    assert Supervisor(p, np.zeros(4)).soft_margin == SOFT_MARGIN
    head = DOC.read_text(encoding="utf-8").split("## 1.")[0]
    for needle in ("Q = diag(" + ", ".join(f"{q:g}" for q in Q) + ")", f"R = {R:g}", f"Ts = {TS * 1000:g} ms",
                   f"yakalama {CATCH_DEG:g}° / bırakma {RELEASE_DEG:g}°", f"E_ratio {EnergySwingUp().E_ratio:g}",
                   f"ray ±{p.rail_half:.2f} m", f"ray payı {SOFT_MARGIN:g} m"):
        assert needle in head, f"Koşullar'da yok: {needle!r}"
