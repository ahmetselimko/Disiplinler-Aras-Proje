"""LQR / kutup yerleştirme / kaskad PID karşılaştırması (pendulum_lab.control.alternatifler, analysis.kontrolcu_kiyas)."""
import json
import math
from pathlib import Path

import numpy as np
import pytest

import tools_path  # noqa: F401
from pendulum_lab.analysis.kontrolcu_kiyas import build_controllers, param_samples, run_case
from pendulum_lab.control.alternatifler import (CascadeGains, CascadePIDSupervisor, cascade_e_vec,
                                                cascade_equivalent_K, closed_loop_matrix, design_pole_placement,
                                                pp_itae_poles, pp_zeta_poles, select_cascade_pid,
                                                stability_margins, tune_cascade_pid)
from pendulum_lab.control.lqr import c2d, design_lqr
from pendulum_lab.control.supervisor import Mode
from pendulum_lab.model.linearize import linearize
from pendulum_lab.model.params import load_params

ROOT = Path(__file__).resolve().parents[1]
TS = 0.002


@pytest.fixture(scope="module")
def p():
    return load_params(ROOT / "config/params.json")


@pytest.fixture(scope="module")
def specs(p):
    return {s.name: s for s in build_controllers(p, TS)}


def test_pole_placement_places_requested_discrete_poles(p):
    K, _, ev = design_lqr(p, [10, 1, 100, 1], .1, Ts=TS)
    lqr_c = np.log(ev.astype(complex)) / TS
    for poles in (pp_zeta_poles(lqr_c), pp_itae_poles(13.3)):
        Kp, got = design_pole_placement(p, poles, TS)
        want = np.exp(np.asarray(poles) * TS)
        assert np.allclose(np.sort_complex(got), np.sort_complex(want), atol=1e-8)
    # PP-ζ: kutup çarpımı LQR ile aynı (karşılaştırılabilir seçim)
    assert np.prod(np.abs(pp_zeta_poles(lqr_c))) == pytest.approx(np.prod(np.abs(lqr_c)), rel=1e-9)


def test_cascade_tuning_hits_its_pole_targets(p):
    g, info = tune_cascade_pid(p, separation=20.0)
    A, B = linearize(p)
    poles = np.array(info["poles_c"])
    w_o = info["w_out"]
    target = complex(-0.7 * w_o, w_o * math.sqrt(1 - .49))
    assert np.min(np.abs(poles - target)) < 1e-6
    assert np.all(poles.real < 0)


def test_selected_cascade_meets_documented_rule(p):
    g, info = select_cascade_pid(p, TS)
    assert info["margins"]["phase_margin_deg"] >= 30.0
    # daha küçük ayrımlar kuralı sağlamamış olmalı (ilk sağlayan seçilir)
    i = [t["separation"] for t in info["tried"]].index(info["separation"])
    assert all(not (t["stable"] and t["phase_margin_deg"] >= 30) for t in info["tried"][:i])


def test_all_controllers_stable_in_discrete_linear_model(p, specs):
    A, B = linearize(p)
    Ad, Bd = c2d(A, B, TS)
    for s in specs.values():
        if s.kind == "pid":
            M = closed_loop_matrix(Ad, Bd, s.K, s.gains.Ki_th, cascade_e_vec(s.gains), TS)
        else:
            M = closed_loop_matrix(Ad, Bd, s.K)
        assert np.max(np.abs(np.linalg.eigvals(M))) < 1.0, s.name


def test_margins_lqr_reference(p, specs):
    m = specs["LQR"].margins
    assert m["gain_min"] < 0.55 and m["gain_max"] > 10      # LQR'nin bilinen ~[0.5, ∞) kazanç payına yakın
    assert m["phase_margin_deg"] > 55
    A, B = linearize(p)
    Ad, Bd = c2d(A, B, TS)
    d = m["delay_margin_steps"]
    assert np.max(np.abs(np.linalg.eigvals(closed_loop_matrix(Ad, Bd, specs["LQR"].K, delay=d)))) < 1
    assert np.max(np.abs(np.linalg.eigvals(closed_loop_matrix(Ad, Bd, specs["LQR"].K, delay=d + 1)))) >= 1


def test_cascade_equivalent_K_matches_law_without_integral(p):
    g = CascadeGains(100.0, 10.0, 0.0, 0.1, 0.4, th_ref_max_deg=90.0)
    sup = CascadePIDSupervisor(p, g, dt=TS, swingup_enabled=False)
    s = [0.05, -0.1, 0.02, 0.3]
    assert sup.lqr_input(s) == pytest.approx(-(cascade_equivalent_K(g) @ np.array(s)).item())


def test_pid_sign_left_lean_moves_cart_left(p, specs):
    """θ sola (+) yatıkken PID, LQR gibi arabayı sola (u < 0) sürer."""
    sup = specs["PID kaskad"].supervisor(p, TS)
    u, mode = sup.update([0.0, 0.0, math.radians(3), 0.0])
    assert mode == Mode.BALANCE and u < 0
    lqr = specs["LQR"].supervisor(p, TS)
    assert np.sign(lqr.update([0.0, 0.0, math.radians(3), 0.0])[0]) == np.sign(u)


def test_pid_integral_resets_on_entry_and_freezes_at_saturation(p, specs):
    sup = specs["PID kaskad"].supervisor(p, TS)
    sup.integ = 5.0                                   # eski bir değer
    sup.update([0.0, 0.0, math.radians(1), 0.0])      # WAIT → BALANCE geçişi
    assert abs(sup.integ) < 1e-3
    before = sup.integ
    u, _ = sup.update([0.0, 0.0, math.radians(14), 0.0])   # büyük açı → doyum
    assert abs(u) == pytest.approx(p.u_max)
    assert sup.integ == before


@pytest.mark.parametrize("name", ["LQR", "PP-ζ0.7", "PID kaskad"])
def test_balances_5deg_without_coulomb_friction(p, specs, name):
    import copy
    q = copy.deepcopy(p)
    q.motor.T_f = 0.0
    r = run_case(specs[name], q, th0_deg=5.0, T=4.0)
    assert r["success"], r


def test_same_supervisor_saturation_for_all(p, specs):
    for s in specs.values():
        sup = s.supervisor(p, TS)
        u, mode = sup.update([0.0, 0.0, math.radians(14), 4.0])
        assert mode == Mode.BALANCE and abs(u) == pytest.approx(p.u_max)


def test_param_samples_reproducible(p):
    a = [f for _, f in param_samples(p, 3, seed=1)]
    b = [f for _, f in param_samples(p, 3, seed=1)]
    assert a == b and all(0.8 <= v <= 1.2 for d in a for v in d.values())


def test_tool_quick_run_writes_report(tmp_path):
    import kontrolcu_karsilastirma as tool
    out = tmp_path / "k.md"
    tool.main(["--hizli", "--output", str(out)])
    md = out.read_text(encoding="utf-8")
    for key in ("LQR", "PP-ζ0.7", "PP-ITAE", "PID kaskad", "Kararlılık payları", "Monte Carlo"):
        assert key in md
    data = json.loads(out.with_suffix(".json").read_text(encoding="utf-8"))
    assert set(data["controllers"]) == {"LQR", "PP-ζ0.7", "PP-ITAE", "PID kaskad"}
    assert (tmp_path / "media" / "kontrolcu" / "kontrolcu_ozet.png").exists()
    tool.main(["--json-den", "--output", str(out)])          # simülasyonsuz yeniden üretim
    assert out.read_text(encoding="utf-8").startswith("# Denge")


def test_margins_nan_when_nominal_unstable(p):
    A, B = linearize(p)
    Ad, Bd = c2d(A, B, TS)
    m = stability_margins(Ad, Bd, np.zeros((1, 4)))        # açık çevrim kararsız
    assert math.isnan(m["gain_min"]) and m["delay_margin_steps"] == 0


def test_delay_margin_matches_nonlinear_sim(p, specs):
    """Doğrusal gecikme payı, ideal sensörlü (sürtünmesiz) simülasyonda d kararlı / d+k kararsız ile tutarlı."""
    import copy
    from pendulum_lab.sim.simulator import simulate_closed_loop
    q = copy.deepcopy(p)
    q.motor.T_f = 0.0
    d = specs["LQR"].margins["delay_margin_steps"]

    def amp(delay):
        sup = specs["LQR"].supervisor(q, TS)
        r = simulate_closed_loop(q, sup, [0, 0, math.radians(0.5), 0], 3.0, sensor=None, delay_steps=delay)
        th = np.abs(r.th)
        return th[r.t >= 2.0].max(), th[(r.t >= 1.0) & (r.t < 2.0)].max(), "BALANCE" == r.mode[-1]
    late, early, ok = amp(d - 2)
    assert ok and late <= early                        # sönüyor
    late, early, ok = amp(d + 6)
    assert (not ok) or late > early                    # büyüyor ya da düştü


def test_last_exit_and_aggregate():
    from pendulum_lab.analysis.kontrolcu_kiyas import _aggregate, _last_exit
    t = np.arange(6.0)
    assert _last_exit(t, np.array([1, 1, 0, 0, 0, 0], bool), 0.0) == 2.0
    assert _last_exit(t, np.zeros(6, bool), 0.0) == 0.0
    assert _last_exit(t, np.array([0, 0, 0, 0, 0, 1], bool), 0.0) is None     # sonda hâlâ dışarıda
    runs = [{"success": True, "upright": True, "rms_u": 1.0, "max_x": .1, "t_settle_th": 2.0},
            {"success": False, "upright": True, "rms_u": 3.0, "max_x": .3},
            {"success": False, "upright": False, "status": "IRAKSADI"}]
    a = _aggregate(runs)
    assert a["success_rate"] == pytest.approx(1 / 3) and a["upright_rate"] == pytest.approx(2 / 3)
    assert a["rms_u"] == 2.0 and a["max_x"] == .3 and a["t_settle_th"] == 2.0
