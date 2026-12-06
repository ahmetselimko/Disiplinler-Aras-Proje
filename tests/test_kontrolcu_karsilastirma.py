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
    for poles in (pp_zeta_poles(lqr_c), pp_itae_poles(lqr_c)):
        Kp, got = design_pole_placement(p, poles, TS)
        want = np.exp(np.asarray(poles) * TS)
        assert np.allclose(np.sort_complex(got), np.sort_complex(want), atol=1e-8)
        # kutup çarpımı LQR ile aynı (karşılaştırılabilir seçim; ITAE katsayıları 3-4 haneli)
        assert np.prod(np.abs(poles)) == pytest.approx(np.prod(np.abs(lqr_c)), rel=1e-3)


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
    assert all(not (t["stable"] and t["phase_margin_deg"] >= 30) for t in info["tried"][:-1])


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
