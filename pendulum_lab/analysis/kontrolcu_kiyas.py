"""Denge kontrolcülerinin (LQR, kutup yerleştirme, kaskad PID) aynı koşullarda karşılaştırılması.

Her koşuda: aynı nominal model ile tasarım, aynı "gerçek" tesis, aynı Supervisor (yalnız BALANCE yasası
farklı), swing-up kapalı (WAIT → yakalama → BALANCE), aynı Ts, ±u_max, sensör (AS5600 12-bit + enkoder
kuantalama + isteğe bağlı gürültü, aynı tohum), aynı Kalman/türev hız kestirimi ve uç durdurucular.
Rapor ve şekiller: tools/kontrolcu_karsilastirma.py.
"""
from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field

import numpy as np

from ..control.alternatifler import (CascadeGains, CascadePIDSupervisor, cascade_e_vec, cascade_equivalent_K,
                                     design_pole_placement, pp_itae_poles, pp_zeta_poles, select_cascade_pid,
                                     stability_margins)
from ..control.lqr import c2d, design_lqr
from ..control.supervisor import Supervisor
from ..model.linearize import linearize
from ..sim.simulator import SensorModel, simulate_closed_loop
from .sensitivity import evaluate_result, set_nested_attr, get_nested_attr
from .summary import input_saturation_time

Q_DEFAULT = (10.0, 1.0, 100.0, 1.0)
R_DEFAULT = 0.1
PARAM_ERRORS = (("m", "Sarkaç kütlesi"), ("l", "Pivot–ağırlık merkezi"), ("b", "Araba viskoz sürtünmesi"),
                ("c", "Pivot sürtünmesi"), ("motor.T_f", "Motor Coulomb sürtünmesi"))
NOISE_LEVELS = ((0.0, 0.0), (0.1, 0.5), (0.3, 1.0), (1.0, 2.0))      # (θ [°], x [mm]) std
PUSH_T0, PUSH_DUR = 1.0, 0.05                                        # dürtme anı ve süresi [s]


@dataclass
class ControllerSpec:
    name: str
    kind: str                      # "K" (statik durum geri beslemesi) veya "pid"
    K: np.ndarray                  # (1, 4); PID için eşdeğer statik K
    poles_c: list                  # sürekli eşdeğer kapalı çevrim kutupları
    margins: dict
    gains: CascadeGains | None = None
    note: str = ""
    extra: dict = field(default_factory=dict)

    def supervisor(self, nominal, dt):
        p = copy.deepcopy(nominal)
        if self.kind == "pid":
            sup = CascadePIDSupervisor(p, self.gains, dt=dt, swingup_enabled=False)
        else:
            sup = Supervisor(p, self.K, swingup_enabled=False)
        sup.start()
        return sup


def build_controllers(p, Ts: float = 0.002, Q=Q_DEFAULT, R=R_DEFAULT) -> list[ControllerSpec]:
    A, B = linearize(p)
    Ad, Bd = c2d(A, B, Ts)
    K, _, ev = design_lqr(p, Q, R, Ts=Ts)
    lqr_c = np.log(ev.astype(complex)) / Ts
    p_open = float(np.max(np.real(np.linalg.eigvals(A))))
    specs = [ControllerSpec("LQR", "K", K, list(lqr_c), stability_margins(Ad, Bd, K),
                            note=f"dlqr, Q = diag{tuple(Q)}, R = {R}")]
    for name, poles, note in (
            ("PP-ζ0.7", pp_zeta_poles(lqr_c), "LQR kutup büyüklükleri ikişer (geometrik ortalama), ζ = 0.7"),
            ("PP-ITAE", pp_itae_poles(2.0 * p_open), "4. derece ITAE deseni, ω0 = 2·p_açık (PID iç döngüsüyle aynı kural)")):
        Kp, _ = design_pole_placement(p, poles, Ts)
        specs.append(ControllerSpec(name, "K", Kp, list(poles), stability_margins(Ad, Bd, Kp), note=note))
    g, info = select_cascade_pid(p, Ts)
    specs.append(ControllerSpec("PID kaskad", "pid", cascade_equivalent_K(g), info["poles_c"],
                                stability_margins(Ad, Bd, cascade_equivalent_K(g), g.Ki_th, cascade_e_vec(g), Ts),
                                gains=g, note=f"ardışık döngü kapama, ω_iç = {info['w_in']:.2f} rad/s, "
                                              f"bant ayrımı {info['separation']:g}×",
                                extra={k: info[k] for k in ("w_in", "w_out", "separation", "tried")}))
    return specs


def _last_exit(t, mask_out, t_from):
    """t_from'dan sonra bandın dışında olunan son örnekten bir sonraki an − t_from (hiç çıkmadıysa 0)."""
    idx = np.flatnonzero(mask_out & (t >= t_from))
    if not len(idx):
        return 0.0
    i = int(idx[-1])
    if i >= len(t) - 2:
        return None                                   # deney sonunda hâlâ bant dışında: oturmadı
    return float(t[i + 1] - t_from)


def run_case(spec: ControllerSpec, nominal, real=None, th0_deg: float = 5.0, T: float = 10.0, dt: float = 0.002,
             th_noise_deg: float = 0.0, x_noise_mm: float = 0.0, seed: int = 0,
             push_N: float = 0.0, push_target: str = "pole", delay_steps: int = 0,
             Q=Q_DEFAULT, R=R_DEFAULT, keep_trace: bool = False) -> dict:
    real = nominal if real is None else real
    sensor = SensorModel.for_params(nominal, th_noise_std=math.radians(th_noise_deg),
                                    x_noise_std=x_noise_mm * 1e-3, seed=seed)
    dist = (lambda t: push_N if PUSH_T0 <= t < PUSH_T0 + PUSH_DUR else 0.0) if push_N else None
    sup = spec.supervisor(nominal, dt)
    try:
        r = simulate_closed_loop(real, sup, [0.0, 0.0, math.radians(th0_deg), 0.0], T, dt=dt, sensor=sensor,
                                 disturbance=dist, disturbance_target=push_target, delay_steps=delay_steps,
                                 end_stops=True)
    except (FloatingPointError, OverflowError) as exc:
        return {"success": False, "upright": False, "status": "IRAKSADI", "error": str(exc)}
    ev = evaluate_result(r, nominal)
    modes = np.asarray(r.mode[:-1])
    first = np.flatnonzero(modes == "BALANCE")
    # ayakta: BALANCE'a girdikten sonra hiç çıkmadı (|θ| < release, FAULT/ray yok) — tam tur atıp
    # yeniden yakalanma "ayakta" sayılmaz
    upright = bool(len(first) and np.all(modes[first[0]:] == "BALANCE")
                   and ev.status not in ("FAULT", "RAY SINIRI"))
    success = bool(ev.balanced and upright)
    th = np.arctan2(np.sin(r.th), np.cos(r.th))
    t0 = PUSH_T0 if push_N else 0.0
    sat, _ = input_saturation_time(r.t, r.u, nominal.u_max)
    s = r.s.copy()
    s[:, 2] = th
    J = float(np.sum((s[:-1] ** 2) @ np.asarray(Q) + R * r.u[:-1] ** 2) * dt)
    out = {"success": success, "upright": upright,
           "status": "OTURDU" if success else "AYAKTA (±2° dışı)" if upright else "DÜŞTÜ",
           "t_settle_th": _last_exit(r.t, np.abs(np.degrees(th)) > 2.0, t0) if success else None,
           "t_settle_x": _last_exit(r.t, np.abs(r.x) > 0.02, t0) if success else None,
           "max_th_deg": float(np.degrees(np.max(np.abs(th[r.t >= t0])))),
           "max_x": float(np.max(np.abs(r.x))),
           "x_end_amp": float(np.max(np.abs(r.x[r.t >= r.t[-1] - 3.0]))),     # son 3 s: limit çevrim
           "th_end_amp": float(np.degrees(np.max(np.abs(th[r.t >= r.t[-1] - 3.0])))),
           "rms_u": float(np.sqrt(np.mean(r.u[:-1] ** 2))),
           "effort": float(np.sum(r.u[:-1] ** 2) * dt),
           "sat_time": sat, "J": J}
    if keep_trace:
        out["trace"] = {"t": r.t, "x": r.x, "th_deg": np.degrees(th), "u": r.u}
    return out


def max_push(spec, nominal, target: str, lo: float = 0.0, hi: float = 40.0, iters: int = 8, **kw) -> float:
    """BALANCE'tan çıkmadan (ayakta) karşılanan en büyük darbe kuvveti [N] (50 ms; ikiye bölme, 0°
    başlangıç). hi bile karşılanırsa hi. ±2° oturma şartı aranmaz (sürtünme limit çevrimi ayrı ölçülür)."""
    def ok(F):
        return run_case(spec, nominal, th0_deg=0.0, push_N=F, push_target=target, **kw)["upright"]
    if ok(hi):
        return hi
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return lo


def param_samples(nominal, n: int, spread: float = 0.2, seed: int = 0):
    """Tüm PARAM_ERRORS birlikte, her biri bağımsız tekdüze ±spread (kontrolcülerin hepsine aynı örnekler)."""
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        real = copy.deepcopy(nominal)
        fac = {}
        for path, _ in PARAM_ERRORS:
            f = 1.0 + rng.uniform(-spread, spread)
            set_nested_attr(real, path, get_nested_attr(nominal, path) * f)
            fac[path] = f
        out.append((real, fac))
    return out


NOMINAL_PUSH = {"pole": 0.3, "cart": 20.0}            # [N] 50 ms; tablo senaryoları


def run_all(nominal, dt: float = 0.002, T: float = 10.0, mc_n: int = 40, noise_seeds: int = 10,
            push_iters: int = 8, progress=None, workers: int = 1) -> dict:
    """Tüm senaryolar. Dönüş: JSON'a yazılabilir sözlük (+ şekiller için 'traces').
    workers > 1 ise kontrolcüler ayrı süreçlerde koşar (sonuç aynı; tohumlar sabit)."""
    say = progress or (lambda *a: None)
    specs = build_controllers(nominal, dt)
    res = {"settings": {"dt": dt, "T": T, "mc_n": mc_n, "noise_seeds": noise_seeds, "push_t0": PUSH_T0,
                        "push_dur": PUSH_DUR, "Q": list(Q_DEFAULT), "R": R_DEFAULT,
                        "noise_levels": NOISE_LEVELS, "param_errors": [p for p, _ in PARAM_ERRORS],
                        "nominal_push": NOMINAL_PUSH},
           "controllers": {}, "traces": {}}
    args = [(spec, nominal, dt, T, mc_n, noise_seeds, push_iters) for spec in specs]
    if workers > 1:
        from concurrent.futures import ProcessPoolExecutor
        with ProcessPoolExecutor(max_workers=workers) as ex:
            outs = list(ex.map(_run_controller_star, args))
    else:
        outs = []
        for a in args:
            outs.append(run_controller(*a))
            say(a[0].name, "bitti")
    for spec, (c, tr) in zip(specs, outs):
        res["controllers"][spec.name] = c
        res["traces"][spec.name] = tr
    return res


def _run_controller_star(a):
    return run_controller(*a)


def run_controller(spec, nominal, dt, T, mc_n, noise_seeds, push_iters):
    """Bir kontrolcünün tüm senaryoları → (sonuç sözlüğü, şekil izleri)."""
    samples = param_samples(nominal, mc_n)
    nominal_push = NOMINAL_PUSH
    c = {"kind": spec.kind, "K": spec.K.ravel().tolist(), "poles_c": [[z.real, z.imag] for z in spec.poles_c],
         "margins": spec.margins, "note": spec.note,
         "gains": spec.gains.to_dict() if spec.gains else None, "extra": spec.extra}
    base = dict(dt=dt, T=T)
    tr = {}
    c["small_angle"] = {}
    for th0 in (5.0, 10.0):
        r = run_case(spec, nominal, th0_deg=th0, keep_trace=(th0 == 5.0), **base)
        if "trace" in r:
            tr["th5"] = r.pop("trace")
        c["small_angle"][f"{th0:g}"] = r
    # Coulomb sürtünmesiz tesis (T_f tasarım tahmini, ölçülmedi): doğrusal davranışı sürtünmeden ayırmak için
    nofric = copy.deepcopy(nominal)
    nofric.motor.T_f = 0.0
    r = run_case(spec, nofric, th0_deg=5.0, keep_trace=True, **base)
    tr["th5_nofric"] = r.pop("trace")
    c["small_angle"]["5 (T_f=0)"] = r
    c["push"] = {}
    for target, F in nominal_push.items():
        r = run_case(spec, nominal, th0_deg=0.0, push_N=F, push_target=target, keep_trace=True, **base)
        tr[f"push_{target}"] = r.pop("trace")
        r["F"] = F
        r["F_max"] = max_push(spec, nominal, target, hi=(2.0 if target == "pole" else 200.0),
                              iters=push_iters, **base)
        c["push"][target] = r
    single = {}
    for path, _ in PARAM_ERRORS:
        for f in (-0.2, 0.2):
            real = copy.deepcopy(nominal)
            set_nested_attr(real, path, get_nested_attr(nominal, path) * (1 + f))
            single[f"{path}{f:+.0%}"] = run_case(spec, nominal, real, th0_deg=5.0, **base)
    mc = [run_case(spec, nominal, real, th0_deg=5.0, push_N=nominal_push["pole"], **base) for real, _ in samples]
    c["param_single"] = single
    c["param_mc"] = _aggregate(mc)
    noise = {}
    for th_n, x_n in NOISE_LEVELS:
        runs = [run_case(spec, nominal, th0_deg=5.0, th_noise_deg=th_n, x_noise_mm=x_n, seed=sd, **base)
                for sd in range(noise_seeds)]
        noise[f"{th_n:g}°/{x_n:g}mm"] = _aggregate(runs)
    c["noise"] = noise
    return c, tr


def _aggregate(runs: list[dict]) -> dict:
    ok = [r for r in runs if r.get("success")]

    def mean(key, src):
        v = [r[key] for r in src if r.get(key) is not None]
        return float(np.mean(v)) if v else None

    def worst(key):
        v = [r[key] for r in runs if r.get(key) is not None]
        return float(np.max(v)) if v else None
    return {"n": len(runs), "success_rate": len(ok) / len(runs) if runs else 0.0,
            "upright_rate": sum(bool(r.get("upright")) for r in runs) / len(runs) if runs else 0.0,
            "t_settle_th": mean("t_settle_th", ok), "t_settle_x": mean("t_settle_x", ok),
            "max_th_deg": worst("max_th_deg"), "max_x": worst("max_x"), "x_end_amp": mean("x_end_amp", runs),
            "th_end_amp": mean("th_end_amp", runs),
            "rms_u": mean("rms_u", runs), "effort": mean("effort", runs), "sat_time": mean("sat_time", runs),
            "J": mean("J", ok)}
