#!/usr/bin/env python3
"""Sistem tanılama: kayıt CSV'lerinden parametre kestirimi ve params.json önerisi (docs/sistem_tanilama.md).

Örnekler:
  # araba/motor: bir ya da birkaç basamak testi kaydı (Canlı sekmede "Basamak Testi", farklı V'lerle)
  python tools/sistem_tanilama.py --basamak kayitlar/basamak.csv --M 1.28 --R 9.1
  # sarkaç: serbest salınım, l dengeleyerek ölçüldü
  python tools/sistem_tanilama.py --salinim kayitlar/salinim.csv --m 0.105 --l 0.099
  # sarkaç: iki kayıt (ikincisinde pivottan 5 cm'ye 30 g eklendi), l ölçmeden
  python tools/sistem_tanilama.py --salinim s1.csv --ikinci s2.csv --dm 0.030 --L 0.05
  # hepsi birlikte ve önerilen dosyayı yaz
  python tools/sistem_tanilama.py --basamak b.csv --M 1.28 --R 9.1 --salinim s.csv --l 0.099 \\
      --yaz config/params_olculen.json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))

from pendulum_lab.analysis import sysid as S
from pendulum_lab.model.params import load_params
from pendulum_lab.recorder import load_recording


def _warn(items):
    for w in items:
        print(f"  ! {w}")


def main(argv=None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params", type=Path, default=ROOT_DIR / "config/params.json",
                    help="temel parametreler (ölçülmeyen alanlar buradan; gear, r_pulley, J_rotor buradan)")
    ap.add_argument("--basamak", type=Path, nargs="+", help="basamak testi (STEP) kayıtları")
    ap.add_argument("--M", type=float, help="tartılan araba kütlesi, sarkaç HARİÇ, kayış/kasnak dahil [kg]")
    ap.add_argument("--m", type=float, help="tartılan sarkaç kütlesi (uç kütlesi dahil) [kg]")
    ap.add_argument("--R", type=float, help="multimetreyle ölçülen motor sargı direnci [Ω]")
    ap.add_argument("--salinim", type=Path, help="motor kapalı serbest salınım kaydı (asıl sarkaç)")
    ap.add_argument("--l", type=float, help="dengeleyerek ölçülen pivot → ağırlık merkezi uzaklığı [m]")
    ap.add_argument("--I", type=float, help="l bilinmiyorsa: ağırlık merkezi etrafındaki atalet (CAD) [kg·m²]")
    ap.add_argument("--ikinci", type=Path, help="ikinci salınım kaydı: pivottan L uzağa Δm eklenmiş")
    ap.add_argument("--dm", type=float, help="ikinci kayıtta eklenen kütle [kg]")
    ap.add_argument("--L", type=float, help="eklenen kütlenin pivottan uzaklığı [m]")
    ap.add_argument("--max-genlik", type=float, default=15.0, help="salınımda kullanılan en büyük genlik [°]")
    ap.add_argument("--grafik", type=Path, help="grafiklerin klasörü (varsayılan: ilk kaydın klasörü)")
    ap.add_argument("--yaz", type=Path, help="önerilen parametreleri bu JSON dosyasına yaz")
    ap.add_argument("--uzerine-yaz", action="store_true", help="--yaz dosyası varsa üzerine yaz")
    a = ap.parse_args(argv)

    if not a.basamak and not a.salinim:
        ap.error("en az biri gerekli: --basamak ya da --salinim")
    if a.ikinci and (a.dm is None or a.L is None):
        ap.error("--ikinci için --dm ve --L gerekli")
    try:
        return _run(a)
    except ValueError as e:                       # beklenen veri hataları: traceback yerine açık mesaj
        print(f"\nHATA: {e}", file=sys.stderr)
        return 2


def _run(a) -> int:
    base = load_params(a.params)
    m = a.m if a.m is not None else base.m
    fig_dir = a.grafik or (a.basamak[0] if a.basamak else a.salinim).parent
    fig_dir.mkdir(parents=True, exist_ok=True)
    cart = motor = pend = None
    sources = []

    if a.basamak:
        M = a.M if a.M is not None else base.M
        M_t = M + m + (base.motor.reflected_mass if base.input_mode == "voltage" else 0.0)
        segs = []
        for path in a.basamak:
            segs += S.step_segments(load_recording(path))
            sources.append(path.name)
        guess = (base.motor.alpha, base.motor.beta + base.b_cart, base.F_coulomb)
        cart = S.fit_cart_steps(segs, M_t, guess=guess)
        motor = S.split_motor(cart, base, R=a.R)
        print(f"\nAraba/motor ({len(segs)} basamak, |V| = {', '.join(f'{v:g}' for v in cart.voltages)} V; "
              f"M_t = {M_t:.4f} kg{'' if a.M is not None else ' — M parametrelerden, tartılmadı!'})")
        print(f"  α   = {cart.alpha:.4f} N/V      (model {base.motor.alpha:.4f})")
        print(f"  b_t = {cart.b_t:.3f} N·s/m   (model β + b = {base.motor.beta + base.b_cart:.3f})")
        print(f"  F_c = {cart.F_c:.3f} N  (+x {cart.F_c_pos:.3f}, −x {cart.F_c_neg:.3f}; model {base.F_coulomb:.3f})"
              f"  → V_c = {cart.F_c / cart.alpha:.3f} V")
        print(f"  τ = M_t/b_t = {cart.tau * 1000:.1f} ms, konum RMSE {cart.rmse_x * 1000:.3f} mm")
        print(f"  R = {motor.R:.3f} Ω{'' if motor.R_measured else ' (ölçülmedi)'}, Kt = {motor.Kt:.6f}, "
              f"Ke = {motor.Ke:.6f}, β = {motor.beta:.3f}, b = {motor.b:.3f}, T_f = {motor.T_f:.6f} N·m")
        _warn(cart.warnings + motor.warnings)
        out = fig_dir / "tanilama_araba.png"
        S.plot_cart_fit(cart, out)
        print(f"  grafik: {out}")

    if a.salinim:
        fit1 = S.fit_free_swing(load_recording(a.salinim), max_amp_deg=a.max_genlik)
        sources.append(a.salinim.name)
        fits, labels = [fit1], [a.salinim.name]
        print(f"\nSarkaç serbest salınım ({a.salinim.name}): ω_n = {fit1.omega_n:.4f} rad/s "
              f"(T = {fit1.period:.4f} s; model {base.omega_n:.4f}), σ = {fit1.sigma:.4f} 1/s "
              f"(log azalma {fit1.sigma_logdec:.4f}), ζ = {fit1.zeta:.4f}, ort. genlik {fit1.amp_mean_deg:.1f}°, "
              f"RMSE {fit1.rmse_deg:.3f}°")
        _warn(fit1.warnings)
        if a.ikinci:
            fit2 = S.fit_free_swing(load_recording(a.ikinci), max_amp_deg=a.max_genlik)
            sources.append(a.ikinci.name)
            fits.append(fit2)
            labels.append(f"{a.ikinci.name} (+{a.dm * 1000:g} g, L = {a.L * 100:g} cm)")
            print(f"  ikinci kayıt: ω_n = {fit2.omega_n:.4f} rad/s")
            _warn(fit2.warnings)
            pend = S.pendulum_from_two_swings(fit1, fit2, m, a.dm, a.L, g=base.g)
        elif a.l is not None:
            pend = S.pendulum_from_swing(fit1, m, l=a.l, g=base.g)
        else:
            I = a.I if a.I is not None else base.I
            pend = S.pendulum_from_swing(fit1, m, I=I, l_hint=base.l, g=base.g)
            pend.warnings.append("l ölçülmedi: I'dan çözüldü (kaba). --l ya da --ikinci önerilir.")
        print(f"  {pend.method}: m = {pend.m:.4f} kg, l = {pend.l:.4f} m (model {base.l:.4f}), "
              f"I = {pend.I:.3e} kg·m² (model {base.I:.3e}), J = {pend.J:.3e}, c = {pend.c:.2e} N·m·s/rad "
              f"(model {base.c:.2e})")
        _warn(pend.warnings)
        out = fig_dir / "tanilama_sarkac.png"
        S.plot_swing_fit(fits, out, labels)
        print(f"  grafik: {out}")

    d, rows = S.propose_params(base, cart, motor, pend, M=a.M if a.basamak else None, source=", ".join(sources),
                               m_measured=a.m is not None)
    print("\nÖnerilen değişiklikler:")
    print(f"  {'alan':12} {'eski':>12} {'yeni':>12} {'fark':>8}")
    for name, old, new in rows:
        rel = f"{(new - old) / old * 100:+.1f}%" if old else "—"
        print(f"  {name:12} {old:12.6g} {new:12.6g} {rel:>8}")
    print(f"  placeholder: {d['placeholder']}")
    if a.yaz:
        if a.yaz.exists() and not a.uzerine_yaz:
            print(f"\n{a.yaz} zaten var; yazılmadı (--uzerine-yaz).")
            return 1
        a.yaz.write_text(json.dumps(d, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"\nYazıldı: {a.yaz}. İnceleyin; uygunsa config/params.json yerine koyun ya da arayüzde Yükle.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
