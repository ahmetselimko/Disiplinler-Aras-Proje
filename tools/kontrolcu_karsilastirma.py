#!/usr/bin/env python3
"""LQR / kutup yerleştirme / kaskad PID denge kıyası: docs/kontrolcu_karsilastirma.md + .json + şekiller.

    python tools/kontrolcu_karsilastirma.py                 # tüm senaryolar (4 süreç, birkaç dakika)
    python tools/kontrolcu_karsilastirma.py --hizli         # kısa duman testi (testler bunu kullanır)
    python tools/kontrolcu_karsilastirma.py --json-den      # simülasyonsuz: JSON'dan yalnız markdown
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))

import numpy as np  # noqa: E402

from pendulum_lab.analysis.kontrolcu_kiyas import PARAM_ERRORS, run_all  # noqa: E402
from pendulum_lab.model.params import load_params  # noqa: E402

# Varsayılan kategorik palet (dataviz referansı, sıra sabit) + çizgi stili ikincil kodlama (renk körlüğü/baskı)
COLORS = {"LQR": "#257de0", "PP-ζ0.7": "#f47230", "PP-ITAE": "#00b894", "PID kaskad": "#f2a600"}
STYLES = {"LQR": "-", "PP-ζ0.7": "--", "PP-ITAE": ":", "PID kaskad": "-."}



def _f(v, fmt="{:.2f}", none="—"):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return none
    return fmt.format(v)


def _ok(r):
    """✓ ±2°'de oturdu · ~ ayakta kaldı ama ±2° bandına oturmadı (limit çevrim) · ✗ düştü/FAULT."""
    return "✓" if r.get("success") else "~" if r.get("upright") else "✗"


def _clean(v):
    if isinstance(v, float) and not math.isfinite(v):
        return None
    if isinstance(v, dict):
        return {str(k): _clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_clean(x) for x in v]
    if isinstance(v, (np.floating, np.integer)):
        return _clean(v.item())
    if isinstance(v, np.bool_):
        return bool(v)
    return v


# ----------------------------------------------------------------------------------------------- şekiller
def make_figures(res, out_dir: Path, rel: str) -> list[tuple[str, str]]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
                         "grid.color": "#e5e5e5", "grid.linewidth": 0.6, "axes.edgecolor": "#999999",
                         "font.size": 9, "lines.linewidth": 1.6})
    out_dir.mkdir(parents=True, exist_ok=True)
    figs = []
    names = list(res["controllers"])

    def response(key, fname, title):
        fig, ax = plt.subplots(3, 1, figsize=(7.5, 6.5), sharex=True)
        for n in names:
            tr = res["traces"][n].get(key)
            if tr is None:
                continue
            kw = dict(color=COLORS.get(n), ls=STYLES.get(n), label=n)
            ax[0].plot(tr["t"], tr["th_deg"], **kw)
            ax[1].plot(tr["t"], np.asarray(tr["x"]) * 100, **kw)
            ax[2].plot(tr["t"], tr["u"], lw=1.0, color=COLORS.get(n), ls=STYLES.get(n))
        ax[0].set_ylabel("θ [°]")
        ax[0].set_ylim(-8, 8)
        ax[1].set_ylabel("x [cm]")
        ax[2].set_ylabel("u [V]")
        ax[2].set_xlabel("t [s]")
        ax[0].legend(ncol=4, frameon=False, loc="upper right")
        ax[0].set_title(title, loc="left")
        fig.tight_layout()
        fig.savefig(out_dir / fname, dpi=130)
        plt.close(fig)
        figs.append((title, f"{rel}/{fname}"))

    response("th5", "kontrolcu_5derece.png", "θ0 = 5°, nominal tesis (Coulomb sürtünmesi dahil)")
    response("th5_nofric", "kontrolcu_5derece_surtunmesiz.png", "θ0 = 5°, Coulomb sürtünmesiz tesis (T_f = 0)")
    response("push_pole", "kontrolcu_sarkac_durtme.png",
             f"Sarkaca {res['settings']['nominal_push']['pole']:g} N × 50 ms dürtme (t = 1 s)")

    # Özet çubukları: 4 ayrı küçük grafik (her biri tek ölçü, tek eksen)
    C = res["controllers"]
    panels = [("Düşmeden en büyük sarkaç darbesi [N]", [C[n]["push"]["pole"]["F_max"] for n in names]),
              ("Faz payı [°]", [C[n]["margins"]["phase_margin_deg"] for n in names]),
              ("Gecikme payı [ms]", [C[n]["margins"]["delay_margin_ms"] for n in names]),
              ("Param. hatası MC oturma [%]", [100 * C[n]["param_mc"]["success_rate"] for n in names])]
    fig, axs = plt.subplots(1, 4, figsize=(10, 2.8))
    for ax, (title, vals) in zip(axs, panels):
        vals = [0.0 if v is None or not math.isfinite(v) else v for v in vals]
        ax.bar(range(len(names)), vals, color=[COLORS.get(n) for n in names], width=0.7, edgecolor="white", lw=2)
        for i, v in enumerate(vals):
            ax.text(i, v, f"{v:.3g}", ha="center", va="bottom", fontsize=8, color="#191919")
        ax.set_xticks(range(len(names)), [n.replace(" ", "\n") for n in names], fontsize=8)
        ax.set_title(title, loc="left", fontsize=9)
        ax.grid(axis="x", visible=False)
    fig.tight_layout()
    fig.savefig(out_dir / "kontrolcu_ozet.png", dpi=130)
    plt.close(fig)
    figs.append(("Dayanıklılık özeti", f"{rel}/kontrolcu_ozet.png"))

    # Gürültü düzeyi → RMS gerilim
    fig, ax = plt.subplots(figsize=(6, 3))
    levels = list(next(iter(C.values()))["noise"])
    for n in names:
        ax.plot(range(len(levels)), [C[n]["noise"][lv]["rms_u"] for lv in levels], marker="o", ms=6,
                color=COLORS.get(n), ls=STYLES.get(n), label=n)
    ax.set_xticks(range(len(levels)), levels)
    ax.set_xlabel("Ölçüm gürültüsü std (θ / x)")
    ax.set_ylabel("RMS u [V]")
    ax.legend(frameon=False, ncol=2)
    ax.set_title("Sensör gürültüsünün gerilime yansıması", loc="left")
    fig.tight_layout()
    fig.savefig(out_dir / "kontrolcu_gurultu.png", dpi=130)
    plt.close(fig)
    figs.append(("Gürültü → RMS gerilim", f"{rel}/kontrolcu_gurultu.png"))

    # Kutup haritası
    fig, ax = plt.subplots(figsize=(6, 3.6))
    marks = {"LQR": "o", "PP-ζ0.7": "s", "PP-ITAE": "^", "PID kaskad": "D"}
    for n in names:
        pc = np.array(C[n]["poles_c"])
        ax.scatter(pc[:, 0], pc[:, 1], s=40, marker=marks.get(n, "o"), facecolor="none",
                   edgecolor=COLORS.get(n), lw=1.6, label=n)
    ax.axvline(0, color="#999999", lw=0.8)
    ax.set_xlabel("Re [1/s]")
    ax.set_ylabel("Im [rad/s]")
    ax.legend(frameon=False, ncol=2, fontsize=8)
    ax.set_title("Kapalı çevrim kutupları (sürekli eşdeğer)", loc="left")
    fig.tight_layout()
    fig.savefig(out_dir / "kontrolcu_kutuplar.png", dpi=130)
    plt.close(fig)
    figs.append(("Kutup haritası", f"{rel}/kontrolcu_kutuplar.png"))
    return figs


# ----------------------------------------------------------------------------------------------- rapor
def markdown(res, figs) -> str:
    C, S = res["controllers"], res["settings"]
    names = list(C)
    hdr = "| Ölçüt | " + " | ".join(names) + " |"
    sep = "|---|" + "---|" * len(names)

    def row(label, fn):
        return f"| {label} | " + " | ".join(fn(C[n]) for n in names) + " |"

    L = ["# Denge kontrolcüsü karşılaştırması: LQR, kutup yerleştirme, kaskad PID", "",
         "Sunumdaki \"neden LQR?\" sorusuna sayısal cevap. **Yalnız simülasyon**; parametreler mekatronik "
         "tasarım değerleri (`config/params.json`, `placeholder: true`, ölçülmedi). Yeniden üret: "
         "`python tools/kontrolcu_karsilastirma.py` (ham sonuçlar `docs/kontrolcu_karsilastirma.json`).", "",
         "## Adil kıyas nasıl sağlandı", "",
         "- Dört kontrolcü de aynı `Supervisor` içinde çalışır; yalnız BALANCE modundaki denge yasası farklıdır. "
         "Mod geçişi, ray FAULT'u, ±u_max = 12 V kırpması, Ts = 2 ms aynıdır.",
         "- Aynı simülatör (`simulate_closed_loop`, RK4 alt adımlı, uç durdurucular), aynı sensör modeli "
         "(AS5600 12-bit + enkoder kuantalaması, gürültü senaryosunda aynı tohumlar) ve aynı hız kestirimi "
         "(dik bölgede Kalman, firmware gibi).",
         "- Swing-up kapalı (WAIT → yakalama → BALANCE): yalnız denge karşılaştırılır.",
         "- Hepsi aynı nominal doğrusal modelle (`linearize` + `c2d`) tasarlanır; parametre hatası "
         "senaryolarında kontrolcü sabit, \"gerçek\" tesis saptırılır. Monte Carlo örnekleri dört "
         "kontrolcüde aynıdır.",
         f"- Sonuç üç sınıf (deney süresi {S['T']:g} s): **✓ oturdu** = son 1 s boyunca BALANCE ve |θ| ≤ 2° "
         "(`evaluate_result`) ve BALANCE'tan hiç çıkmadı; **~ ayakta** = BALANCE'tan hiç çıkmadı (düşmedi, FAULT "
         "yok) ama son saniyede ±2° bandında değil (sürtünme limit çevrimi); **✗ düştü** = |θ| > 30° (BALANCE'tan "
         "çıkış), FAULT veya ray. Tam tur atıp yeniden yakalanma düşme sayılır.", "",
         "## Kontrolcüler ve ayar yöntemi", "",
         "| Kontrolcü | Yöntem | K (u = −K·[x, ẋ, θ, θ̇]) | Kutuplar (s düzlemi) |", "|---|---|---|---|"]
    for n in names:
        c = C[n]
        poles = ", ".join(f"{a:.2f}{b:+.2f}j" if abs(b) > 1e-6 else f"{a:.2f}" for a, b in c["poles_c"])
        L.append(f"| {n} | {c['note']} | [{', '.join(f'{k:.2f}' for k in c['K'])}] | {poles} |")
    g = C.get("PID kaskad", {}).get("gains")
    if g:
        ex = C["PID kaskad"]["extra"]
        tried = ", ".join(f"{t['separation']:g}× → " + (f"PM {t['phase_margin_deg']:.0f}° / {t['delay_margin_ms']:.0f} ms"
                                                           if t["stable"] else "kararsız") for t in ex["tried"])
        L += ["", "**Kutup yerleştirme kutupları.** LQR'nin kendi kutuplarını vermek aynı K'yı üretir (anlamsız). "
              "Bunun yerine iki \"elle seçim\" yapıldı; **PP-ζ0.7** LQR kutuplarını büyüklüğe göre ikişer gruplayıp her grubun geometrik "
              "ortalamasında ζ = 0.7'lik çift kullanır (\"ders kitabı sönümü\", aynı bant genişliği; kutup çarpımı, dolayısıyla konum kazancı K[0] LQR ile aynı); **PP-ITAE** "
              "standart 4. derece ITAE desenidir; ω0 = 2·p_açık, yani PID iç döngüsüyle aynı hız kuralı. Tasarım ayrık: "
              "`place_poles(Ad, Bd, e^{p·Ts})`.", "",
              "**Kaskad PID** (θ sola pozitif): θ_ref = sat(Kpx·x + Kdx·ẋ, ±10°), "
              "u = −(Kpθ·(θ − θ_ref) + Kdθ·θ̇ + Kiθ·∫(θ − θ_ref)dt); türevler LQR'nin gördüğü aynı kestirilmiş "
              "hızlardan, integral doyumda dondurulur ve BALANCE'a girişte sıfırlanır. Ayar: klasik **ardışık "
              "döngü kapama**:",
              f"1. İç (açı) döngü: ω_iç = 2·p_açık = {ex['w_in']:.2f} rad/s; kutuplar ζ = 0.7'lik çift + −ω_iç "
              "(tam doğrusal modelde, karakteristik polinom kazançlarda afin → kesin çözüm). Gerilim sürüşünde u "
              "araba hızını belirlediği için (u→θ'nın s ≈ 0'da sıfırı var) iç döngü tek başına I terimi olmadan "
              "kararlı olamaz; Kiθ burada gereklidir.",
              f"2. Dış (konum) döngü: yavaş çift ζ = 0.7, ω_dış = ω_iç / ayrım. Ayrım büyütülerek ayrık modelde "
              f"kararlı ve faz payı ≥ 30° olan ilk (en hızlı dış döngülü) değer seçildi. Tüm adaylar (faz / gecikme "
              f"payı): {tried}. Seçilen: {ex['separation']:g}×, ω_dış = {ex['w_out']:.2f} rad/s. **PID'nin faz payı "
              "bu kuralın sonucudur**: daha yavaş dış döngü payı büyütür, konum dönüşünü yavaşlatır.",
              f"3. Kazançlar: Kpθ = {g['Kp_th']:.1f} V/rad, Kdθ = {g['Kd_th']:.2f} V·s/rad, Kiθ = {g['Ki_th']:.0f} "
              f"V/(rad·s), Kpx = {g['Kp_x']:.4f} rad/m, Kdx = {g['Kd_x']:.4f} rad·s/m.", "",
              "Not: Kiθ = 0 iken kaskad PD-PD, K = [−Kpθ·Kpx, −Kpθ·Kdx, Kpθ, Kdθ] statik geri beslemesine eşittir; "
              "LQR'nin K'sı da (K[0], K[1] < 0; K[2], K[3] > 0) böyle yazılabilir (Kpθ = {2:.1f}, Kdθ = {3:.1f}, "
              "Kpx = {0:.3f}, Kdx = {1:.3f}). Yani".format(-C["LQR"]["K"][0] / C["LQR"]["K"][2],
                                                           -C["LQR"]["K"][1] / C["LQR"]["K"][2],
                                                           C["LQR"]["K"][2], C["LQR"]["K"][3]) + " **fark yapıda değil, ayar yönteminde**: LQR dört kazancı tek bir "
              "maliyetle birlikte seçer; klasik ardışık ayar döngüleri tek tek ve bant ayrımı varsayımıyla seçer. "
              "Ancak buradaki PID'de LQR ve PP'de olmayan bir **integral** var (5. mertebe): sürtünmeye karşı "
              "üstünlüğü (konum kazancı LQR'ninkinden küçükken) yöntemden değil bu integralden gelir; LQR'nin "
              "integralli karşılığı LQI'dir (ayrı çalışma)."]
    L += ["", "## Kararlılık payları (doğrusal, ayrık, girişten kırılmış döngü, ideal durum ölçümü)", "",
          hdr, sep,
          row("Kazanç aralığı (u → α·u kararlı)", lambda c: f"{_f(c['margins']['gain_min'])} – {_f(c['margins']['gain_max'], '{:.3g}', '∞')}"),
          row("Faz payı [°]", lambda c: _f(c["margins"]["phase_margin_deg"], "{:.1f}")),
          row("Kesim frekansı [rad/s]", lambda c: _f(c["margins"]["crossover_rad_s"], "{:.1f}")),
          row("Gecikme payı [ms]", lambda c: _f(c["margins"]["delay_margin_ms"], "{:.0f}")), ""]

    def sa(key):
        return lambda c: c["small_angle"][key]
    L += ["## S1 — dikten küçük açı", "", hdr, sep]
    for key, lab in (("5", "θ0 = 5°"), ("10", "θ0 = 10°"), ("5 (T_f=0)", "θ0 = 5°, Coulomb sürtünmesiz")):
        L += [row(f"{lab}: başarı", lambda c, k=key: _ok(sa(k)(c))),
              row(f"{lab}: θ oturma (±2°) [s]", lambda c, k=key: _f(sa(k)(c).get("t_settle_th"))),
              row(f"{lab}: x oturma (±2 cm) [s]", lambda c, k=key: _f(sa(k)(c).get("t_settle_x"), none="oturmadı")),
              row(f"{lab}: max abs(x) [cm]", lambda c, k=key: _f(100 * sa(k)(c)["max_x"], "{:.1f}") if "max_x" in sa(k)(c) else "—"),
              row(f"{lab}: son 3 s max abs(θ) [°]", lambda c, k=key: _f(sa(k)(c).get("th_end_amp"))),
              row(f"{lab}: son 3 s max abs(x) [cm]", lambda c, k=key: _f(100 * sa(k)(c)["x_end_amp"], "{:.1f}") if "x_end_amp" in sa(k)(c) else "—"),
              row(f"{lab}: RMS u [V] / ∫u²dt [V²s]", lambda c, k=key: f"{_f(sa(k)(c).get('rms_u'))} / {_f(sa(k)(c).get('effort'), '{:.0f}')}"),
              row(f"{lab}: doyum süresi [s]", lambda c, k=key: _f(sa(k)(c).get("sat_time"), "{:.3f}")),
              row(f"{lab}: J (LQR'nin kendi maliyeti; LQR lehine taraflı)", lambda c, k=key: _f(sa(k)(c).get("J"), "{:.2f}"))]
    np_ = S["nominal_push"]
    L += ["", f"## S2/S3 — dürtme (t = 1 s, 50 ms darbe, θ0 = 0)", "", hdr, sep]
    for tgt, lab in (("pole", f"Sarkaca {np_['pole']:g} N"), ("cart", f"Arabaya {np_['cart']:g} N")):
        L += [row(f"{lab}: başarı", lambda c, t=tgt: _ok(c["push"][t])),
              row(f"{lab}: max abs(θ) [°]", lambda c, t=tgt: _f(c["push"][t].get("max_th_deg"), "{:.1f}")),
              row(f"{lab}: max abs(x) [cm]", lambda c, t=tgt: _f(100 * c["push"][t]["max_x"], "{:.1f}") if "max_x" in c["push"][t] else "—"),
              row(f"{lab}: θ toparlanma [s]", lambda c, t=tgt: _f(c["push"][t].get("t_settle_th"))),
              row(f"{lab}: doyum [s]", lambda c, t=tgt: _f(c["push"][t].get("sat_time"), "{:.3f}")),
              row(f"{lab}: düşmeden karşılanan en büyük darbe [N]", lambda c, t=tgt: _f(c["push"][t]["F_max"], "{:.2f}"))]
    L += ["", "## S4 — parametre hatası (kontrolcü nominal, tesis saptırılmış; θ0 = 5°)", "",
          "Tek tek ±%20 (✓ oturdu / ~ ayakta, limit çevrim / ✗ düştü):", "", hdr, sep]
    for path, desc in PARAM_ERRORS:
        for f in ("-20%", "+20%"):
            L.append(row(f"`{path}` {f} ({desc})", lambda c, k=f"{path}{f}": _ok(c["param_single"][k])))
    L += ["", f"Monte Carlo: {S['mc_n']} örnek, {', '.join(S['param_errors'])} birlikte bağımsız tekdüze ±%20, "
          f"θ0 = 5° + t = 1 s'de sarkaca {np_['pole']:g} N dürtme (örnekler her kontrolcüde aynı):", "", hdr, sep,
          row("Oturma (✓) oranı", lambda c: f"{100 * c['param_mc']['success_rate']:.0f} %"),
          row("Ayakta kalma (✓ veya ~) oranı", lambda c: f"{100 * c['param_mc']['upright_rate']:.0f} %"),
          row("Ort. J (yalnız oturan koşular)", lambda c: _f(c["param_mc"]["J"])),
          row("Ort. θ toparlanma (başarılılar) [s]", lambda c: _f(c["param_mc"]["t_settle_th"])),
          row("En kötü max abs(x) [cm]", lambda c: _f(None if c["param_mc"]["max_x"] is None else 100 * c["param_mc"]["max_x"], "{:.1f}")),
          row("Ort. RMS u [V]", lambda c: _f(c["param_mc"]["rms_u"])),
          row("Ort. doyum [s]", lambda c: _f(c["param_mc"]["sat_time"], "{:.3f}"))]
    L += ["", f"## S5 — sensör gürültüsü (θ0 = 5°, her düzeyde {S['noise_seeds']} tohum)", "",
          "Hücre: oturma oranı / ayakta kalma oranı / RMS u [V] / son 3 s ort. max abs(θ) [°] / son 3 s ort. max abs(x) [cm]",
          "", hdr, sep]
    for lv in next(iter(C.values()))["noise"]:
        L.append(row(lv, lambda c, k=lv: f"{100 * c['noise'][k]['success_rate']:.0f} % / {100 * c['noise'][k]['upright_rate']:.0f} % / {_f(c['noise'][k]['rms_u'])} / {_f(c['noise'][k]['th_end_amp'])} / "
                     + _f(None if c['noise'][k]['x_end_amp'] is None else 100 * c['noise'][k]['x_end_amp'], "{:.1f}")))
    L += ["", "## Şekiller", ""]
    for title, path in figs:
        L += [f"![{title}]({path})", ""]
    L += ["## Değerlendirme", "", DEGERLENDIRME or "_(değerlendirme henüz yazılmadı)_", "",
          "## Sınırlar", "",
          "- Yalnız simülasyon; parametreler ölçülmemiş tasarım değerleri. Gerçek sürtünme (T_f), boşluk, "
          "kayış esnekliği ölçüldüğünde sıralama değişebilir.",
          "- Kararlılık payları ideal durum ölçümlü doğrusal modelden; Kalman, kuantalama ve doyum dahil değil "
          "(onları simülasyon senaryoları kapsar).",
          "- PID tek bir klasik ayar yöntemiyle ayarlandı; başka bir PID ayarı (ör. sayısal optimizasyon) LQR'ye "
          "yaklaşabilir — PD-PD yapısı LQR'nin K'sını zaten içerir. Kutup yerleştirmede de LQR'ye yakın kutup "
          "seçen biri LQR'ye yakın sonuç alır; LQR'nin farkı bu seçimi sistematik ve tek ayar düğmesiyle "
          "(Q, R) yapmasıdır.",
          "- ✓/~ ayrımı ±2° eşiğine duyarlıdır (limit çevrim genliği eşiğe yakınsa sınıf değişir); bu yüzden "
          "son 3 s θ ve x genlikleri sayısal olarak da verildi. Oturma yalnız θ'ya bakar; x ayrı satırdadır.",
          "- Faz payı 4000 noktalı logaritmik frekans ızgarasında interpolasyonsuz bulunur (ızgara hatası doğrulanmadı; birkaç derece içinde olması beklenir).",
          "- m veya l değişince I sabit tutuldu (tek parametre sapması, hassasiyet aracıyla aynı yaklaşım)."]
    return "\n".join(L) + "\n"


DEGERLENDIRME = """Sayılar yukarıdaki tablolardan (aynı JSON); tasarım parametreleriyle, ölçülmemiş T_f ile.

**Kısa cevap ("neden LQR?").** LQR, en büyük kararlılık paylarını tek bir Q/R ayarıyla ve tasarımcı kutup seçmeden veriyor: faz payı 68° (PP-ζ 42°, PID 32°, ITAE 26°), gecikme payı 84 ms (PP-ζ 78, PID 36, ITAE 22). Düşmeden karşılanan sarkaç darbesinde de önde (0.75 N; PP-ζ 0.70, PID 0.62, ITAE 0.30 N × 50 ms). Bu fark iyi ayarlanmış kutup yerleştirmeye (PP-ζ) göre **küçük**, ITAE desenine ve klasik ayarlı PID'ye göre büyüktür. Kazanç aralığında LQR en iyi değil (0.48–59; PP-ζ 0.69–296, PID 0.30–148): üst sınırı en düşük olan LQR'dir, ama 59 kat yine de çok geniştir. LQR'nin asıl artısı yöntemdir: kutupları elle aramadan, iyi payları sistematik olarak veriyor. Elle seçimin riski de görülüyor: aynı hız kuralıyla seçilen ITAE gürültüde ve parametre hatasında düşüyor (MC %52, 0.1° gürültüde %40).

**LQR'nin zayıf kaldığı yerler.**
- *Coulomb sürtünmesi → arabada limit çevrim.* İntegral etkisi olmayan LQR ve PP-ζ arabayı ~±13–15 cm salındırıyor; x ±2 cm'ye hiç oturmuyor. PP-ζ'de bu salınım θ'yı da ±2.1°'ye taşıyor ("~"). Nominal 5° koşusunda PID x'i ~1.5 cm'de, ITAE ~0.4 cm'de tutuyor, ama farklı yollarla. PID'nin konum kazancı LQR'ninkinden küçük (3.9 / 9.8); sürtünmeyi açı **integrali** bastırıyor. İntegralsiz ITAE ise çok büyük konum kazancıyla bastırıyor (K[0] = −812). Bu sertliğin bedeli kırılganlık: 10°'de düşüyor, MC'de %52, 0.1° gürültüde %40. Sürtünmesiz tesiste fark kayboluyor: hepsi oturuyor, LQR x'i 2.7 s'de oturtuyor. Çözüm: LQI (ayrı çalışma) ya da ölçülmüş sürtünme telafisi.
- *Ölçüm gürültüsü.* LQR'nin gerilimi gürültüyle hızla büyüyor: 1°/2 mm'de RMS u 8.9 V, ±2° oturma %70 (hiç düşmedi). PID aynı gürültüde 4.2 V ile %100 oturuyor. LQR'nin hız kazançları PID'ninkinden çok büyük (ẋ: 46.6 / 8.3, θ̇: 14.4 / 3.5). Hangisinin baskın olduğu ayrıca ölçülmedi. Q/R'de hız ağırlıklarını düşürmek ya da hız kestirimini iyileştirmek bunu değiştirir.
- *J*. LQR kendi maliyetinde (5°, sürtünmeli) PID'nin gerisinde (6.8 / 4.1). Sürtünmesizde de PP-ζ'nin (0.75 / 0.84) gerisinde. J sürtünme, kestirim ve kuantalama içerdiğinden LQR'nin doğrusal optimumu burada geçerli değil.

**Sonuç.** "LQR her ölçütte en iyi" demek yanlış olur. Doğru cümle: LQR, en büyük faz/gecikme payını tek düğmeyle ve sistematik olarak veriyor. Kaybı ise integral etkisinin olmaması ve gürültüye duyarlılığı. Sunum için öneri: LQR + integral (LQI) ya da sürtünme telafisi. Sürtünme ölçülünce kıyas yeniden koşulmalı."""


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params", type=Path, default=ROOT_DIR / "config/params.json")
    ap.add_argument("--output", type=Path, default=ROOT_DIR / "docs/kontrolcu_karsilastirma.md")
    ap.add_argument("--figdir", type=Path, default=None, help="varsayılan: <output dizini>/media/kontrolcu")
    ap.add_argument("--hizli", action="store_true", help="kısa duman testi (az örnek, kısa süre)")
    ap.add_argument("--json-den", action="store_true", help="simülasyon yok; mevcut JSON'dan yalnız markdown")
    ap.add_argument("--workers", type=int, default=4)
    a = ap.parse_args(argv)
    json_path = a.output.with_suffix(".json")
    figdir = a.figdir or a.output.parent / "media" / "kontrolcu"
    rel = figdir.relative_to(a.output.parent).as_posix() if figdir.is_relative_to(a.output.parent) else figdir.as_posix()
    if a.json_den:
        res = json.loads(json_path.read_text(encoding="utf-8"))
        figs = res.pop("_figures", [])
    else:
        t0 = time.perf_counter()
        kw = dict(T=3.0, mc_n=2, noise_seeds=1, push_iters=2, workers=1) if a.hizli else dict(workers=a.workers)
        res = run_all(load_params(a.params), progress=lambda n, s: print(f"{n}: {s}", flush=True), **kw)
        figs = make_figures(res, figdir, rel)
        res.pop("traces")
        res["_figures"] = figs
        a.output.parent.mkdir(parents=True, exist_ok=True)
        json_path.write_text(json.dumps(_clean(res), ensure_ascii=False, indent=1), encoding="utf-8")
        res.pop("_figures")
        print(f"süre {time.perf_counter() - t0:.0f} s")
    a.output.write_text(markdown(res, figs), encoding="utf-8")
    print(f"yazıldı: {a.output}")


if __name__ == "__main__":
    main()
