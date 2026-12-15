"""Sistem tanılama: kayıt CSV'lerinden fiziksel parametrelerin kestirimi (docs/sistem_tanilama.md).

1) Araba + motor — açık çevrim gerilim basamakları (cihazdaki "step" komutu, mod STEP):

       M_t·ẍ = α·V − b_t·ẋ − F_c·sgn(ẋ)        (araba dururken |α·V| ≤ F_c ise yapışık kalır)

   M_t = M + m + J_rotor·N²/r² (sarkaç aşağıda asılı, araba ile birlikte hareket eder), b_t = β + b (+ B_m yansıması).
   Konum/hız yanıtı yalnız α/M_t, b_t/M_t, F_c/M_t oranlarını belirler: M_t tartılan kütlelerden verilir.
   α ile F_c'yi ayırmak için en az iki farklı |V| gerekir. Kestirim enkoder konumu üzerinde çıkış hatası en küçük
   kareleridir (scipy.optimize.least_squares): model kayıttaki gerilimle simüle edilir, ölçülen x ile karşılaştırılır.
   F_c iki yön için ayrı kestirilir (+x, −x), modele ortalaması yazılır.

   Motor sabitlerine ayrıştırma (gear N ve r_pulley bilinir: diş sayısı ve redüktör oranı):
     R ölçüldüyse (multimetre, sargı uçlarında, mil elle döndürülerek en küçük değer): Kt = α·R·r/N, Ke = Kt (SI'da
         eşit), β = α²·R, b = b_t − β − B_m·N²/r².
     R ölçülmediyse: R ve b parametrelerdeki gibi kalır; Kt = α·R·r/N, β = b_t − b − B_m·N²/r², Ke = β·R·r²/(Kt·N²).
         Model yalnız α ve β'yı kullandığı için bu, ölçülen davranışın aynısını verir (Kt ≠ Ke çıkabilir).
     T_f = F_c·r/N.

2) Sarkaç — motor kapalı (IDLE) serbest salınım, araba kıpırdamadan:

       φ = θ − π (aşağıdan sapma),  φ(t) ≈ A·e^{−σt}·cos(ω_d·t + ψ) + φ0,   ω_n² = ω_d² + σ² = m·g·l / J

   Büyük genlik düzeltmesi: ω(A) ≈ ω_n·(1 − A²/16). Pivot viskoz sönümü c = 2·σ·J.
   Tek kayıt, l ölçülen (ÖNERİLEN; ağırlık merkezi bıçak sırtında dengelenerek): J = m·g·l/ω_n², I = J − m·l².
   Tek kayıt, I bilinen (CAD): m·l² − (m·g/ω_n²)·l + I = 0 → l. Bu projenin sarkacında I ≈ m·l² olduğundan (periyot
       l'ye göre en küçük değerine yakın) frekans l'ye neredeyse duyarsızdır; bu yol yalnız kaba kontrol içindir.
   İki kayıt (aynı sarkaç, ikincisinde pivottan L uzağa bilinen Δm eklenmiş): I gerekmez,
       s = m·l = Δm·L·(g − ω₂²·L) / (g·(ω₂²/ω₁² − 1)),  J = s·g/ω₁²,  l = s/m,  I = J − m·l².
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ..model.params import PendulumParams

G_DEFAULT = 9.81
METHOD_I = "tek kayıt (m, I bilinen; l kaba)"


# ============================================================ kayıt dilimleri
def _contiguous(mask: np.ndarray) -> list[slice]:
    """Boolean dizideki ardışık True bölgeleri."""
    out, i, n = [], 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            out.append(slice(i, j))
            i = j
        else:
            i += 1
    return out


@dataclass
class CartSegment:
    """Bir basamak testinin (STEP modu) kayıt dilimi. u[i], [t[i], t[i+1]) aralığında uygulanan gerilimdir."""
    t: np.ndarray
    x: np.ndarray
    u: np.ndarray
    x_model: np.ndarray | None = None
    v_model: np.ndarray | None = None


def step_segments(session, pad: int = 1) -> list[CartSegment]:
    """Kayıttaki her STEP bölgesini (önüne ve arkasına `pad` örnek ekleyerek) ayırır."""
    mode = np.array(session.mode)
    segs = []
    for sl in _contiguous(mode == "STEP"):
        a, b = max(0, sl.start - pad), min(len(mode), sl.stop + pad)
        if b - a < 10:
            continue
        u = np.array(session.u[a:b], dtype=float)
        u[np.array(session.mode[a:b]) != "STEP"] = 0.0      # STEP dışındaki örneklerde motor sürülmüyor
        segs.append(CartSegment(t=np.array(session.t[a:b], float), x=np.array(session.x[a:b], float), u=u))
    return segs


# ============================================================ araba modeli
def simulate_cart(t: np.ndarray, u: np.ndarray, x0: float, v0: float, a: float, c: float,
                  f_pos: float, f_neg: float, h_max: float = 1e-3) -> tuple[np.ndarray, np.ndarray]:
    """ẍ = a·u − c·ẋ − f·sgn(ẋ) (birim kütle başına), yapışma dahil. u sıfırıncı derece tutulur.
    f_pos: +x yönünde giderken, f_neg: −x yönünde giderken sürtünme ivmesi. (x, ẋ) örnek anlarında döner."""
    n = len(t)
    xs, vs = np.empty(n), np.empty(n)
    x, v = float(x0), float(v0)
    xs[0], vs[0] = x, v
    for i in range(n - 1):
        dt = float(t[i + 1] - t[i])
        if dt <= 0:
            xs[i + 1], vs[i + 1] = x, v
            continue
        k = max(1, int(math.ceil(dt / h_max)))
        h = dt / k
        drive = a * float(u[i])
        for _ in range(k):
            if v == 0.0:
                if drive > f_pos:
                    acc = drive - f_pos
                elif drive < -f_neg:
                    acc = drive + f_neg
                else:
                    continue                          # yapışık
                v_new = (v + h * acc) / (1.0 + h * c)
            else:
                f = f_pos if v > 0 else -f_neg
                v_new = (v + h * (drive - f)) / (1.0 + h * c)   # yarı örtük: sönüm terimi kararlı
                if v_new * v < 0:                     # sıfırdan geçiş: dur (sonraki alt adım yapışmayı denetler)
                    x += 0.5 * h * v * abs(v / (v - v_new))
                    v = 0.0
                    continue
            x += 0.5 * h * (v + v_new)
            v = v_new
        xs[i + 1], vs[i + 1] = x, v
    return xs, vs


@dataclass
class CartFit:
    """Araba/motor kestirimi. alpha [N/V], b_t [N·s/m], F_c [N] (F_c_pos/F_c_neg: +x/−x yönü), M_t [kg]."""
    M_t: float
    alpha: float
    b_t: float
    F_c: float
    F_c_pos: float
    F_c_neg: float
    rmse_x: float                        # konum artığının karekök ortalaması [m]
    voltages: list[float]
    segments: list[CartSegment]
    tau: float = 0.0                     # mekanik zaman sabiti M_t/b_t [s]
    warnings: list[str] = field(default_factory=list)


def fit_cart_steps(segments: list[CartSegment], M_t: float, guess: tuple | None = None) -> CartFit:
    """Basamak dilimlerinden α, b_t, F_c (çıkış hatası en küçük kareler). guess: (α, b_t, F_c) [N/V, N·s/m, N]."""
    from scipy.optimize import least_squares

    if not segments:
        raise ValueError("kayıtta STEP (basamak testi) bölgesi yok")
    if M_t <= 0:
        raise ValueError("M_t pozitif olmalı")
    warnings = []
    levels = sorted({round(float(np.max(np.abs(s.u))), 2) for s in segments if np.any(s.u != 0)})
    if len(levels) < 2 or levels[-1] - levels[0] < 0.5:
        warnings.append("Yalnız bir gerilim düzeyi var: α ile Coulomb sürtünmesi zayıf ayrışır. "
                        "En az iki farklı V ile (ör. 2, 3.5, 5 V) test yapın.")
    dts = np.concatenate([np.diff(s.t) for s in segments])
    if np.median(dts) > 0.0035:
        warnings.append(f"Örnekleme aralığı {np.median(dts) * 1000:.1f} ms: gerilim geçişleri kayıtta en çok bu kadar "
                        "kayabilir. Test öncesi set_param telemetry_hz 500 önerilir.")

    # ilk tahmin: verilen ya da veriden (en yüksek hız ve kabaca 50 ms zaman sabiti)
    if guess is not None:
        p0 = np.array([guess[0], guess[1], guess[2], guess[2]], float) / M_t
    else:
        c0 = 1.0 / 0.05
        vmax = max(float(np.max(np.abs(np.diff(s.x) / np.maximum(np.diff(s.t), 1e-6)))) for s in segments)
        a0 = c0 * vmax / (0.7 * max(levels or [1.0]))
        p0 = np.array([a0, c0, 0.3 * a0 * min(levels or [1.0]), 0.3 * a0 * min(levels or [1.0])])
    # sınırların içinde başla (ör. parametre dosyasında T_f = 0 → F_c tahmini 0 olurdu)
    p0 = np.maximum(p0, 0.02 * np.abs(p0[0]) + 1e-3)

    def residuals(q):
        a, c, fp, fn = q
        out = []
        for s in segments:
            xm, _ = simulate_cart(s.t, s.u, s.x[0], 0.0, a, c, fp, fn)
            out.append(xm - s.x)
        return np.concatenate(out)

    best = None
    for start in (p0, p0 * np.array([1.0, 2.0, 0.5, 0.5]), p0 * np.array([1.5, 1.0, 1.5, 1.5])):
        r = least_squares(residuals, start, bounds=(np.full(4, 1e-6), np.full(4, np.inf)),
                          x_scale=np.abs(start) + 1e-6, diff_step=1e-3)
        if best is None or r.cost < best.cost:
            best = r
    a, c, fp, fn = best.x
    res = residuals(best.x)
    for s in segments:
        s.x_model, s.v_model = simulate_cart(s.t, s.u, s.x[0], 0.0, a, c, fp, fn)
    alpha, b_t = a * M_t, c * M_t
    F_pos, F_neg = fp * M_t, fn * M_t
    if F_pos > 0 and abs(F_pos - F_neg) / max(F_pos, F_neg) > 0.3:
        warnings.append(f"Sürtünme yöne göre çok farklı (+x {F_pos:.2f} N, −x {F_neg:.2f} N): ray hizası/kayış gerginliği "
                        "kontrol edilmeli; modele ortalama yazıldı.")
    return CartFit(M_t=M_t, alpha=alpha, b_t=b_t, F_c=(F_pos + F_neg) / 2, F_c_pos=F_pos, F_c_neg=F_neg,
                   rmse_x=float(np.sqrt(np.mean(res ** 2))), voltages=levels, segments=segments,
                   tau=M_t / b_t if b_t > 0 else math.inf, warnings=warnings)


@dataclass
class MotorSplit:
    """CartFit'in motor sabitlerine ayrıştırılması (MotorParams alanları) ve araba viskoz sürtünmesi b."""
    R: float
    Kt: float
    Ke: float
    T_f: float
    b: float
    beta: float
    R_measured: bool
    warnings: list[str] = field(default_factory=list)


def split_motor(fit: CartFit, base: PendulumParams, R: float | None = None) -> MotorSplit:
    m = base.motor
    N, r = m.gear, m.r_pulley
    bm = m.B_m * N ** 2 / r ** 2
    warnings = []
    measured = R is not None
    if measured:
        if R <= 0:
            raise ValueError("R pozitif olmalı")
        Kt = fit.alpha * R * r / N
        Ke = Kt
        beta = fit.alpha ** 2 * R
        b = fit.b_t - beta - bm
        if b < 0:
            warnings.append(f"b_t ({fit.b_t:.2f}) < β = α²R ({beta:.2f}): araba viskoz sürtünmesi negatif çıktı, 0 alındı. "
                            "R ölçümü (sıcak sargı, fırça direnci) ya da M_t gözden geçirilmeli.")
            b = 0.0
    else:
        R = m.R
        b = base.b
        Kt = fit.alpha * R * r / N
        beta = fit.b_t - b - bm
        if beta <= 0:
            raise ValueError(f"b_t ({fit.b_t:.3f}) parametrelerdeki b'den küçük: R'yi ölçüp --R ile verin")
        Ke = beta * R * r ** 2 / (Kt * N ** 2)
        warnings.append("R ölçülmedi: R ve b parametrelerdeki gibi bırakıldı, Kt/Ke ölçülen α ve β'yı verecek şekilde "
                        "seçildi (Kt ≠ Ke olabilir). Sargı direncini ölçüp --R ile vermek önerilir.")
    return MotorSplit(R=R, Kt=Kt, Ke=Ke, T_f=fit.F_c * r / N, b=b, beta=beta, R_measured=measured,
                      warnings=warnings)


# ============================================================ sarkaç serbest salınımı
@dataclass
class SwingFit:
    """Serbest salınım kestirimi. omega_n: küçük genlik doğal frekansı [rad/s], sigma: sönüm hızı [1/s]."""
    omega_n: float
    omega_d: float
    sigma: float
    sigma_logdec: float                  # tepe noktalarından logaritmik azalma (çapraz kontrol)
    amp_mean_deg: float                  # düzeltmede kullanılan ortalama genlik
    rmse_deg: float
    t: np.ndarray
    phi: np.ndarray
    phi_model: np.ndarray
    cart_travel: float
    warnings: list[str] = field(default_factory=list)

    @property
    def period(self) -> float:
        return 2 * math.pi / self.omega_n

    @property
    def zeta(self) -> float:
        return self.sigma / self.omega_n


def _peaks(y: np.ndarray) -> np.ndarray:
    """Yerel maksimum indeksleri (düz tepelerde ilk örnek)."""
    i = np.where((y[1:-1] > y[:-2]) & (y[1:-1] >= y[2:]))[0] + 1
    return i


def fit_free_swing(session=None, *, t=None, th=None, x=None, max_amp_deg: float = 15.0,
                   min_amp_deg: float = 1.0) -> SwingFit:
    """Motor kapalı serbest salınım kaydından ω_n ve σ. Genliği max_amp_deg'in altına inen ilk tepeden
    min_amp_deg'e inene kadarki bölüm kullanılır. session yerine t, th (ve isteğe bağlı x) dizileri verilebilir."""
    from scipy.optimize import least_squares

    if session is not None:
        mode = np.array(session.mode)
        idle = np.isin(mode, ("IDLE", "FAULT"))
        if not idle.any():
            raise ValueError("kayıtta motorun kapalı olduğu (IDLE) bölge yok")
        sl = max(_contiguous(idle), key=lambda s: s.stop - s.start)    # en uzun motor kapalı bölüm
        t, th, x = session.t[sl], session.th[sl], session.x[sl]
    t = np.asarray(t, float)
    phi = np.arctan2(np.sin(np.asarray(th, float) - math.pi), np.cos(np.asarray(th, float) - math.pi))
    warnings = []
    pk = _peaks(np.abs(phi - np.median(phi)))
    amps = np.abs(phi - np.median(phi))[pk]
    use = np.where((amps <= math.radians(max_amp_deg)) & (amps >= math.radians(min_amp_deg)))[0]
    if len(use) < 6:
        raise ValueError("yeterli salınım yok: sarkacı ~10–15° saptırıp bırakın, en az 10 tam salınım kaydedin")
    i0, i1 = pk[use[0]], pk[use[-1]]
    t_s, p_s = t[i0:i1 + 1], phi[i0:i1 + 1]
    t_rel = t_s - t_s[0]

    # ilk tahminler: sıfır geçişlerinden periyot, tepe noktalarından log azalma
    p_c = p_s - np.mean(p_s)
    zc = np.where(np.diff(np.signbit(p_c)))[0]
    if len(zc) < 4:
        raise ValueError("salınım periyodu bulunamadı")
    T_d0 = 2 * float(np.mean(np.diff(t_s[zc])))
    pos = _peaks(p_c)
    pos = pos[p_c[pos] > 0]
    if len(pos) >= 3:
        A = p_c[pos]
        slope = np.polyfit(t_rel[pos], np.log(A), 1)[0]
        sigma_ld = max(0.0, -float(slope))
    else:
        sigma_ld = 0.0
    w0 = 2 * math.pi / T_d0
    A0 = float(np.max(np.abs(p_c[: max(3, len(p_c) // 10)])))

    def model(q, tt):
        A, s, w, ps, off = q
        return A * np.exp(-s * tt) * np.cos(w * tt + ps) + off

    best = None
    for ps0 in (0.0, math.pi / 2, math.pi, -math.pi / 2):
        r = least_squares(lambda q: model(q, t_rel) - p_s, [A0, sigma_ld, w0, ps0, float(np.mean(p_s))])
        if best is None or r.cost < best.cost:
            best = r
    A, sigma, w_d, ps, off = best.x
    if A < 0:
        A, ps = -A, ps + math.pi
    sigma = max(0.0, float(sigma))
    phi_model = model([A, sigma, w_d, ps, off], t_rel)
    # büyük genlik düzeltmesi: genliğin karesinin zaman ortalaması
    env2 = (A * np.exp(-sigma * t_rel)) ** 2
    a2 = float(np.mean(env2))
    w_d0 = float(w_d) / (1.0 - a2 / 16.0)
    omega_n = math.sqrt(w_d0 ** 2 + sigma ** 2)
    if sigma_ld > 0 and abs(sigma - sigma_ld) > 0.3 * max(sigma, sigma_ld):
        warnings.append(f"Sönüm iki yöntemde farklı (eğri uydurma σ = {sigma:.4f}, log azalma {sigma_ld:.4f} 1/s): "
                        "pivotta kuru (Coulomb) sürtünme baskın olabilir; c yaklaşık kabul edilmeli.")
    travel = 0.0
    if x is not None:
        xx = np.asarray(x, float)[i0:i1 + 1]
        travel = float(np.max(xx) - np.min(xx))
        if travel > 0.002:
            warnings.append(f"Araba salınım sırasında {travel * 1000:.1f} mm hareket etti: pivot sabit varsayımı bozulur. "
                            "Arabayı ray üzerinde elle sabit tutup tekrarlayın.")
    return SwingFit(omega_n=omega_n, omega_d=float(w_d), sigma=sigma, sigma_logdec=sigma_ld,
                    amp_mean_deg=math.degrees(math.sqrt(a2)),
                    rmse_deg=float(np.degrees(np.sqrt(np.mean((phi_model - p_s) ** 2)))),
                    t=t_s, phi=p_s, phi_model=phi_model, cart_travel=travel, warnings=warnings)


@dataclass
class PendulumEstimate:
    m: float
    l: float
    I: float
    J: float
    c: float
    method: str
    warnings: list[str] = field(default_factory=list)


def pendulum_from_swing(fit: SwingFit, m: float, *, l: float | None = None, I: float | None = None,
                        l_hint: float | None = None, g: float = G_DEFAULT) -> PendulumEstimate:
    """Tek kayıt. l verilirse (ağırlık merkezi bıçak sırtında dengelenerek ölçülür; ÖNERİLEN): J = m·g·l/ω², I = J − m·l².
    Yalnız I verilirse m·l² − (m·g/ω²)·l + I = 0'dan l; iki kökten l_hint'e yakın olan seçilir. I ≈ m·l² olan
    sarkaçlarda (bu projedeki gibi) iki kök birbirine yakındır ve l, I'daki hataya çok duyarlıdır."""
    w2 = fit.omega_n ** 2
    if l is not None:
        if l <= 0:
            raise ValueError("l pozitif olmalı")
        J = m * g * l / w2
        I_est = J - m * l * l
        warnings = []
        if I_est < 0:
            warnings.append(f"I negatif çıktı ({I_est:.2e}): l ya da m ölçümü hatalı olabilir; I = 0 alındı.")
            I_est = 0.0
        return PendulumEstimate(m=m, l=l, I=I_est, J=J, c=2 * fit.sigma * J, method="tek kayıt (m, l ölçülen)",
                                warnings=warnings)
    if I is None:
        raise ValueError("l ya da I verilmeli")
    if l_hint is None:
        raise ValueError("I ile çözümde l_hint (beklenen l) verilmeli")
    k = m * g / w2
    disc = k * k - 4 * m * I
    if disc < 0:
        raise ValueError(f"ω_n = {fit.omega_n:.3f} rad/s, verilen m ve I ile tutarsız (I çok büyük)")
    roots = [(k + math.sqrt(disc)) / (2 * m), (k - math.sqrt(disc)) / (2 * m)]
    roots = [r for r in roots if r > 0]
    l = min(roots, key=lambda r: abs(r - l_hint))
    J = I + m * l * l
    warnings = []
    if len(roots) == 2 and abs(roots[0] - roots[1]) < 0.3 * max(roots):
        warnings.append("İki kök birbirine yakın: l, I'daki hataya çok duyarlı. l'yi dengeleyerek ölçüp --l ile verin "
                        "ya da iki kayıt yöntemini kullanın.")
    return PendulumEstimate(m=m, l=l, I=I, J=J, c=2 * fit.sigma * J, method=METHOD_I,
                            warnings=warnings)


def pendulum_from_two_swings(fit1: SwingFit, fit2: SwingFit, m: float, dm: float, L: float,
                             dm_I: float = 0.0, g: float = G_DEFAULT) -> PendulumEstimate:
    """İki kayıt: fit1 asıl sarkaç (kütle m), fit2 pivottan L uzağa Δm eklenmiş hâli (Δm'in kendi ataleti dm_I).
    I bilinmeden l, I, J; c fit1'den. Sonuç fit1'in (asıl) yapılandırmasıdır."""
    if dm <= 0 or L <= 0:
        raise ValueError("dm ve L pozitif olmalı")
    w1, w2 = fit1.omega_n ** 2, fit2.omega_n ** 2
    # s = m·l:  w2·(s·g/w1 + Δm·L² + dm_I) = (s + Δm·L)·g
    den = g * (w2 / w1 - 1.0)
    if abs(den) < 1e-9:
        raise ValueError("iki kaydın frekansı aynı: eklenen kütle etkisiz (L'yi değiştirin ya da Δm'i artırın)")
    s = (dm * L * g - w2 * (dm * L * L + dm_I)) / den
    if s <= 0:
        raise ValueError("çözüm fiziksel değil (m·l ≤ 0): Δm, L ve kayıtların sırasını kontrol edin")
    J = s * g / w1
    l = s / m
    I = J - m * l * l
    warnings = []
    rel = abs(w2 / w1 - 1.0)
    if rel < 0.03:
        warnings.append(f"İki frekans yalnız %{rel * 50:.1f} farklı: sonuç gürültüye çok duyarlı. Δm'i artırın ya da "
                        "L'yi pivottan daha uzağa (ya da yakına) alın.")
    if I < 0:
        warnings.append(f"I negatif çıktı ({I:.2e}): ölçüm hatası; I = 0 alındı.")
        I = 0.0
    return PendulumEstimate(m=m, l=l, I=I, J=J, c=2 * fit1.sigma * J, method="iki kayıt (Δm eklenerek)",
                            warnings=warnings)


# ============================================================ params.json önerisi
def propose_params(base: PendulumParams, cart: CartFit | None = None, motor: MotorSplit | None = None,
                   pend: PendulumEstimate | None = None, M: float | None = None,
                   source: str = "", m_measured: bool = False) -> tuple[dict, list[tuple[str, float, float]]]:
    """Ölçülenleri base'e uygulayıp params.json biçiminde sözlük ve (ad, eski, yeni) satırları döndürür.
    `placeholder` yalnız her şey gerçekten ölçüldüyse False olur: araba/motor (M tartılmış, R ölçülmüş) ve sarkaç
    (m tartılmış: m_measured; l ölçülmüş ya da iki kayıt yöntemi; I'dan çözülen kaba l sayılmaz)."""
    d = base.to_dict()
    rows: list[tuple[str, float, float]] = []

    def put(key, val, sub=None):
        tgt = d["motor"] if sub == "motor" else d
        old = tgt[key]
        tgt[key] = float(val)
        rows.append((("motor." if sub else "") + key, float(old), float(val)))

    if M is not None:
        put("M", M)
    if pend is not None:
        put("m", pend.m)
        put("l", pend.l)
        put("I", pend.I)
        put("c", pend.c)
    if motor is not None:
        put("b", motor.b)
        put("R", motor.R, "motor")
        put("Kt", motor.Kt, "motor")
        put("Ke", motor.Ke, "motor")
        put("T_f", motor.T_f, "motor")
    measured = []
    if cart is not None and motor is not None:
        measured.append(f"araba/motor basamak testi (V = {', '.join(f'{v:g}' for v in cart.voltages)} V; "
                        f"α = {cart.alpha:.3f} N/V, b_t = {cart.b_t:.2f} N·s/m, F_c = {cart.F_c:.2f} N; "
                        f"R {'ölçüldü' if motor.R_measured else 'ölçülmedi'})")
    if pend is not None:
        measured.append(f"sarkaç serbest salınım ({pend.method})")
    complete = (cart is not None and motor is not None and motor.R_measured and M is not None
                and pend is not None and pend.method != METHOD_I and m_measured)
    d["placeholder"] = False if complete else bool(base.placeholder)
    note = "Sistem tanılama ile ölçüldü: " + "; ".join(measured) + (f". Kaynak: {source}" if source else "")
    d["_aciklama"] = note + ". Ölçülmeyen alanlar önceki dosyadan: " + (base.note or "")
    d["note"] = note
    PendulumParams.from_dict(d)                   # doğrulama: geçersiz değer burada yakalanır
    return d, rows


# ============================================================ grafikler
def plot_cart_fit(fit: CartFit, path=None):
    """Her basamak için ölçülen ve model konum/hız ile gerilim. path verilirse PNG kaydeder; Figure döner."""
    import matplotlib
    matplotlib.use("Agg", force=False)
    import matplotlib.pyplot as plt

    n = len(fit.segments)
    fig, axes = plt.subplots(2, n, figsize=(4.2 * n, 6), squeeze=False, sharex="col")
    for j, s in enumerate(fit.segments):
        tt = s.t - s.t[0]
        ax = axes[0, j]
        ax.plot(tt, s.x * 100, ".", ms=2, label="ölçülen")
        ax.plot(tt, s.x_model * 100, "-", lw=1.2, label="model")
        ax.set_ylabel("x [cm]")
        ax.set_title(f"basamak {j + 1}: |V| = {np.max(np.abs(s.u)):.2f} V")
        ax.grid(alpha=0.3)
        ax2 = axes[1, j]
        v_meas = np.gradient(s.x, s.t)
        ax2.plot(tt, v_meas, ".", ms=2, label="ölçülen (türev)")
        ax2.plot(tt, s.v_model, "-", lw=1.2, label="model")
        ax2.set_ylabel("ẋ [m/s]")
        ax2.set_xlabel("t [s]")
        ax2.grid(alpha=0.3)
        axu = ax2.twinx()
        axu.step(tt, s.u, where="post", color="0.6", lw=0.8)
        axu.set_ylabel("u [V]", color="0.5")
    axes[0, 0].legend(loc="best", fontsize=8)
    axes[1, 0].legend(loc="best", fontsize=8)
    fig.suptitle(f"Araba/motor: α = {fit.alpha:.3f} N/V, b_t = {fit.b_t:.2f} N·s/m, F_c = {fit.F_c:.2f} N "
                 f"(M_t = {fit.M_t:.3f} kg, konum RMSE {fit.rmse_x * 1000:.2f} mm)")
    fig.tight_layout()
    if path is not None:
        fig.savefig(path, dpi=120)
    return fig


def plot_swing_fit(fits: list[SwingFit], path=None, labels=None):
    """Serbest salınım: ölçülen ve model açı, artık. path verilirse PNG kaydeder; Figure döner."""
    import matplotlib
    matplotlib.use("Agg", force=False)
    import matplotlib.pyplot as plt

    n = len(fits)
    fig, axes = plt.subplots(2, n, figsize=(6 * n, 5.5), squeeze=False, gridspec_kw={"height_ratios": [3, 1]})
    for j, f in enumerate(fits):
        tt = f.t - f.t[0]
        ax = axes[0, j]
        ax.plot(tt, np.degrees(f.phi), ".", ms=2, label="ölçülen")
        ax.plot(tt, np.degrees(f.phi_model), "-", lw=1, label="model")
        ax.set_ylabel("θ − π [°]")
        lab = labels[j] if labels else f"kayıt {j + 1}"
        ax.set_title(f"{lab}: T = {f.period:.4f} s, σ = {f.sigma:.4f} 1/s, ζ = {f.zeta:.4f}")
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
        axr = axes[1, j]
        axr.plot(tt, np.degrees(f.phi - f.phi_model), lw=0.6)
        axr.set_ylabel("artık [°]")
        axr.set_xlabel("t [s]")
        axr.grid(alpha=0.3)
    fig.tight_layout()
    if path is not None:
        fig.savefig(path, dpi=120)
    return fig
