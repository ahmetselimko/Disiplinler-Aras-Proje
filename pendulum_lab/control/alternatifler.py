"""LQR'ye alternatif denge kontrolcüleri: kutup yerleştirme ve çift döngülü (kaskad) PID.

Adil kıyas için her kontrolcü `Supervisor`'ın İÇİNDE çalışır; yalnız BALANCE modundaki denge yasası
değişir. Mod geçişleri, FAULT, ±u_max kırpması, Ts ve (simülatördeki) sensör/Kalman zinciri LQR ile
birebir aynıdır. Hepsi nominal parametrelerle, aynı ayrık modelle (c2d, ZOH, Ts) tasarlanır.

Kutup yerleştirme: u = −K·e (LQR ile aynı yapı), K = place(Ad, Bd, e^{p·Ts}).
Kaskad PID (θ sola yatınca pozitif):
    θ_ref = sat(Kpx·(x − x_ref) + Kdx·ẋ, ±θ_ref_max)          dış (konum) döngüsü, yavaş
    e_θ   = θ − θ_ref
    u     = −(Kpθ·e_θ + Kdθ·θ̇ + Kiθ·∫e_θ dt)                     iç (açı) döngüsü, hızlı
x > 0 iken sarkacı sola (+θ) yatırıp arabayı geri getirir (ters sarkacın minimum-faz-dışı davranışı).
Kiθ = 0 ve doyumsuz bölgede bu, K = [−Kpθ·Kpx, −Kpθ·Kdx, Kpθ, Kdθ] olan statik durum geri beslemesine
eşittir (`cascade_equivalent_K`); yani kaskad PD-PD yapı olarak LQR'den zayıf değildir — fark ayar
yöntemindedir.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np
from scipy.signal import place_poles

from ..model.dynamics import wrap_angle
from ..model.linearize import linearize
from ..model.params import PendulumParams
from .lqr import c2d
from .supervisor import Mode, Supervisor

ITAE4 = np.array([-0.424 + 1.263j, -0.424 - 1.263j, -0.626 + 0.4141j, -0.626 - 0.4141j])  # ω0 = 1


# --------------------------------------------------------------------------- kutup yerleştirme
def design_pole_placement(p: PendulumParams, poles_c, Ts: float):
    """Sürekli kutupları (s düzlemi) e^{s·Ts} ile ayrığa taşıyıp yerleştirir. (K (1×4), ayrık özdeğerler)."""
    A, B = linearize(p)
    Ad, Bd = c2d(A, B, Ts)
    poles_d = np.exp(np.asarray(poles_c, dtype=complex) * Ts)
    K = place_poles(Ad, Bd, poles_d, method="YT").gain_matrix
    return K, np.linalg.eigvals(Ad - Bd @ K)


def pair(wn: float, zeta: float):
    """ωn, ζ'li karmaşık eşlenik kutup çifti."""
    re, im = -zeta * wn, wn * math.sqrt(max(0.0, 1 - zeta**2))
    return [complex(re, im), complex(re, -im)]


def pp_zeta_poles(lqr_poles_c, zeta: float = 0.7):
    """LQR kutuplarını büyüklüğe göre ikişer gruplar; her çiftin geometrik ortalama büyüklüğünde ζ'li çift.

    Kutup çarpımı (karakteristik polinomun sabit terimi, dolayısıyla konum kazancı K[0]) LQR ile aynı kalır.
    """
    mags = np.sort(np.abs(np.asarray(lqr_poles_c)))[::-1]
    return pair(math.sqrt(mags[0] * mags[1]), zeta) + pair(math.sqrt(mags[2] * mags[3]), zeta)


def pp_itae_poles(w0: float):
    """4. derece ITAE deseni, ω0 ölçeğinde. Kıyasta ω0 = 2·p_açık (PID iç döngüsüyle aynı hız kuralı)."""
    return list(ITAE4 * w0)


# --------------------------------------------------------------------------- kaskad PID
@dataclass
class CascadeGains:
    Kp_th: float      # [V/rad]
    Kd_th: float      # [V·s/rad]
    Ki_th: float      # [V/(rad·s)]
    Kp_x: float       # [rad/m]
    Kd_x: float       # [rad·s/m]
    th_ref_max_deg: float = 10.0

    def to_dict(self):
        return asdict(self)


def cascade_equivalent_K(g: CascadeGains) -> np.ndarray:
    """Kiθ ve θ_ref doyumu yok sayılırsa kaskadın eşdeğer statik K'sı (u = −K·s)."""
    return np.array([[-g.Kp_th * g.Kp_x, -g.Kp_th * g.Kd_x, g.Kp_th, g.Kd_th]])


def cascade_e_vec(g: CascadeGains) -> np.ndarray:
    """e_θ = θ − θ_ref'in durum cinsinden satırı (θ_ref doyumsuz): [−Kpx, −Kdx, 1, 0]."""
    return np.array([[-g.Kp_x, -g.Kd_x, 1.0, 0.0]])


def cascade_continuous_poles(A, B, g: CascadeGains) -> np.ndarray:
    """Sürekli kapalı çevrim (durum [s, ξ], ξ̇ = e_θ, u = −(K_eş·s + Kiθ·ξ)) özdeğerleri."""
    return np.linalg.eigvals(_cascade_Acl(A, B, g))


def _cascade_Acl(A, B, g: CascadeGains) -> np.ndarray:
    Ke, e = cascade_equivalent_K(g), cascade_e_vec(g)
    Acl = np.zeros((5, 5))
    Acl[:4, :4] = A - B @ Ke
    Acl[:4, 4] = -B.ravel() * g.Ki_th
    Acl[4, :4] = e
    return Acl


def _affine_charpoly(fmat, n_par):
    """fmat(v) → matris; karakteristik polinom v'de afin ise (c0, M) döndürür: poly = c0 + M·v."""
    c0 = np.real(np.poly(fmat(np.zeros(n_par))))
    M = np.column_stack([np.real(np.poly(fmat(np.eye(n_par)[i]))) - c0 for i in range(n_par)])
    return c0, M


def tune_cascade_pid(p: PendulumParams, w_in: float | None = None, zeta: float = 0.7,
                     separation: float = 5.0, th_ref_max_deg: float = 10.0) -> tuple[CascadeGains, dict]:
    """Klasik ardışık döngü kapama (sequential loop closure) ile ayar. Belgelenen yöntem:

    1. İç döngü (açı PID), dış döngü açıkken, tam doğrusal modelde (araba–sarkaç bağlaşımı dahil):
       kapalı çevrim kutuplarından bir çift ωn = w_in, ζ = zeta'da ve bir gerçek kutup −w_in'de olacak
       Kpθ, Kdθ, Kiθ çözülür (kalan kutup serbest; konum modu, sıfıra yakın). Varsayılan w_in = 2·p_açık
       (açık çevrim kararsız kutbun iki katı: kararsız tesis için yaygın kural).
       Not: gerilim sürüşünde u araba HIZINI belirler, θ ise ivmeye tepki verir (u→θ transfer
       fonksiyonunun s ≈ 0'da sıfırı var). Bu yüzden iç döngü TEK BAŞINA I terimi olmadan kararlı
       olamaz (PD karakteristik polinomun sabit terimini değiştiremez); ardışık ayarda Kiθ gereklidir.
       (Dış döngü de kapalıyken PD-PD kararlı olabilir: LQR'nin K'sı tam da böyle bir PD-PD'dir.)
    2. Dış döngü (konum PD → θ_ref), iç döngü kapalıyken: θ_ref iç döngüye tek giriş olarak girer;
       yavaş çift ωn = w_in / separation, ζ = zeta olacak Kpx, Kdx çözülür (bant ayrımı 5×); diğer
       üç kutup serbest. Dış integral kullanılmaz.
    Her iki adımda karakteristik polinom kazançlara göre afindir → doğrusal denklem (yinelemesiz, kesin).
    Ayar sürekli zamanda yapılır (Ts = 2 ms kutuplara göre çok kısa); sonuç ayrık modelde denetlenir.
    """
    A, B = linearize(p)
    p_open = float(np.max(np.real(np.linalg.eigvals(A))))
    w_in = 2.0 * p_open if w_in is None else w_in
    # 1) iç: T = (s²+2ζω s+ω²)(s+ω). x durumu iç döngüde serbest (sütunu sıfır) → poly = s·Q(s),
    #    Q = (s − p4)·T = s·T − p4·T (p4 serbest kutup) → Q katsayıları (kp, kd, ki, p4)'te doğrusal
    T = np.polymul([1, 2 * zeta * w_in, w_in**2], [1, w_in])
    c0, M = _affine_charpoly(lambda v: _cascade_Acl(A, B, CascadeGains(v[0], v[1], v[2], 0.0, 0.0)), 3)
    q0, QM = c0[:-1], M[:-1]                                           # s çarpanını at
    lhs = np.column_stack([QM, np.concatenate([[0], T])])
    rhs = np.concatenate([T, [0]]) - q0
    kp, kd, ki, p4 = np.linalg.solve(lhs[1:], rhs[1:])
    # 2) dış: poly(kpx,kdx) = (s²+2ζω_o s+ω_o²)·R(s), R monik kübik (r2,r1,r0)
    w_out = w_in / separation
    P2 = np.array([1, 2 * zeta * w_out, w_out**2])
    c0, M = _affine_charpoly(lambda v: _cascade_Acl(A, B, CascadeGains(kp, kd, ki, v[0], v[1])), 2)
    R_cols = [np.convolve(P2, e)[1:] for e in ([0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1])]
    lhs = np.column_stack([M[1:]] + [-c for c in R_cols])
    rhs = np.convolve(P2, [1, 0, 0, 0])[1:] - c0[1:]
    kpx, kdx, *_ = np.linalg.solve(lhs, rhs)
    g = CascadeGains(float(kp), float(kd), float(ki), float(kpx), float(kdx), th_ref_max_deg)
    poles = np.linalg.eigvals(_cascade_Acl(A, B, g))
    info = {"w_in": w_in, "w_out": w_out, "zeta": zeta, "p_open": p_open, "inner_free_pole": float(p4),
            "poles_c": [complex(v) for v in poles]}
    return g, info


SEPARATIONS = (5.0, 8.0, 10.0, 15.0, 20.0, 30.0, 50.0)


def select_cascade_pid(p: PendulumParams, Ts: float, min_pm_deg: float = 30.0, w_in: float | None = None,
                       separations=SEPARATIONS) -> tuple[CascadeGains, dict]:
    """Klasik tasarım yinelemesi: bant ayrımını büyüterek, ayrık modelde kapalı çevrim kararlı ve faz
    payı ≥ min_pm_deg (klasik asgari hedef 30°) olan İLK (en hızlı dış döngülü) ayarı seçer."""
    A, B = linearize(p)
    Ad, Bd = c2d(A, B, Ts)
    tried, chosen = [], None
    for sep in separations:                      # hepsi hesaplanır (raporda gösterilir), ilk sağlayan seçilir
        g, info = tune_cascade_pid(p, w_in=w_in, separation=sep)
        m = stability_margins(Ad, Bd, cascade_equivalent_K(g), g.Ki_th, cascade_e_vec(g), Ts, max_delay=60)
        stable = bool(np.isfinite(m["gain_min"]))
        tried.append({"separation": sep, "stable": stable, "phase_margin_deg": m["phase_margin_deg"],
                      "delay_margin_ms": m["delay_margin_ms"]})
        if chosen is None and stable and m["phase_margin_deg"] >= min_pm_deg:
            chosen = (g, info, sep, m)
    if chosen is None:
        raise RuntimeError(f"Faz payı ≥ {min_pm_deg}° veren kaskad ayar bulunamadı: {tried}")
    g, info, sep, m = chosen
    info.update(separation=sep, tried=tried, margins=m)
    return g, info


class CascadePIDSupervisor(Supervisor):
    """Supervisor'ın aynısı; yalnız BALANCE denge yasası kaskad PID. Integral BALANCE'a girişte sıfırlanır,
    çıkış ±u_max'a dayandığında dondurulur (anti-windup)."""

    def __init__(self, p: PendulumParams, gains: CascadeGains, dt: float = 0.002, **kw):
        super().__init__(p, cascade_equivalent_K(gains), **kw)
        self.gains = gains
        self.dt = dt
        self.integ = 0.0

    def th_ref(self, s) -> float:
        g = self.gains
        lim = math.radians(g.th_ref_max_deg)
        return max(-lim, min(lim, g.Kp_x * (s[0] - self.x_ref) + g.Kd_x * s[1]))

    def lqr_input(self, s) -> float:
        g = self.gains
        e = wrap_angle(s[2]) - self.th_ref(s)
        u = -(g.Kp_th * e + g.Kd_th * s[3] + g.Ki_th * self.integ)
        if abs(u) < self.p.u_max:                 # doyumda değilken integrali büyüt
            self.integ += e * self.dt
        return u

    def update(self, s):
        before = self.mode
        u, mode = super().update(s)
        if mode == Mode.BALANCE and before != Mode.BALANCE:
            # geçiş adımında hesaplanan u eski integrali kullanmasın: sıfırla ve yeniden hesapla
            self.integ = 0.0
            u = max(-self.p.u_max, min(self.p.u_max, self.lqr_input(s)))
        return u, mode


# --------------------------------------------------------------------------- doğrusal kararlılık payları
def closed_loop_matrix(Ad, Bd, K, Ki: float = 0.0, e_vec=None, Ts: float = 0.002,
                       alpha: float = 1.0, delay: int = 0) -> np.ndarray:
    """Ayrık kapalı çevrim: durum [s(4), ξ, u-gecikme tamponu(delay)]. u = −α(K s + Ki ξ),
    ξ⁺ = ξ + Ts·e_vec·s. Kiθ = 0 ise ξ bağımsız (özdeğeri 1 değil, 0'a sabitlenir)."""
    n = Ad.shape[0]
    K = np.asarray(K, float).reshape(1, n)
    e_vec = np.zeros((1, n)) if e_vec is None else np.asarray(e_vec, float).reshape(1, n)
    integ = Ki != 0.0
    nx = n + (1 if integ else 0)
    F = np.zeros((nx, nx))
    F[:n, :n] = Ad
    G = np.zeros((nx, 1))
    G[:n] = Bd
    Kc = np.zeros((1, nx))
    Kc[0, :n] = K
    if integ:
        F[n, :n] = Ts * e_vec
        F[n, n] = 1.0
        Kc[0, n] = Ki
    if delay == 0:
        return F - alpha * G @ Kc
    N = nx + delay                     # tampon: d[0] en eski (uygulanan), d[delay-1] en yeni
    M = np.zeros((N, N))
    M[:nx, :nx] = F
    M[:nx, nx] = G.ravel()             # uygulanan = en eski
    for i in range(delay - 1):
        M[nx + i, nx + i + 1] = 1.0
    M[N - 1, :nx] = -alpha * Kc
    return M


def stability_margins(Ad, Bd, K, Ki: float = 0.0, e_vec=None, Ts: float = 0.002, max_delay: int = 200):
    """Girişten kırılmış döngü için: kazanç aralığı [α_min, α_max] (u → α·u ile kararlı kalınan),
    faz payı (|L|=1 kesişimlerinin en küçüğü) ve gecikme payı (kararlı kalınan en büyük örnek gecikmesi)."""
    def stable(alpha=1.0, delay=0):
        return bool(np.max(np.abs(np.linalg.eigvals(
            closed_loop_matrix(Ad, Bd, K, Ki, e_vec, Ts, alpha, delay)))) < 1.0)

    if not stable():                   # α = 1'de kararsız: paylar tanımsız
        return {"gain_min": math.nan, "gain_max": math.nan, "phase_margin_deg": math.nan,
                "crossover_rad_s": None, "delay_margin_steps": 0, "delay_margin_ms": 0.0}

    def edge(lo, hi):                  # lo kararlı, hi kararsız; ikiye bölme (log ölçekte)
        for _ in range(60):
            mid = math.sqrt(lo * hi)
            lo, hi = (mid, hi) if stable(mid) else (lo, mid)
        return lo
    a_max = edge(1.0, 1e3) if not stable(1e3) else math.inf
    a_min = edge(1.0, 1e-3) if not stable(1e-3) else 0.0

    # Faz payı: L(z) = Kc(z)·G(z), Kc(z) = K + Ki·Ts·e/(z−1)
    n = Ad.shape[0]
    K = np.asarray(K, float).reshape(1, n)
    e_vec = np.zeros((1, n)) if e_vec is None else np.asarray(e_vec, float).reshape(1, n)
    w = np.logspace(-2, math.log10(math.pi / Ts * 0.999), 4000)
    L = np.empty(len(w), complex)
    eye = np.eye(n)
    for i, wi in enumerate(w):
        z = np.exp(1j * wi * Ts)
        G = np.linalg.solve(z * eye - Ad, Bd)
        L[i] = ((K + Ki * Ts * e_vec / (z - 1.0)) @ G).item()
    mag = np.abs(L)
    pm, wc = math.inf, None
    for i in np.flatnonzero(np.diff(np.sign(mag - 1.0)) != 0):
        # u = −L·u → kapalı çevrim 1 + L; faz payı = 180° + ∠L (−180..180 aralığına sarılmış)
        ph = math.degrees(np.angle(L[i]))
        m = abs((ph + 180.0 + 180.0) % 360.0 - 180.0)
        if m < pm:
            pm, wc = m, float(w[i])
    dmax = 0
    for d in range(1, max_delay + 1):
        if not stable(1.0, d):
            break
        dmax = d
    return {"gain_min": a_min, "gain_max": a_max, "phase_margin_deg": pm, "crossover_rad_s": wc,
            "delay_margin_steps": dmax, "delay_margin_ms": dmax * Ts * 1e3}
