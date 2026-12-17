"""Araba-sarkaç sisteminin lineer OLMAYAN hareket denklemleri (Lagrange).

    (M+m) ẍ − m l cosθ θ̈ + m l sinθ θ̇² = F − b ẋ − F_c sgn(ẋ)
    −m l cosθ ẍ + J θ̈ − m g l sinθ       = − c θ̇          (J = I + m l²)

θ = 0 dik konumdur; θ > 0 sarkaç SOLA (−x yönüne) yatık demektir (mekatronik raporu 8.1.3, #50).
x ve F sağa (+x) pozitiftir. Sarkacın ağırlık merkezi (x − l·sinθ, l·cosθ) noktasındadır. Denklemler
mekatronik raporunun Tablo 7'si ve Matlab modeliyle aynıdır (c ve sürtünme dışında). Kodda M yerine M_eff kullanılır (DC motorda rotor ataleti dahil), b yerine b_cart
(DC motorda motor mili viskoz sürtünmesi B_m dahil). F_c = T_f·N/r motorun Coulomb sürtünmesidir;
doğrusallaştırmada ihmal edilir. sgn(ẋ) yerine tanh(ẋ / v_s) kullanılır: sıfır hız çevresindeki
eğim FRICTION_RATE ile sınırlanır, böylece sabit adımlı RK4 sürtünme yüzünden titremez/ıraksamaz.
accel_to_input (swing-up) F_c'yi telafi eder; firmware'deki accelToVolt da aynısını yapar.
LQR (dengede) ve homing telafi kullanmaz; homing sürtünmeyi hız döngüsünün integraliyle karşılar (#30).
Bu fonksiyonlar simülasyonda (ode45 / solve_ivp) "gerçek dünya" olarak kullanılır; LQR tasarımı ise linearize.py'deki doğrusallaştırılmış modelle yapılır.
Skaler `math` kullanılır: 500 Hz × RK4 alt adımlarda NumPy'den ~10 kat hızlıdır.
"""

from __future__ import annotations

import math

import numpy as np

from .params import PendulumParams

# Coulomb sürtünmesinin sıfır hız çevresindeki en büyük "sönüm / araba kütlesi" oranı [1/s].
# 200 1/s: 10 ms'lik RK4 adımında bile kararlı (h·200 = 2 < 2.78); gerçekçi T_f'de v_s ~1 cm/s.
FRICTION_RATE = 200.0
# Telafide bu hızın altında araba duruyor sayılır; yön istenen ivmeden alınır (firmware: FC_V_COMP)
V_COMP = 0.01
# Pivot Coulomb sürtünmesi yumuşatma bandı [rad/s] (gerçek düzenek modeli: tanh(ω / 0.05))
PIVOT_FRICTION_W = 0.05


def coulomb_friction(p: PendulumParams, dx: float) -> float:
    """Arabaya etkiyen Coulomb sürtünme kuvveti ≈ F_c·sgn(ẋ) [N] (yumuşatılmış)."""
    Fc = p.F_coulomb
    if Fc <= 0.0:
        return 0.0
    v_s = Fc / (p.M_eff * FRICTION_RATE)
    return Fc * math.tanh(dx / v_s)


def pivot_coulomb_torque(p: PendulumParams, dth: float) -> float:
    """Pivota etkiyen Coulomb (kuru) sürtünme torku ≈ T_piv·sgn(θ̇) [N·m] (yumuşatılmış)."""
    Tp = p.c_coulomb
    if Tp <= 0.0:
        return 0.0
    w_s = max(PIVOT_FRICTION_W, Tp / (p.J * FRICTION_RATE))
    return Tp * math.tanh(dth / w_s)


def coulomb_compensation(p: PendulumParams, dx: float, a: float) -> float:
    """Coulomb sürtünmesini yenmek için eklenen kuvvet [N]: hareket yönünde F_c; araba duruyorsa
    istenen ivme a yönünde (ilk kalkışta statik sürtünmeyi aşmak için)."""
    Fc = p.F_coulomb
    d = dx if abs(dx) > V_COMP else a
    if Fc <= 0.0 or d == 0.0:
        return 0.0
    return math.copysign(Fc, d)


def cart_force(p: PendulumParams, dx: float, u: float) -> float:
    """Giriş u'yu arabaya etkiyen kuvvete çevirir (force / voltage modları)."""
    if p.input_mode == "force":
        return u
    if p.input_mode == "voltage":
        return p.motor.alpha * u - p.motor.beta * dx
    raise ValueError("acceleration modunda kuvvet tanımlı değil")


def accelerations(p: PendulumParams, s, u: float, f_cart: float = 0.0,
                  f_pole: float = 0.0) -> tuple[float, float]:
    """(ẍ, θ̈) döndürür.

    f_cart: arabaya etkiyen ek yatay kuvvet [N] (Matlab'daki "Apply push" gibi dış itme).
    f_pole: sarkacın ağırlık merkezine etkiyen ek yatay kuvvet [N] (+: sağa). Ağırlık merkezi x − l·sinθ'da
            olduğundan genelleştirilmiş kuvvetleri: x denklemine f_pole, θ denklemine −f_pole·l·cosθ
            (sağa itme sarkacı sağa, yani θ'yı azaltan yöne yatırır).
    """
    _, dx, th, dth = s
    sin, cos = math.sin(th), math.cos(th)
    ml = p.m * p.l
    if p.input_mode == "acceleration":
        ddx = u                                  # araba ivmesi dayatılır: araba itmesi etkisiz
        ddth = (ml * p.g * sin - p.c * dth - pivot_coulomb_torque(p, dth) + ml * cos * ddx - f_pole * p.l * cos) / p.J
        return ddx, ddth
    F = cart_force(p, dx, u)
    # 2x2 kütle matrisini açık formülle çöz
    a11, a12, a22 = p.M_eff + p.m, -ml * cos, p.J
    r1 = F + f_cart + f_pole - p.b_cart * dx - coulomb_friction(p, dx) - ml * sin * dth * dth
    r2 = ml * p.g * sin - p.c * dth - pivot_coulomb_torque(p, dth) - f_pole * p.l * cos
    det = a11 * a22 - a12 * a12
    ddx = (a22 * r1 - a12 * r2) / det
    ddth = (a11 * r2 - a12 * r1) / det
    return ddx, ddth


def dynamics(s, u: float, p: PendulumParams) -> np.ndarray:
    """ṡ = f(s, u). s = [x, dx, th, dth]."""
    ddx, ddth = accelerations(p, s, u)
    return np.array([s[1], ddx, s[3], ddth])


def accel_to_input(p: PendulumParams, s, a: float, coulomb: bool = True,
                   pivot_coulomb: bool = True) -> float:
    """İstenen araba ivmesi a'yı sağlayacak girişi hesaplar (geri besleme doğrusallaştırma).

    Swing-up kontrolcüsü ivme cinsinden çalışır; bu fonksiyon onu motor girişine çevirir.
    coulomb=False: araba Coulomb telafisi eklenmez (homing; yanlış T_f tahmini homing'i bitirmez, bkz. #30).
    pivot_coulomb: varsayılan True (simülatördeki dynamics ile tutarlı); referans JSON firmware'deki accelToVolt
    pivot Coulomb torkunu (T_piv ≈ 0.0034 N·m) ihmal eder — gerekirse False geçilebilir.
    """
    if p.input_mode == "acceleration":
        return a
    _, dx, th, dth = s
    sin, cos = math.sin(th), math.cos(th)
    ml = p.m * p.l
    piv_t = pivot_coulomb_torque(p, dth) if pivot_coulomb else 0.0
    ddth = (ml * p.g * sin - p.c * dth - piv_t + ml * cos * a) / p.J
    F = (p.M_eff + p.m) * a - ml * cos * ddth + ml * sin * dth * dth + p.b_cart * dx \
        + (coulomb_compensation(p, dx, a) if coulomb else 0.0)
    if p.input_mode == "force":
        return F
    return (F + p.motor.beta * dx) / p.motor.alpha


def energy(p: PendulumParams, th: float, dth: float) -> float:
    """Sarkacın enerjisi; dik ve durağan konumda 0, aşağıda durağan iken −2mgl."""
    return 0.5 * p.J * dth * dth + p.m * p.g * p.l * (math.cos(th) - 1.0)


def wrap_angle(th: float) -> float:
    """Açıyı (−π, π] aralığına sarar."""
    return math.atan2(math.sin(th), math.cos(th))
