"""Fiziksel parametreler.

Mekanik tasarım bitince mekatronik ekibi değerleri config/params.json dosyasına yazar;
kodun geri kalanı hiç değişmez.

Konvansiyonlar (tüm proje boyunca aynı):
    durum  s = [x, dx, th, dth]
    x   : araba konumu [m], rayın ortası 0, sağa (+)
    th  : sarkaç açısı [rad], DİK konum 0, sarkaç SOLA (−x yönüne) yattığında (+), aşağıda ±π
          (mekatronik raporu 8.1.3, #50; Matlab dosyalarıyla aynı)
    u   : giriş — input_mode'a göre kuvvet [N], motor gerilimi [V] veya araba ivmesi [m/s^2]
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field, asdict
from pathlib import Path

INPUT_MODES = ("force", "voltage", "acceleration")
BOB_SHAPES = ("point", "sphere", "cube")


@dataclass
class MotorParams:
    """Redüktörlü DC motor + kayış kasnağı (input_mode='voltage' için).

    Buradaki varsayılanlar GENEL yer tutuculardır (Pololu 37D 12V, 10:1, GT2 40 diş; testler bunlara dayanır)
    ve projenin parametreleri DEĞİLDİR. Projenin değerleri config/params.json'dadır (#50 Aşama 2'den beri
    mekatronik raporunun JGB37-520 19:1 / HTD3M 20 diş değerleri). Arayüz params.json'ı okuyamazsa bu
    varsayılanlarla açılır ama K'yı cihaza göndermez ve gains.h dışa aktarmaz (gui/state.py params_fallback).
    """
    R: float = 2.18         # sargı direnci [ohm]
    Kt: float = 0.00892     # tork sabiti, motor mili [N·m/A]
    Ke: float = 0.01104     # zıt EMK sabiti, motor mili [V·s/rad]
    gear: float = 10.0      # redüktör oranı
    r_pulley: float = 0.0127   # kasnak yarıçapı [m] (GT2 40 diş)
    V_max: float = 12.0     # besleme gerilimi [V]
    J_rotor: float = 0.0    # rotor ataleti, motor mili [kg·m^2] — datasheet'ten girilmeli (0 = ihmal)
    T_f: float = 0.0        # Coulomb (kuru) sürtünme torku, motor mili [N·m] (0 = ihmal)
    B_m: float = 0.0        # viskoz sürtünme, motor mili [N·m·s/rad] (0 = ihmal)

    def __post_init__(self):
        if self.T_f < 0 or self.B_m < 0:
            raise ValueError("T_f ve B_m negatif olamaz")

    @property
    def coulomb_force(self) -> float:
        """T_f'nin arabaya yansıyan sabit sürtünme kuvveti: T_f·N/r [N]."""
        return self.T_f * self.gear / self.r_pulley

    @property
    def viscous_cart(self) -> float:
        """B_m'nin arabaya yansıyan viskoz sönümü: B_m·N²/r² [N·s/m]."""
        return self.B_m * self.gear ** 2 / self.r_pulley ** 2

    @property
    def reflected_mass(self) -> float:
        """Rotor ataletinin arabaya yansıyan eşdeğer kütlesi: J_rotor·N²/r² [kg]."""
        return self.J_rotor * self.gear ** 2 / self.r_pulley ** 2

    @property
    def alpha(self) -> float:
        """F = alpha*V - beta*dx  → gerilimden kuvvete kazanç [N/V]."""
        return self.Kt * self.gear / (self.R * self.r_pulley)

    @property
    def beta(self) -> float:
        """Zıt EMK'nın araba hızına yansıyan sönüm katsayısı [N·s/m]."""
        return self.Kt * self.Ke * self.gear ** 2 / (self.R * self.r_pulley ** 2)


@dataclass
class PendulumParams:
    """Araba-sarkaç parametreleri. Varsayılanlar GENEL yer tutucudur (M 0.5, m 0.2, l 0.3; MotorParams'a bakın);
    projenin değerleri config/params.json'dadır."""
    M: float = 0.5          # araba kütlesi [kg]
    m: float = 0.2          # sarkacın toplam kütlesi [kg]
    l: float = 0.3          # pivot → sarkaç ağırlık merkezi [m]
    I: float = 0.0          # sarkacın KENDİ ağırlık merkezi etrafındaki ataleti [kg·m^2]
    b: float = 0.1          # araba viskoz sürtünmesi [N·s/m]
    c: float = 0.0005       # pivot viskoz sürtünmesi [N·m·s/rad]
    c_coulomb: float = 0.0  # pivot Coulomb (kuru) sürtünme torku T_piv [N·m] (0 = ihmal)
    g: float = 9.81
    rail_half: float = 0.40  # rayın yarı boyu (orta → limit switch) [m]
    u_max: float = 12.0     # giriş doyumu (N, V veya m/s^2)
    input_mode: str = "voltage"
    motor: MotorParams = field(default_factory=MotorParams)
    note: str = "YER TUTUCU DEĞERLER — mekatronik ekibinden gerçek değerler gelince güncellenecek"
    placeholder: bool = True  # ölçülmüş değerler girilince False; True iken arayüz gerçek karta K'yı onaysız göndermez
    L_rod: float | None = None              # görsel toplam çubuk boyu [m] (None ise çizimde l kullanılır)
    encoder_m_per_tick: float | None = None  # ölçülmüş araba enkoderi ölçeği [m/tik] (None ise motor/kasnaktan hesaplanır)

    def __post_init__(self):
        if self.input_mode not in INPUT_MODES:
            raise ValueError(f"input_mode {INPUT_MODES} içinden olmalı, verilen: {self.input_mode!r}")
        if isinstance(self.motor, dict):
            self.motor = MotorParams(**self.motor)
        for name in ("M", "m", "l"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} pozitif olmalı")
        if self.I < 0:
            raise ValueError("I negatif olamaz")
        if self.c_coulomb < 0:
            raise ValueError("c_coulomb negatif olamaz")
        if self.L_rod is not None and self.L_rod <= 0:
            raise ValueError("L_rod pozitif olmalı")
        if self.L_rod is not None and self.L_rod + 1e-9 < self.l:
            raise ValueError(f"L_rod ({self.L_rod} m) ağırlık merkezi mesafesinden l ({self.l} m) küçük olamaz")
        if self.encoder_m_per_tick is not None and self.encoder_m_per_tick <= 0:
            raise ValueError("encoder_m_per_tick pozitif olmalı")
        if self.input_mode == "voltage" and self.u_max > self.motor.V_max + 1e-9:
            raise ValueError(f"u_max ({self.u_max} V) besleme gerilimini ({self.motor.V_max} V) aşamaz")

    @property
    def visual_length(self) -> float:
        """Animasyonda çizilecek toplam çubuk boyu [m] (L_rod tanımlıysa L_rod, değilse l)."""
        return self.L_rod if self.L_rod is not None else self.l

    @property
    def M_eff(self) -> float:
        """Arabanın eşdeğer kütlesi: DC motorda rotor ataleti de arabaya eklenir."""
        return self.M + (self.motor.reflected_mass if self.input_mode == "voltage" else 0.0)

    @property
    def b_cart(self) -> float:
        """Arabadaki toplam viskoz sürtünme: b + DC motorda B_m'nin yansıması [N·s/m]."""
        return self.b + (self.motor.viscous_cart if self.input_mode == "voltage" else 0.0)

    @property
    def F_coulomb(self) -> float:
        """Arabaya etkiyen Coulomb sürtünme kuvvetinin büyüklüğü: DC motorda T_f·N/r [N]."""
        return self.motor.coulomb_force if self.input_mode == "voltage" else 0.0

    @property
    def J(self) -> float:
        """Pivot etrafındaki toplam atalet (paralel eksen): I + m*l^2."""
        return self.I + self.m * self.l ** 2

    @property
    def omega_n(self) -> float:
        """Sarkacın küçük açı doğal frekansı [rad/s]."""
        return math.sqrt(self.m * self.g * self.l / self.J)

    def to_dict(self) -> dict:
        d = asdict(self)
        for opt in ("L_rod", "encoder_m_per_tick"):
            if d.get(opt) is None:
                d.pop(opt, None)
        if d.get("c_coulomb", 0.0) == 0.0:
            d.pop("c_coulomb", None)
        return d

    @classmethod
    def from_dict(cls, d: dict) -> "PendulumParams":
        d = dict(d)
        geom = d.pop("geometry", None)
        if geom:
            m, l, I = pendulum_from_geometry(**geom)
            d.update(m=m, l=l, I=I)
        d.pop("_aciklama", None)
        return cls(**d)


def bob_inertia(shape: str, mass: float, size: float) -> float:
    """Uç kütlenin kendi merkezi etrafındaki ataleti.

    shape='sphere': size = yarıçap  → 2/5 m r^2 (dolu küre)
    shape='cube'  : size = kenar    → 1/6 m a^2 (dolu küp, yüzeye paralel eksen)
    shape='point' : 0
    """
    if shape == "point":
        return 0.0
    if shape == "sphere":
        return 0.4 * mass * size ** 2
    if shape == "cube":
        return mass * size ** 2 / 6.0
    raise ValueError(f"shape {BOB_SHAPES} içinden olmalı")


def pendulum_from_geometry(rod_mass: float, rod_length: float, bob_mass: float,
                           bob_shape: str = "sphere", bob_size: float = 0.0,
                           bob_center: float | None = None) -> tuple[float, float, float]:
    """Çubuk + uç kütleden (küre/küp) eşdeğer (m, l, I) hesaplar.

    rod_length: pivottan çubuk ucuna [m]; bob_center: pivottan uç kütle merkezine
    (verilmezse çubuğun ucu). Mekanizma ekibinin 'küre mi küp mü' kararını
    karşılaştırmak için kullanılabilir (bkz. tests/test_model.py).
    """
    if bob_center is None:
        bob_center = rod_length
    m = rod_mass + bob_mass
    l = (rod_mass * rod_length / 2 + bob_mass * bob_center) / m
    # pivot etrafındaki atalet, sonra ağırlık merkezine taşı
    J_pivot = rod_mass * rod_length ** 2 / 3 + bob_inertia(bob_shape, bob_mass, bob_size) + bob_mass * bob_center ** 2
    I = J_pivot - m * l ** 2
    return m, l, I


def load_params(path: str | Path) -> PendulumParams:
    with open(path, encoding="utf-8") as f:
        return PendulumParams.from_dict(json.load(f))


def save_params(p: PendulumParams, path: str | Path) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(p.to_dict(), f, indent=2, ensure_ascii=False)
