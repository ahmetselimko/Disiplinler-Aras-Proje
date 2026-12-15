"""Mod yöneticisi: swing-up ↔ LQR geçişi ve güvenlik.

Toplantı kararı: LQR, sinθ≈θ varsayımı geçerli olduğu bölgede (|θ| < ~10–15°) açık; dışarıda
enerji bazlı swing-up çalışır. Geçiş yazılımsaldır ve histerezislidir (eşikte titreme olmasın):
    SWING_UP → BALANCE :  |θ| < catch_deg  ve |θ̇| < catch_dth  ve |x| < catch_x  ve |ẋ| < catch_dx
    BALANCE  → SWING_UP:  |θ| > release_deg
    WAIT/SWING_UP/BALANCE → FAULT : |x| > rail_half − soft_margin (motor gücü kesilir). Firmware ve sanal
        ESP32 bunu FRICTION/STEP'te de, limit switch'i HOMING/FRICTION/STEP'te de denetler (bu sınıfın dışında).
    FAULT'tan STOP (→ IDLE) ya da HOME (→ HOMING) ile çıkılır; BAŞLAT yalnız IDLE'dan kabul edilir.
    Cihaz BAŞLAT'ı araba ray ucuna yakınsa veya hâlâ hareket ediyorsa da reddeder (start_block_reason).

ESP32 firmware'indeki mantık (firmware/esp32_pendulum) bu sınıfla BİREBİR aynı tutulmalıdır.
"""

from __future__ import annotations

import math
from enum import Enum

import numpy as np

from ..model.dynamics import accel_to_input, wrap_angle
from ..model.params import PendulumParams
from .swingup import EnergySwingUp

START_X_MARGIN = 0.10     # BAŞLAT için rayın ucuna en az bu kadar uzak olmalı [m]
START_MAX_SPEED = 0.2     # BAŞLAT için araba hızı bundan düşük olmalı [m/s]
# Geçiş (SWING_UP → BALANCE) varsayılanları. catch_x / catch_dx, ray ±0.4 m iken geçişi kısıtlamaz
# (yazılımsal ray sınırı ve aracın en yüksek hızı zaten daha dar); ray daha uzunsa catch_x de artırılmalı.
# Yakalama / bırakma açıları [°]: arayüzün, gains.h dışa aktarımının ve rapor araçlarının ortak varsayılanı
# (değişince hepsi birlikte değişsin). Mekatronik raporu 10°/25° kullanıyor; ortak karar #11 / #50 Aşama 3.
CATCH_DEG = 15.0
RELEASE_DEG = 30.0
CATCH_DTH = 5.0           # LQR'a girişte açısal hız sınırı [rad/s]
CATCH_X = 0.40            # LQR'a girişte araba konum sınırı |x| [m]
CATCH_DX = 2.0            # LQR'a girişte araba hız sınırı |ẋ| [m/s]
# LQI (isteğe bağlı, Ki = 0 iken kapalı): integral katkısının sınırı |Ki·z| [V]. Coulomb sürtünmesini yenen
# gerilimin (~1.3 V, config/params.json) iki katından fazla; u_max'ın dörtte biri.
LQI_ULIM = 3.0


class Mode(str, Enum):
    IDLE = "IDLE"          # motor kapalı
    HOMING = "HOMING"      # limit switch'e gidip sıfır noktası bulunuyor (firmware/sanal cihaz)
    WAIT = "WAIT"          # swing-up kapalı; sarkacın elle dik konuma getirilmesi bekleniyor
    SWING_UP = "SWING_UP"
    BALANCE = "BALANCE"    # LQR
    FAULT = "FAULT"        # ray sınırı / acil durum — motor kapalı
    FRICTION = "FRICTION"  # sürtünme ölçümü (control/friction.py; firmware/sanal cihaz)
    STEP = "STEP"          # açık çevrim gerilim basamağı testi (control/step_test.py; sistem tanılama)


MODE_CODES = {m: i for i, m in enumerate(Mode)}
CODE_MODES = {i: m for m, i in MODE_CODES.items()}


class Supervisor:
    def __init__(self, p: PendulumParams, K, swingup: EnergySwingUp | None = None,
                 catch_deg: float = CATCH_DEG, release_deg: float = RELEASE_DEG, catch_dth: float = CATCH_DTH,
                 soft_margin: float = 0.03, swingup_enabled: bool = True,
                 catch_x: float = CATCH_X, catch_dx: float = CATCH_DX, Ki: float = 0.0,
                 lqi_ulim: float = LQI_ULIM, Ts: float = 0.002):
        self.p = p
        self.K = np.asarray(K, dtype=float).reshape(-1)
        self.swingup = swingup or EnergySwingUp()
        self.catch = math.radians(catch_deg)
        self.release = math.radians(release_deg)
        self.catch_dth = catch_dth
        self.catch_x = catch_x
        self.catch_dx = catch_dx
        self.soft_margin = soft_margin
        self.swingup_enabled = swingup_enabled
        self.x_ref = 0.0
        self.mode = Mode.IDLE
        # LQI: u = −(K·e + Ki·z), z = Σ Ts·(x − x_ref). Ki = 0 → saf LQR (eski davranış, birebir).
        self.Ki = float(Ki)
        self.lqi_ulim = float(lqi_ulim)
        self.Ts = float(Ts)
        self.z = 0.0

    # --- komutlar ---
    def start(self) -> tuple[bool, str]:
        """Yalnız IDLE'dan başlar. (kabul edildi mi, sebep) döndürür."""
        if self.mode == Mode.FAULT:
            return False, "hata modunda: önce stop"
        if self.mode != Mode.IDLE:
            return False, f"{self.mode.value} modunda başlatılamaz"
        self.mode = Mode.SWING_UP if self.swingup_enabled else Mode.WAIT
        return True, ""

    def start_block_reason(self, x: float, dx: float) -> str:
        """Ölçülen araba durumu BAŞLAT'a uygun değilse sebebi, uygunsa boş metin döndürür."""
        if abs(x) > self.p.rail_half - START_X_MARGIN:
            return "araba ray ucuna çok yakın: KALİBRE ET ile ortaya alın"
        if abs(dx) > START_MAX_SPEED:
            return "araba hâlâ hareket ediyor: durmasını bekleyin"
        return ""

    def stop(self):
        self.mode = Mode.IDLE

    def set_gain(self, K, Ki: float = 0.0):
        """Ki verilmezse 0 (LQR). Ki değişirse integratör sıfırlanır (eski z yeni Ki ile sıçrama yapmasın)."""
        K = np.asarray(K, dtype=float).reshape(-1)
        Ki = float(Ki)
        if K.size != 4 or not np.all(np.isfinite(K)) or not math.isfinite(Ki):
            raise ValueError("K 4 elemanlı ve sonlu olmalı")
        self.K = K
        if Ki != self.Ki:
            self.z = 0.0
        self.Ki = Ki

    # --- döngü ---
    def can_catch(self, s) -> bool:
        """SWING_UP/WAIT → BALANCE geçiş şartı: açı, açısal hız, araba konumu ve hızı sınırlar içinde."""
        return (abs(wrap_angle(s[2])) < self.catch and abs(s[3]) < self.catch_dth
                and abs(s[0]) < self.catch_x and abs(s[1]) < self.catch_dx)

    def lqr_input(self, s) -> float:
        e0 = s[0] - self.x_ref
        e2 = wrap_angle(s[2])
        k = self.K
        return -(k[0] * e0 + k[1] * s[1] + k[2] * e2 + k[3] * s[3])

    def lqi_input(self, s, u_lqr: float) -> float:
        """Integral katkısını ekler ve z'yi bir adım ilerletir (firmware ile aynı sıra ve kurallar).

        Anti-windup: (1) u doyumdayken integral doyumu derinleştirecekse z donar (koşullu integral);
        (2) |Ki·z| ≤ lqi_ulim; (3) z, BALANCE'a her girişte ve Ki değişince sıfırlanır (update / set_gain).
        """
        u = u_lqr - self.Ki * self.z
        dz = self.Ts * (s[0] - self.x_ref)
        if not (abs(u) >= self.p.u_max and -self.Ki * dz * u > 0):
            zmax = self.lqi_ulim / abs(self.Ki)
            self.z = max(-zmax, min(zmax, self.z + dz))
        return u

    def update(self, s) -> tuple[float, Mode]:
        """Bir kontrol adımı. s = [x, dx, th, dth] (ölçülen/kestirilen). (u, mod) döndürür."""
        p = self.p
        if self.mode in (Mode.IDLE, Mode.HOMING, Mode.FAULT, Mode.FRICTION, Mode.STEP):
            return 0.0, self.mode
        if abs(s[0]) > p.rail_half - self.soft_margin:
            self.mode = Mode.FAULT
            return 0.0, self.mode

        th = abs(wrap_angle(s[2]))
        prev = self.mode
        if self.mode == Mode.BALANCE and th > self.release:
            self.mode = Mode.SWING_UP if self.swingup_enabled else Mode.WAIT
        elif self.mode in (Mode.SWING_UP, Mode.WAIT) and self.can_catch(s):
            self.mode = Mode.BALANCE
        elif self.mode in (Mode.SWING_UP, Mode.WAIT):
            # "Swing-up açık" deneme sırasında değişirse hemen uygulanır (kapatılınca pompalama durur)
            self.mode = Mode.SWING_UP if self.swingup_enabled else Mode.WAIT

        if self.mode == Mode.BALANCE:
            u = self.lqr_input(s)
            if self.Ki != 0.0:
                if prev != Mode.BALANCE:
                    self.z = 0.0          # SWING_UP/WAIT → BALANCE: önceki denemeden birikim taşınmasın
                u = self.lqi_input(s, u)
        elif self.mode == Mode.SWING_UP:
            u = accel_to_input(p, s, self.swingup.accel(p, s))
        else:
            u = 0.0
        return max(-p.u_max, min(p.u_max, u)), self.mode
