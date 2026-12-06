"""Açık çevrim gerilim basamağı testi (cihazdaki "step" komutu; firmware: StepTest). Sistem tanılama içindir.

Araba dururken motora sabit +V gerilimi `dur` saniye (ya da ST_TRAVEL yolu dolana kadar) uygulanır, sonra 0 V
(sürücü AÇIK: motor kısa devre, zıt EMK frenler) ile araba durana kadar beklenir, aynısı −V ile tekrarlanır.
Kayıttaki `u` uygulanan gerilimdir; hız ve konum yanıtından analysis/sysid.py::fit_cart_steps
α (N/V), b_t (N·s/m) ve Coulomb sürtünmesini kestirir. α ile F_c'yi ayırmak için en az iki farklı V gerekir.

Korumalar FRICTION ile aynı: yazılımsal ray sınırı, uç sensörleri, bağlantı bekçisi ve estop cihazda (bu sınıfın
dışında) denetlenir; sarkaç aşağıdan ST_SWING_MAX'tan fazla saparsa test iptal edilir.
"""

from __future__ import annotations

import math

from ..model.dynamics import wrap_angle

ST_V_MIN = 0.5           # basamak gerilimi aralığı [V] (ayrıca cihazın u_max'ı)
ST_V_MAX = 6.0
ST_DUR_MIN = 0.05        # basamak süresi aralığı [s]
ST_DUR_MAX = 1.0
ST_TRAVEL = 0.12         # yön başına yol sınırı [m]: aşılınca gerilim kesilir (frenleme birkaç mm daha gider)
ST_X_MARGIN = 0.08       # başlarken ray ucuna en az ST_TRAVEL + bu kadar uzaklık [m]
ST_SETTLE = 0.3          # yön değiştirmeden / bitirmeden önce araba bu kadar süre ST_STILL_DIST'ten az hareket etmeli [s]
ST_STILL_DIST = 0.002    # [m]
ST_SETTLE_TIMEOUT = 3.0  # [s]
ST_SWING_MAX = 0.6       # sarkaç aşağıdan bu kadar [rad] saparsa iptal
ST_STILL_DTH = 0.3       # başlarken sarkacın açısal hızı bundan küçük olmalı [rad/s]
ST_STILL_DX = 0.01       # başlarken araba hızı bundan küçük olmalı [m/s]

ERR_SWING = "sarkaç sallandı"
ERR_SETTLE = "araba durmadı"


def check_args(V: float, dur: float, u_max: float) -> str:
    """Komut alanları geçerli mi? Uygunsa boş metin, değilse sebep (firmware ile aynı metinler)."""
    if not (math.isfinite(V) and ST_V_MIN <= V <= ST_V_MAX):
        return f"V aralık dışı [{ST_V_MIN}, {ST_V_MAX}] V"
    if V > u_max:
        return "V, u_max'ı aşamaz"
    if not (math.isfinite(dur) and ST_DUR_MIN <= dur <= ST_DUR_MAX):
        return f"dur aralık dışı [{ST_DUR_MIN}, {ST_DUR_MAX}] s"
    return ""


def start_block_reason(p, x: float, dx: float, th: float, dth: float) -> str:
    """Test başlayabilir mi? Uygunsa boş metin, değilse sebep (firmware ile aynı metinler)."""
    if p.input_mode != "voltage":
        return "basamak testi yalnız DC motorda (voltage)"
    if abs(x) > p.rail_half - ST_TRAVEL - ST_X_MARGIN:
        return "araba ortada değil: önce KALİBRE ET"
    if abs(dx) > ST_STILL_DX:
        return "araba hareket ediyor: durmasını bekleyin"
    if abs(math.pi - abs(wrap_angle(th))) > ST_SWING_MAX or abs(dth) > ST_STILL_DTH:
        return "sarkaç aşağıda ve hareketsiz olmalı"
    return ""


class StepTest:
    """Testin adım adım yürütülmesi. step() her kontrol periyodunda çağrılır; (u [V], sonuç) döndürür.
    Sonuç test sürerken None, bitince {"ok": True, "V", "dur"} veya {"ok": False, "reason"}."""

    def __init__(self, x0: float, V: float, dur: float):
        self.V, self.dur = V, dur
        self.direction = 1
        self._begin(x0)

    def _begin(self, x: float):
        self.phase, self.t, self.x0 = "drive", 0.0, x

    def _window(self, x: float):
        self.w_t, self.w_x0 = 0.0, x

    def step(self, x: float, dx: float, th: float, dth: float, dt: float):
        if abs(math.pi - abs(wrap_angle(th))) > ST_SWING_MAX:
            return 0.0, {"ok": False, "reason": ERR_SWING}
        self.t += dt
        if self.phase == "drive":
            if self.t > self.dur + 1e-9 or abs(x - self.x0) > ST_TRAVEL:
                self.phase, self.t = "settle", 0.0
                self._window(x)
                return 0.0, None
            return self.direction * self.V, None
        # settle: 0 V (sürücü açık, zıt EMK frenler); ST_SETTLE boyunca ST_STILL_DIST'ten az hareket
        self.w_t += dt
        if abs(x - self.w_x0) > ST_STILL_DIST:
            self._window(x)
        elif self.w_t >= ST_SETTLE:
            if self.direction < 0:
                return 0.0, {"ok": True, "V": self.V, "dur": self.dur}
            self.direction = -1
            self._begin(x)
            return 0.0, None
        if self.t > ST_SETTLE_TIMEOUT:
            return 0.0, {"ok": False, "reason": ERR_SETTLE}
        return 0.0, None
