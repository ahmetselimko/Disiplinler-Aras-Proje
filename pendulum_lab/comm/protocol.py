"""ESP32 ↔ PC haberleşme protokolü (satır tabanlı JSON). Tam tanım: docs/protokol.md

ESP32 → PC
  telemetri : {"n":123,"t":1.2500,"x":0.1200,"dx":0.0,"th":0.0500,"dth":0.0,"u":1.30,"mode":"BALANCE"}
              (PDF'teki ilk taslak {"t","theta","x"} de kabul edilir; eksik alanlar 0 sayılır)
  olay      : {"evt":"limit","side":"L"}  {"evt":"homed"}  {"evt":"fault","reason":"rail"}  {"evt":"boot"}
              END_SENSORS 2: {"evt":"limit","side":"L","stage":"opt"|"hard"}  {"evt":"sensor_mismatch","side":"L"}
  yanıt     : {"ack":"set_gain","ok":true}  /  {"ack":"start","ok":false,"msg":"önce home"}
PC → ESP32
  {"cmd":"set_gain","K":[k1,k2,k3,k4]}   {"cmd":"start"}  {"cmd":"stop"}  {"cmd":"estop"}
  {"cmd":"home"}  {"cmd":"ping"}  {"cmd":"calib"}  {"cmd":"set_param","catch_deg":15,...}
  {"cmd":"hb"}  bağlantı bekçisi: PC bağlıyken HB_PERIOD_S'de bir gönderir, yanıt gelmez. Cihaz hareketli bir
                moddayken LINK_TIMEOUT_S boyunca HİÇ satır almazsa FAULT "link" (USB koptu / arayüz çöktü)
  {"cmd":"friction"} → {"evt":"friction","ok":true,"v_pos":..,"v_neg":..,"v_c":..,"slope":..}
  {"cmd":"step","V":3.0,"dur":0.5} → {"evt":"step","ok":true,"V":3.0,"dur":0.5}  (açık çevrim basamak, sistem tanılama)
  yalnız simülasyon: {"cmd":"kick","F":2.0,"dur":0.1,"at":"pole"|"cart"} (veya eski biçim {"cmd":"kick","dth":1.0})  {"cmd":"pause","on":1}  {"cmd":"reset","th0_deg":180}

SET_PARAM_LIMITS bu protokolün TEK kaynağıdır; firmware'deki PARAM_LIMITS tablosu ve docs/protokol.md
bununla aynı olmalıdır (tests/test_comm.py::test_firmware_param_limits_match_python bunu denetler).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

TELEMETRY_KEYS = ("n", "t", "x", "dx", "th", "dth", "u", "mode")
COMMANDS = ("ping", "hb", "start", "stop", "estop", "home", "calib", "set_gain", "set_param", "friction",
            "step", "kick", "pause", "reset")
# bağlantı bekçisi: PC "hb"yi bu aralıkla gönderir; cihaz hareketli modda (HOMING, SWING_UP, WAIT, BALANCE,
# FRICTION, STEP) bu süre boyunca hiç komut satırı almazsa motoru keser (FAULT "link"). Firmware'deki
# LINK_TIMEOUT_MS ile aynı olmalı (test denetler).
# θ işaret kuralı (#50): θ > 0 sarkaç sola yatık. Firmware ve sanal ESP32 boot olayında ve ping yanıtında
# "theta": THETA_CONVENTION bildirir; bildirmeyen (eski, θ sağa +) cihaza arayüz K göndermez.
THETA_CONVENTION = "sol"
HB_PERIOD_S = 0.25
LINK_TIMEOUT_S = 1.0

# Arayüzde olay günlüğüne eklenen kısa açıklamalar (docs/protokol.md §3.2 ile aynı anlam)
FAULT_REASON_TEXT = {
    "limit": "uç sensörüne gelindi (END_SENSORS 2'de iç kademe optik)",
    "hard_limit": "dış kademe mikro switch'e çarpıldı: optik kaçırılmış ya da arızalı olabilir; arabayı elle "
                  "uçtan uzaklaştırıp sensörleri kontrol edin",
    "rail": "yazılımsal ray sınırı",
    "homing_overrun": "homing sırasında mikro switch'e gelindi: optik (homing referansı) görmedi; kablo ve "
                      "hizayı kontrol edin",
    "homing_wrong_side": "homing yanlış uca gitti: motor ya da enkoder yönü ters",
    "homing_runaway": "homing'de araba hızlanarak kaçtı: motor ya da enkoder yönü ters",
    "homing_switch": "homing referans sensörü hep etkin okunuyor (kopuk kablo / takılı sensör)",
    "homing_timeout": "homing süre sınırını aştı",
    "homing_travel": "homing'de beklenenden uzun yol gidildi",
}
EVENT_TEXT = {
    "sensor_mismatch": "UYARI: mikro switch basıldı ama aynı taraftaki optik görmüyor: optik arızalı ya da "
                       "kaymış olabilir; denemeden önce kontrol edin",
    "step": "basamak testi sonucu (ok=True ise kayıt tools/sistem_tanilama.py araba ile çözümlenir)",
}
# yalnız sanal ESP32'de geçerli komutlar (firmware'de yok): dürt, fiziği dondur/sürdür, başlangıç durumuna dön
SIM_ONLY_COMMANDS = ("kick", "pause", "reset")
# sanal ESP32'de dürtme: yatay kuvvet F [N], dur [s] boyunca; at = "pole" (sarkacın ağırlık merkezine,
# varsayılan) veya "cart" (arabaya, Matlab'daki "Apply push" gibi)
KICK_F_LIMITS = (-20.0, 20.0)
KICK_DUR_LIMITS = (0.001, 2.0)
KICK_TARGETS = ("pole", "cart")
# set_param ile değiştirilebilecek parametreler ve kabul edilen aralıklar
SET_PARAM_LIMITS = {
    "catch_deg": (1.0, 45.0),
    "release_deg": (2.0, 90.0),
    "catch_dth": (0.5, 50.0),    # LQR'a girişte |θ̇| sınırı [rad/s]
    "catch_x": (0.01, 1.0),      # LQR'a girişte |x| sınırı [m]
    "catch_dx": (0.01, 5.0),     # LQR'a girişte |ẋ| sınırı [m/s]
    "swingup": (0, 1),
    "k_E": (0.0, 1e4),
    "a_max": (0.0, 50.0),
    "k_x": (0.0, 1e3),
    "k_v": (0.0, 1e3),
    "E_ratio": (0.5, 1.5),       # swing-up hedef enerji oranı (1 = dik konum enerjisi)
    "x_ref": (-0.3, 0.3),        # ray yarı boyu − 0.1 m (yer tutucu ray ±0.4 m)
    "u_max": (0.0, 48.0),        # cihaz ayrıca kendi besleme gerilimiyle sınırlar
    "telemetry_hz": (1, 500),
    "gyro_mix": (0.0, 1.0),      # MPU6050 karışımı γ: θ̇ = γ·ω_gyro + (1 − γ)·θ̇_türev (türev bölgesinde; #50 Aşama 5)
    "fc_volt": (0.0, 6.0),       # sürtünme telafisi, gerilim olarak [V] (sürtünme ölçümünün sonucu)
    "lqi_ulim": (0.0, 24.0),     # LQI integral katkısı sınırı |Ki·z| [V] (yalnız "lqi":1 bildiren cihaz)
}
# set_gain'in isteğe bağlı integral kazancı Ki (LQI). Yoksa 0 = saf LQR. Sınır firmware'de de aynı.
KI_LIMIT = 1e4


def validate_params(fields: dict) -> None:
    """set_param alanlarını doğrular (hepsi geçerli değilse hiçbiri uygulanmamalı)."""
    for key, val in fields.items():
        if key not in SET_PARAM_LIMITS:
            raise ProtocolError(f"bilinmeyen parametre: {key}")
        try:
            v = float(val)
        except (TypeError, ValueError):
            raise ProtocolError(f"{key} sayı olmalı") from None
        lo, hi = SET_PARAM_LIMITS[key]
        if not (lo <= v <= hi):
            raise ProtocolError(f"{key}={val} aralık dışı [{lo}, {hi}]")
    if "catch_deg" in fields and "release_deg" in fields and float(fields["catch_deg"]) >= float(fields["release_deg"]):
        raise ProtocolError("catch_deg < release_deg olmalı")


class ProtocolError(ValueError):
    pass


@dataclass(slots=True)
class Telemetry:
    n: int
    t: float
    x: float
    dx: float
    th: float
    dth: float
    u: float
    mode: str
    gy: float | None = None      # MPU6050 açısal hızı [rad/s], bias çıkarılmış, θ ile aynı işaret (yalnız USE_MPU6050)


@dataclass(slots=True)
class Event:
    name: str
    data: dict = field(default_factory=dict)


@dataclass(slots=True)
class Ack:
    cmd: str
    ok: bool = True
    msg: str = ""
    data: dict = field(default_factory=dict)   # ek alanlar, ör. ping yanıtında {"Ts": 0.002}


def parse_line(line: bytes | str) -> Telemetry | Event | Ack:
    """ESP32'den gelen bir satırı çözer. Bozuk satırda ProtocolError fırlatır."""
    try:
        d = json.loads(line)
    except (ValueError, UnicodeDecodeError) as e:
        raise ProtocolError(f"JSON değil: {line!r}") from e
    if not isinstance(d, dict):
        raise ProtocolError(f"nesne bekleniyordu: {line!r}")
    if "t" in d:
        try:
            return Telemetry(
                int(d.get("n", -1)), float(d["t"]), float(d.get("x", 0.0)), float(d.get("dx", 0.0)),
                float(d["th"] if "th" in d else d.get("theta", 0.0)), float(d.get("dth", 0.0)),
                float(d.get("u", 0.0)), str(d.get("mode", "")),
                float(d["gy"]) if d.get("gy") is not None else None)
        except (TypeError, ValueError) as e:
            raise ProtocolError(f"telemetri alanı sayı değil: {line!r}") from e
    if "evt" in d:
        return Event(str(d.pop("evt")), d)
    if "ack" in d:
        cmd, ok, msg = str(d.pop("ack")), bool(d.pop("ok", True)), str(d.pop("msg", ""))
        return Ack(cmd, ok, msg, d)
    raise ProtocolError(f"tanınmayan mesaj: {line!r}")


def _dump(obj: dict) -> bytes:
    return (json.dumps(obj, separators=(",", ":"), ensure_ascii=False) + "\n").encode("utf-8")


def encode_command(cmd: str, **fields) -> bytes:
    """PC → ESP32 komutu. Geçersiz komut/parametreyi göndermeden önce yakalar."""
    if cmd not in COMMANDS:
        raise ProtocolError(f"bilinmeyen komut: {cmd}")
    if cmd == "set_gain":
        K = [float(k) for k in fields.get("K", [])]
        if len(K) != 4 or not all(math.isfinite(k) for k in K):
            raise ProtocolError("K 4 elemanlı ve sonlu olmalı")
        Ki = fields.get("Ki")
        if Ki is None:
            fields = {"K": K}           # Ki'siz mesaj eskisiyle birebir aynı (LQI'siz cihazlar da anlar)
        else:
            Ki = float(Ki)
            if not (math.isfinite(Ki) and abs(Ki) <= KI_LIMIT):
                raise ProtocolError(f"Ki sonlu ve |Ki| ≤ {KI_LIMIT:g} olmalı")
            fields = {"K": K, "Ki": Ki}
    elif cmd == "set_param":
        validate_params(fields)
    return _dump({"cmd": cmd, **fields})


def encode_telemetry(n: int, t: float, x: float, dx: float, th: float, dth: float, u: float, mode: str,
                     gy: float | None = None) -> bytes:
    """Cihaz tarafı (sanal ESP32) için hızlı biçimlendirme; firmware'deki snprintf ile aynı biçim.
    gy verilirse (MPU6050) satırın sonuna "gy" alanı eklenir."""
    g = f',"gy":{gy:.4f}' if gy is not None else ""
    return (f'{{"n":{n},"t":{t:.4f},"x":{x:.5f},"dx":{dx:.4f},"th":{th:.5f},'
            f'"dth":{dth:.4f},"u":{u:.3f},"mode":"{mode}"{g}}}\n').encode()


def encode_event(name: str, **data) -> bytes:
    return _dump({"evt": name, **data})


def encode_ack(cmd: str, ok: bool = True, msg: str = "", **data) -> bytes:
    d = {"ack": cmd, "ok": ok}
    if msg:
        d["msg"] = msg
    d.update(data)
    return _dump(d)


def parse_command(line: bytes | str) -> tuple[str, dict]:
    """Cihaz tarafı: PC'den gelen komutu çözer."""
    try:
        d = json.loads(line)
        cmd = d.pop("cmd")
    except (ValueError, KeyError, AttributeError, TypeError) as e:
        raise ProtocolError(f"komut çözülemedi: {line!r}") from e
    if cmd not in COMMANDS:
        raise ProtocolError(f"bilinmeyen komut: {cmd}")
    return cmd, d
