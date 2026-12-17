"""Gerçek düzenek ESP32 firmware'i (SwingUp_LQR_Final_log.ino) için CSV / tek-tuş protokol adaptörü.

Referans kaynak: mekatronik ekibinin `interface_model.json` ve `cr_compare_log.m` dosyaları.
* Telemetri (50 Hz): ``t_s,x_m,v_m_s,e_rad,om_rad_s,V,mode`` (mode: 0 = swing/wait/idle, 1 = LQR)
* Yorum / durum satırları: ``#`` ile başlayan veya sayısal olmayan metin satırları (olay günlüğüne düşer)
* Komutlar (tek karakter + ``\\n``): ``b, s, x, h, p, t, +, -, u, j, [, ], c, z``
* θ kuralı: ``θ = 0`` dik, ``θ > 0`` sola yatık (bizim arayüzle birebir aynı).
"""

from __future__ import annotations

import math

from . import protocol as P

PROTOCOL_JSON = "json"
PROTOCOL_RIG_CSV = "rig_csv"

RIG_COLUMNS = ("t_s", "x_m", "v_m_s", "e_rad", "om_rad_s", "V", "mode")
RIG_TELEMETRY_DT_S = 0.02   # 50 Hz log akışı

RIG_COMMANDS: dict[str, str] = {
    "b": "hand-lift balance",
    "s": "swing-up + LQR",
    "x": "STOP / EMERGENCY STOP",
    "h": "full calibration (homing)",
    "p": "status printout",
    "t": "toggle telemetry",
    "+": "swing vAmp +0.05",
    "-": "swing vAmp -0.05",
    "u": "energyRatio +0.04",
    "j": "energyRatio -0.04",
    "[": "trim -0.1°",
    "]": "trim +0.1°",
    "c": "hanging zero (calib)",
    "z": "set x = 0 here",
}


def is_garbage_line(raw: bytes | str) -> bool:
    """Yanlış baud hızı veya hat bozulmasından gelen yazdırılamaz / çöp satırları tespit eder."""
    if isinstance(raw, (bytes, bytearray)):
        text = raw.decode("utf-8", errors="replace").strip()
    else:
        text = str(raw).strip()
    if not text:
        return False
    bad = sum(
        1 for ch in text
        if ch == "\ufffd" or (ord(ch) < 32 and ch not in "\t\r\n") or (0x7F <= ord(ch) < 0xA0)
    )
    return bad >= 3 or (bad / len(text)) > 0.20


def parse_rig_csv_row(
    text: str, *, strict_mode: bool = True
) -> tuple[float, float, float, float, float, float, float] | None:
    """7 sütunlu `t_s,x_m,v_m_s,e_rad,om_rad_s,V,mode` satırını çözer; uymuyorsa None döner.

    strict_mode=True iken `mode` sütunu yalnızca 0 veya 1 kabul edilir (sayısal mod kodlu ilgisiz
    7 sütunlu CSV dosyalarının yanlışlıkla gerçek düzenek kaydı sayılmasını önler).
    """
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != 7:
        return None
    try:
        vals = tuple(float(p) for p in parts)
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    if strict_mode and not (abs(vals[6]) < 1e-9 or abs(vals[6] - 1.0) < 1e-9):
        return None
    return vals  # type: ignore[return-value]


def looks_like_rig_line(raw: bytes | str) -> bool:
    """Satır `SwingUp_LQR_Final_log.ino` çıktısına (7 sütunlu CSV, başlık veya '#' yorumu) benziyor mu?"""
    if is_garbage_line(raw):
        return False
    text = raw.decode("utf-8", errors="replace").strip() if isinstance(raw, (bytes, bytearray)) else str(raw).strip()
    if not text:
        return False
    if text.startswith("#"):
        return True
    cols = [c.strip() for c in text.split(",")]
    if tuple(cols) == RIG_COLUMNS:
        return True
    return parse_rig_csv_row(text, strict_mode=True) is not None


class RigCsvParser:
    """`SwingUp_LQR_Final_log.ino` seri akışını standart `Telemetry` ve `Event` nesnelerine çevirir."""

    def __init__(self) -> None:
        self._seq = 0
        self._zero_mode = "IDLE"      # bağlanınca ve x/c sonrası IDLE; s→SWING_UP, b→WAIT, h→HOMING
        self._last_t: float | None = None

    def note_command(self, ch: str) -> None:
        if ch == "b":
            self._zero_mode = "WAIT"
        elif ch == "s":
            self._zero_mode = "SWING_UP"
        elif ch == "h":
            self._zero_mode = "HOMING"
        elif ch in ("x", "c"):
            self._zero_mode = "IDLE"

    def parse_line_events(self, raw: bytes | str) -> tuple[list[P.Telemetry | P.Event], bool]:
        """Satırı ayrıştırır → ``(mesajlar, hatali_satir_mi)``.

        * Kart resetini (`t` 0.5 s'den fazla geri sardığında) sentetik ``boot`` olayı ile bildirir.
        * 50 Hz akıştaki zaman boşluklarını (`Δt > 1.5 × 20 ms`) sıra numarası atlaması olarak yansıtır.
        * Yazdırılamaz/yanlış baud çöp satırlarını ``hatali_satir_mi=True`` olarak işaretler.
        """
        if is_garbage_line(raw):
            return [], True
        text = raw.decode("utf-8", errors="replace").strip() if isinstance(raw, (bytes, bytearray)) else str(raw).strip()
        if not text:
            return [], False
        if text.startswith("#"):
            body = text[1:].strip()
            return ([P.Event("rig_msg", {"msg": body})] if body else []), False
        cols = [c.strip() for c in text.split(",")]
        if tuple(cols) == RIG_COLUMNS:
            return [], False
        vals = parse_rig_csv_row(text, strict_mode=True)
        if vals is not None:
            t_s, x_m, v_m_s, e_rad, om_rad_s, volt, mode_num = vals
            out: list[P.Telemetry | P.Event] = []
            if self._last_t is not None and t_s < self._last_t - 0.5:
                # Kart resetlendi ya da yeni koşu başladı (t sıfırlandı)
                out.append(P.Event("boot", {"fw": "SwingUp_LQR_Final", "reason": "time_reset"}))
                self._seq = 0
                self._last_t = None
            elif self._last_t is not None and t_s > self._last_t + 1.5 * RIG_TELEMETRY_DT_S:
                # 50 Hz akışta paket atlaması: TelemetryReader.dropped doğru saysın
                missed = max(1, int(round((t_s - self._last_t) / RIG_TELEMETRY_DT_S)) - 1)
                self._seq += missed
            self._last_t = t_s
            if mode_num >= 0.5:
                mode = "BALANCE"
            else:
                # Komut gönderilmeden bağlanıldıysa ve motor belirgin sürülüyorsa (|V| >= 0.15 V) hareket uyarısı ver
                if self._zero_mode == "IDLE" and abs(volt) >= 0.15:
                    mode = "SWING_UP"
                else:
                    mode = self._zero_mode
            n = self._seq
            self._seq += 1
            out.append(P.Telemetry(n=n, t=t_s, x=x_m, dx=v_m_s, th=e_rad, dth=om_rad_s, u=volt, mode=mode))
            return out, False
        # Seri monitör bilgi/durum satırları (ör. 'p' veya 'h' çıktısı): hata sayacı artırmadan günlüğe aktar
        return [P.Event("rig_msg", {"msg": text})], False

    def parse_line(self, raw: bytes | str) -> P.Telemetry | P.Event | None:
        """Tek-mesaj uyumluluk sarmalayıcısı (varsa son telemetri/olayı döner)."""
        msgs, _ = self.parse_line_events(raw)
        return msgs[-1] if msgs else None


def encode_rig_command(cmd: str, **fields) -> tuple[bytes | None, str | None, str | None]:
    """Arayüz komutunu `SwingUp_LQR_Final` tek-karakter komutuna çevirir.

    Dönüş: ``(encoded_bytes | None, rig_char | None, reject_reason | None)``.
    ``hb`` sessizce yoksayılır (üçlü ``(None, None, None)``).
    """
    if cmd == "hb":
        return None, None, None
    if cmd == "rig_cmd":
        ch = str(fields.get("ch", ""))
        if ch not in RIG_COMMANDS:
            return None, None, f"unknown Real Rig command: {ch!r}"
        return f"{ch}\n".encode("ascii"), ch, None
    if cmd == "home":
        return b"h\n", "h", None
    if cmd == "start":
        # Güvenli varsayılan: swingup alanı verilmemişse agresif 's' yerine elle-kaldır 'b' seçilir
        ch = "s" if fields.get("swingup", False) else "b"
        return f"{ch}\n".encode("ascii"), ch, None
    if cmd in ("stop", "estop"):
        return b"x\n", "x", None
    if cmd == "calib":
        return b"c\n", "c", None
    if cmd == "ping":
        return b"p\n", "p", None
    if cmd in ("set_gain", "set_param", "friction", "step"):
        return (
            None,
            None,
            "Real Rig (SwingUp_LQR_Final) single-key protocol does not support this command "
            "(gains are fixed on-board; use vAmp / E_ratio / Trim buttons for tuning).",
        )
    return None, None, f"Unsupported command in Real Rig protocol: {cmd}"
