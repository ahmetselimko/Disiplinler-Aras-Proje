"""Seri veriyi ayrı bir thread'de okuyan sınıf (PDF'teki "kesinlikle ayrı Thread" uyarısı).

Akış:  Transport.read() → satırlara böl → parse_line → numpy halka tampona toplu yaz
GUI thread'i yalnızca tampondan kopya alır (latest) ve kuyruktaki olay/yanıtları boşaltır;
hiçbir zaman seri portu beklemez. Satır başına maliyet ~5 µs → 1000+ satır/s rahat.
"""

from __future__ import annotations

import queue
import threading
import time
from collections import deque
import math

import numpy as np

from ..control.supervisor import MODE_CODES, Mode
from ..analysis.summary import LiveTrialTracker
from . import protocol as P
from .rig_protocol import (
    PROTOCOL_JSON,
    PROTOCOL_RIG_CSV,
    RigCsvParser,
    encode_rig_command,
    looks_like_rig_line,
)
from .transport import Transport

# "gy": MPU6050 açısal hızı (#50 Aşama 5); telemetride yoksa NaN (CSV'de boş). Eski kayıtlarda sütun yok.
COLUMNS = ("t", "x", "dx", "th", "dth", "u", "mode", "gy")
OLD_COLUMNS = COLUMNS[:7]
_MODE_TO_CODE = {m.value: float(c) for m, c in MODE_CODES.items()}


class RingBuffer:
    """Sabit boyutlu, thread-güvenli satır tamponu (n_satır × n_sütun float64)."""

    def __init__(self, capacity: int, ncols: int):
        self._data = np.zeros((capacity, ncols))
        self._cap = capacity
        self._idx = 0          # bir sonraki yazma yeri
        self._count = 0
        self._lock = threading.Lock()

    def extend(self, rows: np.ndarray) -> None:
        rows = np.atleast_2d(rows)
        n = len(rows)
        if n == 0:
            return
        if n >= self._cap:
            rows, n = rows[-self._cap:], self._cap
        with self._lock:
            end = self._idx + n
            if end <= self._cap:
                self._data[self._idx:end] = rows
            else:
                k = self._cap - self._idx
                self._data[self._idx:] = rows[:k]
                self._data[:n - k] = rows[k:]
            self._idx = end % self._cap
            self._count = min(self._cap, self._count + n)

    def latest(self, n: int | None = None) -> np.ndarray:
        """Son n satır, eskiden yeniye sıralı KOPYA."""
        with self._lock:
            n = self._count if n is None else min(n, self._count)
            start = (self._idx - n) % self._cap
            if start + n <= self._cap:
                return self._data[start:start + n].copy()
            return np.concatenate([self._data[start:], self._data[:self._idx]])

    def clear(self) -> None:
        with self._lock:
            self._idx = self._count = 0

    def __len__(self) -> int:
        return self._count


class TelemetryReader:
    def __init__(self, transport: Transport, capacity: int = 120_000, u_max: float = 12.0,
                 heartbeat_s: float | None = None, protocol_mode: str = PROTOCOL_JSON,
                 defer_heartbeat: bool = False):
        self.transport = transport
        if protocol_mode not in (PROTOCOL_JSON, PROTOCOL_RIG_CSV):
            raise ValueError(f"bilinmeyen protocol_mode: {protocol_mode!r}")
        self.protocol_mode = protocol_mode
        self._rig_parser = RigCsvParser() if protocol_mode == PROTOCOL_RIG_CSV else None
        # bağlantı bekçisi: yalnız JSON protokolünde; Gerçek Rig (SwingUp_LQR_Final) tek-tuş okuduğu için
        # JSON hb asla gönderilmez. defer_heartbeat=True iken gerçek seri portta karşı tarafın JSON konuştuğu
        # doğrulanana kadar hb gönderilmez (tek-tuş firmware'de 'h'/'b'/'c' tetiklenmesini önler).
        self.heartbeat_s = None if protocol_mode == PROTOCOL_RIG_CSV else heartbeat_s
        self._json_confirmed = (protocol_mode != PROTOCOL_JSON) or (not defer_heartbeat)
        self.protocol_mismatch_detected = False
        self.last_rx_monotonic = 0.0
        self._rig_msg_win_t0 = 0.0
        self._rig_msg_win_count = 0
        self._rig_msg_suppressed = 0
        self._hb_last = 0.0
        self.trials = LiveTrialTracker(u_max=u_max)
        self._command_lock = threading.Lock()
        self._pending_commands = deque(maxlen=512)
        # Replace atomically so GUI metadata reads a stable accepted-settings snapshot.
        self.applied_settings = {}
        self.buffer = RingBuffer(capacity, len(COLUMNS))
        self.messages: "queue.Queue[P.Event | P.Ack]" = queue.Queue()
        self.sinks: list = []              # rows(list[tuple]) alan nesneler, ör. Recorder
        self.last: P.Telemetry | None = None
        self.lines = 0
        self.parse_errors = 0
        self.dropped = 0
        self.error: Exception | None = None
        self._last_n = None
        self.rows_total = 0
        self._rate = 0.0
        self._rate_t0 = time.perf_counter()
        self._rate_n0 = 0
        self._running = False
        self._thread: threading.Thread | None = None

    # ---------------------------------------------------------------- kontrol
    def start(self):
        if not self.transport.is_open:
            self.transport.open()
        self._running = True
        self._thread = threading.Thread(target=self._run, name="TelemetryReader", daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        self.transport.close()
        self.trials.finish()

    @property
    def alive(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def send(self, cmd: str, **fields) -> None:
        """GUI'den komut gönder (yazma thread-güvenli)."""
        if self.protocol_mode == PROTOCOL_RIG_CSV:
            encoded, rig_ch, reject = encode_rig_command(cmd, **fields)
            if encoded is None:
                if reject is not None:
                    self.messages.put(P.Ack(cmd, ok=False, msg=reject))
                return
            with self._command_lock:
                # Önce gerçekten yaz; yazma başarısız olursa mod etiketi ve kayıt kirlenmesin
                self.transport.write(encoded)
                if rig_ch and self._rig_parser is not None:
                    self._rig_parser.note_command(rig_ch)
                for sink in list(self.sinks):
                    if hasattr(sink, "write_event"):
                        try:
                            sink.write_event("command_sent", {"cmd": cmd, "rig_ch": rig_ch, "fields": fields,
                                             "t": self.last.t if self.last is not None else None})
                        except Exception as exc:
                            self._sink_failed(sink, exc)
            return
        if self.protocol_mismatch_detected:
            if cmd != "hb":
                self.messages.put(P.Ack(
                    cmd, ok=False,
                    msg="Protocol mismatch: Real Rig (CSV/#) stream detected on port; JSON command blocked.",
                ))
            return
        encoded = P.encode_command(cmd, **fields)
        if cmd == "hb":                    # bağlantı bekçisi: yanıtı yok, kayda ve bekleyenlere yazılmaz
            with self._command_lock:
                self.transport.write(encoded)
            return
        with self._command_lock:
            # kayda yazma GÖNDERMEDEN önce: yanıt (Ack) okuyucu thread'inde komuttan önce kaydedilemesin
            for sink in list(self.sinks):
                if hasattr(sink, "write_event"):
                    try:
                        sink.write_event("command_sent", {"cmd": cmd, "fields": fields,
                                         "t": self.last.t if self.last is not None else None})
                    except Exception as exc:
                        self._sink_failed(sink, exc)
            self._pending_commands.append((cmd, fields))
            try:
                self.transport.write(encoded)
            except Exception:
                self._pending_commands.pop()          # gönderilemedi: yanıt beklenmez
                raise

    @property
    def rate_hz(self) -> float:
        """Telemetri hızı (okuyucu thread'i yarım saniyede bir günceller)."""
        return self._rate

    def _update_rate(self):
        now = time.perf_counter()
        if now - self._rate_t0 >= 0.5:
            self._rate = (self.rows_total - self._rate_n0) / (now - self._rate_t0)
            self._rate_t0, self._rate_n0 = now, self.rows_total

    # ---------------------------------------------------------------- thread
    def _run(self):
        pending = b""
        try:
            while self._running:
                if (self.heartbeat_s is not None and self._json_confirmed
                        and not self.protocol_mismatch_detected
                        and time.perf_counter() - self._hb_last >= self.heartbeat_s):
                    self._hb_last = time.perf_counter()
                    self.send("hb")
                data = self.transport.read(0.05)
                self._update_rate()
                if not data:
                    continue
                pending += data
                *lines, pending = pending.split(b"\n")
                if len(pending) > 4096:      # satır sonu hiç gelmiyor → çöp, at
                    pending = b""
                    self.parse_errors += 1
                self._handle_lines(lines)
        except Exception as e:  # port koptu vb. — GUI'de gösterilir
            self.error = e
            self._running = False

    def _allow_rig_msg(self) -> bool:
        """Yanlış baud / yoğun metin akışında UI logunun taşmaması için rig_msg hız sınırı (en çok 10/s)."""
        now = time.monotonic()
        if now - self._rig_msg_win_t0 >= 1.0:
            self._rig_msg_win_t0 = now
            self._rig_msg_win_count = 0
            self._rig_msg_suppressed = 0
        self._rig_msg_win_count += 1
        if self._rig_msg_win_count <= 10:
            return True
        self._rig_msg_suppressed += 1
        return False

    def _handle_lines(self, lines: list[bytes]):
        rows = []
        for line in lines:
            line = line.strip()
            if not line:
                continue
            if self.protocol_mode == PROTOCOL_RIG_CSV:
                self.lines += 1
                parsed_msgs, is_err = self._rig_parser.parse_line_events(line)
                if is_err:
                    self.parse_errors += 1
                if not parsed_msgs:
                    continue
            else:
                raw_orig = line
                if not line.startswith(b"{") and b"{" in line:
                    # ESP32 açılışta ROM mesajını 115200 baud'da basar; 921600'de bu çöp olarak görünür ve
                    # boot satırının başına yapışır. Çöpü at, JSON'u kurtar (yoksa boot olayı kaybolur).
                    line = line[line.index(b"{"):]
                self.lines += 1
                try:
                    msg = P.parse_line(line)
                    self._json_confirmed = True
                    parsed_msgs = [msg]
                except P.ProtocolError:
                    self.parse_errors += 1
                    if (not self._json_confirmed and not self.protocol_mismatch_detected
                            and looks_like_rig_line(raw_orig)):
                        self.protocol_mismatch_detected = True
                        sample = raw_orig.decode("utf-8", errors="replace")[:80]
                        self.messages.put(P.Event(
                            "protocol_mismatch",
                            {"expected": PROTOCOL_JSON, "detected": PROTOCOL_RIG_CSV, "sample": sample},
                        ))
                    continue
            for msg in parsed_msgs:
                if isinstance(msg, P.Telemetry):
                    self.last_rx_monotonic = time.monotonic()
                    self.trials.update(msg)
                    if msg.n >= 0:
                        if self._last_n is not None and msg.n > self._last_n + 1:
                            self.dropped += msg.n - self._last_n - 1
                        self._last_n = msg.n
                    rows.append((msg.t, msg.x, msg.dx, msg.th, msg.dth, msg.u, _MODE_TO_CODE.get(msg.mode, -1.0),
                                 msg.gy if msg.gy is not None else math.nan))
                    self.last = msg
                else:
                    if isinstance(msg, P.Event) and msg.name == "rig_msg" and not self._allow_rig_msg():
                        continue
                    if isinstance(msg, P.Event) and msg.name == "boot":
                        # cihaz yeniden başladı: zaman ekseni sıfırlandı → eski veriyle karıştırma
                        self._flush(rows)
                        rows = []
                        self.buffer.clear()
                        self._last_n = None
                        self.trials.finish("Device rebooted")
                        with self._command_lock:
                            self._pending_commands.clear()
                        self.applied_settings = {}
                    if isinstance(msg, P.Ack):
                        with self._command_lock:
                            request = match_ack(self._pending_commands, msg.cmd)
                        if request is not None and msg.ok:
                            fields = request[1]
                            if msg.cmd in ("set_param", "set_gain"):
                                self.applied_settings = {**self.applied_settings, **fields}
                                if msg.cmd == "set_gain" and "Ki" not in fields:
                                    self.applied_settings.pop("Ki", None)   # Ki'siz set_gain = LQR (cihaz Ki'yi 0 yapar)
                            if msg.cmd == "set_param" and "u_max" in fields:
                                self.trials.set_u_max(float(fields["u_max"]))
                            elif msg.cmd == "pause":
                                self.trials.set_paused(bool(fields.get("on", 1)))
                            elif msg.cmd == "reset":
                                self.trials.finish("Simulation reset")
                    # Record ACKs/events in stream order, after preceding telemetry.
                    self._flush(rows)
                    rows = []
                    for sink in list(self.sinks):
                        if hasattr(sink, "record_message"):
                            try:
                                sink.record_message(msg)
                            except Exception as exc:
                                self._sink_failed(sink, exc)
                    self.messages.put(msg)
        self._flush(rows)

    def _flush(self, rows):
        if not rows:
            return
        self.rows_total += len(rows)
        self.buffer.extend(np.array(rows))
        for sink in list(self.sinks):
            try:
                sink.write_rows(rows)
            except Exception as e:  # ör. disk dolu: kaydı durdur ama okumaya devam et
                self._sink_failed(sink, e)

    def _sink_failed(self, sink, exc):
        if sink in self.sinks:
            self.sinks.remove(sink)
        self.messages.put(P.Event("recorder_error", {"msg": str(exc)}))


def match_ack(pending: deque, ack_cmd: str):
    """Cihaz komutları sırayla işler ve hb dışındaki her komuta tam bir yanıt verir: yanıt bekleyen EN ESKİ
    komuta aittir. "?" (bozuk satır / satır çok uzun) en eski komutu tüketir. Yanıtın adı en eski komutla
    tutmuyorsa arada yanıtı kaybolmuş komutlar vardır: aynı adlı ilk komuta kadar olanlar atılır. Böylece bir
    kayıp, sonraki yanıtların hep bir önceki komuta bağlanmasına (kalıcı kayma) yol açmaz.
    Dönüş: eşleşen (cmd, fields) ya da None."""
    if not pending:
        return None
    if ack_cmd == "?":
        pending.popleft()
        return None
    if not any(r[0] == ack_cmd for r in pending):
        return None
    while pending:
        r = pending.popleft()
        if r[0] == ack_cmd:
            return r
    return None


def mode_name(code: float) -> str:
    try:
        i = int(code)
    except (TypeError, ValueError):
        return "?"
    modes = list(Mode)
    return modes[i].value if 0 <= i < len(modes) else "?"
