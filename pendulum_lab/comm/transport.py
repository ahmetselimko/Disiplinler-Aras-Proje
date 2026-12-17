"""Bayt taşıyıcıları: gerçek seri port ve sanal ESP32. Okuyucu (reader.py) ikisini aynı şekilde kullanır."""

from __future__ import annotations

import queue
import threading
from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass(frozen=True)
class PortInfo:
    """Seri port özeti ve ESP32 uyumluluk sınıflandırması."""
    device: str
    description: str
    manufacturer: str = ""
    hwid: str = ""
    vid: int | None = None
    pid: int | None = None
    kind: str = "other"      # "esp32_uart" | "esp32_native_usb" | "bluetooth" | "other"
    badge: str = ""          # açılır listede kısa etiket
    hint: str = ""           # bağlantı çubuğunda tek satır yönlendirme


# Yaygın USB-UART köprü VID'leri: Silicon Labs CP210x (0x10C4), WCH CH340/CH343 (0x1A86), FTDI (0x0403)
_UART_BRIDGE_VIDS = {0x10C4, 0x1A86, 0x0403}
_ESPRESSIF_VID = 0x303A
_UART_KEYWORDS = ("cp210", "ch340", "ch341", "ch343", "ch9102", "ftdi", "uart", "silicon labs")
_NATIVE_USB_KEYWORDS = ("jtag", "espressif", "esp32-s3")
_BT_KEYWORDS = ("bluetooth", "bthenum")


def classify_port(device: str, description: str, manufacturer: str = "", hwid: str = "",
                  vid: int | None = None, pid: int | None = None) -> PortInfo:
    """Bir seri portu ESP32 firmware bağlantısı açısından sınıflandırır."""
    blob = f"{description} {manufacturer} {hwid}".lower()
    if any(k in blob for k in _BT_KEYWORDS):
        return PortInfo(
            device=device, description=description, manufacturer=manufacturer, hwid=hwid,
            vid=vid, pid=pid, kind="bluetooth", badge="Bluetooth",
            hint="Bluetooth virtual port — not an ESP32 USB-serial cable.",
        )
    if vid in _UART_BRIDGE_VIDS or any(k in blob for k in _UART_KEYWORDS):
        return PortInfo(
            device=device, description=description, manufacturer=manufacturer, hwid=hwid,
            vid=vid, pid=pid, kind="esp32_uart", badge="ESP32 UART ✓",
            hint="Recommended ESP32 UART port (921600 baud) — ready to connect.",
        )
    if vid == _ESPRESSIF_VID or any(k in blob for k in _NATIVE_USB_KEYWORDS):
        return PortInfo(
            device=device, description=description, manufacturer=manufacturer, hwid=hwid,
            vid=vid, pid=pid, kind="esp32_native_usb", badge="Native USB ⚠",
            hint="⚠ ESP32-S3 'USB' port detected: use the board's 'COM' (UART) port for reference firmware.",
        )
    return PortInfo(
        device=device, description=description, manufacturer=manufacturer, hwid=hwid,
        vid=vid, pid=pid, kind="other", badge="",
        hint="Serial port — select 921600 baud and click Connect (use 'COM' port on ESP32-S3).",
    )


class Transport(ABC):
    name = "transport"

    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...

    @abstractmethod
    def read(self, timeout: float = 0.05) -> bytes:
        """Gelen baytlar (yoksa b''). En fazla `timeout` saniye bekler."""

    @abstractmethod
    def write(self, data: bytes) -> None: ...

    @property
    @abstractmethod
    def is_open(self) -> bool: ...


class SerialTransport(Transport):
    """pySerial. ESP32 açılışta DTR/RTS ile resetlenmesin diye ikisi de kapalı tutulur.

    Okuma zaman aşımı açılışta BİR KEZ ayarlanır: pySerial'de `ser.timeout = ...` Windows'ta her
    seferinde portu yeniden yapılandırır (SetCommState, DTR/RTS) — her okumada yapılmamalı.
    """

    READ_TIMEOUT = 0.05

    def __init__(self, port: str, baudrate: int = 921600):
        self.port, self.baudrate = port, baudrate
        self.name = f"{port} @ {baudrate}"
        self._ser = None
        self._wlock = threading.Lock()

    @staticmethod
    def list_ports() -> list[tuple[str, str]]:
        from serial.tools import list_ports
        return [(p.device, p.description) for p in list_ports.comports()]

    @staticmethod
    def list_port_infos() -> list[PortInfo]:
        """Portları ESP32 UART köprüleri en üstte, Bluetooth portları en altta olacak şekilde döner."""
        from serial.tools import list_ports
        infos = [
            classify_port(
                p.device,
                p.description or "",
                manufacturer=getattr(p, "manufacturer", "") or "",
                hwid=getattr(p, "hwid", "") or "",
                vid=getattr(p, "vid", None),
                pid=getattr(p, "pid", None),
            )
            for p in list_ports.comports()
        ]
        order = {"esp32_uart": 0, "other": 1, "esp32_native_usb": 2, "bluetooth": 3}
        infos.sort(key=lambda info: (order.get(info.kind, 1), info.device))
        return infos

    def open(self) -> None:
        import serial
        ser = serial.Serial()
        ser.port, ser.baudrate, ser.timeout, ser.write_timeout = self.port, self.baudrate, self.READ_TIMEOUT, 0.5
        ser.dtr = ser.rts = False
        ser.open()
        ser.reset_input_buffer()
        self._ser = ser

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    def read(self, timeout: float = 0.05) -> bytes:
        ser = self._ser
        if ser is None:
            return b""
        n = ser.in_waiting
        return ser.read(n if n else 1)  # n>0: hemen döner; yoksa 1 bayt için READ_TIMEOUT kadar bekler

    def write(self, data: bytes) -> None:
        with self._wlock:
            self._ser.write(data)

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open


class SimTransport(Transport):
    """Sanal ESP32'ye (mock_device.MockDevice) bağlanır — donanım yokken geliştirme ve test için."""

    def __init__(self, device=None):
        from .mock_device import MockDevice
        self.device = device or MockDevice()
        self.name = "Virtual ESP32 (Simulation)"
        self._rx: "queue.Queue[bytes]" = queue.Queue()
        self._open = False

    def open(self) -> None:
        self.device.output = self._rx.put
        self.device.start()
        self._open = True

    def close(self) -> None:
        self.device.stop()
        self._open = False

    def read(self, timeout: float = 0.05) -> bytes:
        try:
            chunks = [self._rx.get(timeout=timeout)]
        except queue.Empty:
            return b""
        while True:
            try:
                chunks.append(self._rx.get_nowait())
            except queue.Empty:
                return b"".join(chunks)

    def write(self, data: bytes) -> None:
        self.device.feed(data)

    @property
    def is_open(self) -> bool:
        return self._open
