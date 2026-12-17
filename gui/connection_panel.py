"""Bağlantı çubuğu: akıllı seri port / sanal ESP32 seçimi, el sıkışma durumu ve rehber kısayolları."""

from __future__ import annotations

import copy
import time

from PyQt5 import QtCore, QtWidgets

from pendulum_lab.comm import protocol as P
from pendulum_lab.comm.mock_device import MockDevice
from pendulum_lab.comm.reader import TelemetryReader
from pendulum_lab.comm.rig_protocol import PROTOCOL_JSON, PROTOCOL_RIG_CSV
from pendulum_lab.comm.transport import PortInfo, SerialTransport, SimTransport

from .widgets import PLACEHOLDER_WARNING

SIM_LABEL = "★ Virtual ESP32 (Simulation)"
BAUDS = ["115200", "230400", "460800", "921600", "2000000"]

_HINT_STYLES = {
    "neutral": "color:#5d6d7e;background:#f4f6f7;border:1px solid #d5dbdb;border-radius:4px;padding:3px 8px;font-size:11px;",
    "ok": "color:#1e8449;background:#eafaf1;border:1px solid #a9dfbf;border-radius:4px;padding:3px 8px;font-size:11px;font-weight:bold;",
    "warn": "color:#9a7d0a;background:#fef9e7;border:1px solid #f9e79f;border-radius:4px;padding:3px 8px;font-size:11px;font-weight:bold;",
    "err": "color:#922b21;background:#fdedec;border:1px solid #f5b7b1;border-radius:4px;padding:3px 8px;font-size:11px;font-weight:bold;",
}


class ConnectionPanel(QtWidgets.QWidget):
    # İstenen rehber sekmesi indeksi (0 = Hızlı Başlangıç, 2 = ESP32 Bağlantı Rehberi)
    guide_requested = QtCore.pyqtSignal(int)

    def __init__(self, state, parent=None):
        super().__init__(parent)
        self.state = state
        self._port_infos: dict[str, PortInfo] = {}
        self._known_devices: set[str] | None = None
        self._last_device_fw: str = ""
        self._last_new_port_msg: str = ""
        self._baud_manual: bool = False
        self._last_proto: dict[str, str] = {}
        self._probe_reader = None
        self._probe_timer = QtCore.QTimer(self)
        self._probe_timer.setSingleShot(True)
        self._probe_timer.timeout.connect(self._send_deferred_ping)

        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(6, 4, 6, 4)
        lay.setSpacing(6)

        self.port = QtWidgets.QComboBox()
        self.port.setMinimumWidth(250)
        self.port.setToolTip(
            "Select '★ Virtual ESP32 (Simulation)' to test without hardware.\n"
            "For a real ESP32-S3, plug into the board's 'COM' (UART) USB port; it appears as [ESP32 UART ✓]."
        )
        self.refresh_btn = QtWidgets.QPushButton("⟳")
        self.refresh_btn.setToolTip("Refresh port list (auto-selects newly plugged USB-COM port)")
        self.refresh_btn.setFixedWidth(32)

        self.proto = QtWidgets.QComboBox()
        self.proto.addItem("JSON (Virtual / Reference)", PROTOCOL_JSON)
        self.proto.addItem("Real Rig (SwingUp_LQR_Final)", PROTOCOL_RIG_CSV)
        self.proto.setMinimumWidth(185)
        self.proto.setToolTip(
            "Serial communication protocol:\n"
            "• JSON (Virtual / Reference): firmware/esp32_pendulum and Virtual ESP32 (200 Hz JSON + live K upload).\n"
            "• Real Rig (SwingUp_LQR_Final): physical rig firmware (50 Hz CSV stream + single-key commands: b, s, x, h, p, t, +/-, u/j, [/], c, z)."
        )

        self.baud = QtWidgets.QComboBox()
        self.baud.addItems(BAUDS)
        self.baud.setCurrentText("921600")
        self.baud.setToolTip(
            "Serial baud rate.\n"
            "• JSON Reference firmware default: 921600 baud.\n"
            "• Real Rig (SwingUp_LQR_Final): default 115200 baud (match Serial.begin on the board)."
        )

        self.connect_btn = QtWidgets.QPushButton("Connect")
        self.connect_btn.setMinimumWidth(100)

        self.conn_hint = QtWidgets.QLabel("")
        self.conn_hint.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Preferred)

        self.conn_guide_btn = QtWidgets.QPushButton("🔌 Connection Help")
        self.conn_guide_btn.setToolTip("Which ESP32 USB port to plug in, COM selection, and protocol guide")
        self.help_btn = QtWidgets.QPushButton("📖 Guide / Tour")
        self.help_btn.setToolTip("Overview of all tabs and interactive 6-step walkthrough")

        for w in (
            QtWidgets.QLabel("Port:"), self.port, self.refresh_btn,
            QtWidgets.QLabel("Protocol:"), self.proto,
            QtWidgets.QLabel("Baud:"), self.baud, self.connect_btn,
            self.conn_hint, self.conn_guide_btn, self.help_btn,
        ):
            lay.addWidget(w)

        self.refresh_btn.clicked.connect(lambda: self.refresh(detect_new=True))
        self.connect_btn.clicked.connect(self.toggle)
        self.port.currentIndexChanged.connect(self._on_port_selected)
        self.proto.currentIndexChanged.connect(self._on_proto_selected)
        self.baud.activated.connect(self._on_baud_user)
        self.conn_guide_btn.clicked.connect(lambda: self.guide_requested.emit(2))
        self.help_btn.clicked.connect(lambda: self.guide_requested.emit(0))
        state.connection_changed.connect(self._on_conn)
        self.refresh(detect_new=False)

    def _set_hint(self, text: str, level: str = "neutral") -> None:
        self.conn_hint.setText(text)
        self.conn_hint.setStyleSheet(_HINT_STYLES.get(level, _HINT_STYLES["neutral"]))

    def refresh(self, *, detect_new: bool = False):
        current = self.port.currentData()
        self.port.blockSignals(True)
        self.port.clear()
        self.port.addItem(SIM_LABEL, "SIM")
        self._port_infos.clear()
        self._last_new_port_msg = ""

        infos: list[PortInfo] = []
        try:
            infos = SerialTransport.list_port_infos()
        except Exception as e:
            self.state.log.emit(f"Could not list serial ports: {e}")

        for info in infos:
            self._port_infos[info.device] = info
            label = f"{info.device} [{info.badge}] — {info.description}" if info.badge else f"{info.device} — {info.description}"
            self.port.addItem(label, info.device)

        found_devices = {i.device for i in infos}
        newly_added: list[PortInfo] = []
        if detect_new and self._known_devices is not None:
            newly_added = [i for i in infos if i.device not in self._known_devices]
        self._known_devices = found_devices

        target_dev = current
        if detect_new and newly_added and not self.state.connected:
            # Yeni takılan USB-UART portunu öncelikle seç
            chosen = next((i for i in newly_added if i.kind == "esp32_uart"), newly_added[0])
            target_dev = chosen.device
            self._last_new_port_msg = f"New port detected: {chosen.device}" + (f" ({chosen.badge})" if chosen.badge else "")

        idx = self.port.findData(target_dev)
        self.port.setCurrentIndex(max(0, idx))
        self.port.blockSignals(False)
        self._sync_proto_enabled()
        self.update_status_hint()

    def _on_baud_user(self, _index: int = -1):
        self._baud_manual = True

    def _sync_proto_enabled(self):
        dev = self.port.currentData()
        is_sim = dev == "SIM"
        if is_sim:
            if self.proto.currentData() != PROTOCOL_JSON:
                self.proto.blockSignals(True)
                self.proto.setCurrentIndex(max(0, self.proto.findData(PROTOCOL_JSON)))
                self.proto.blockSignals(False)
                if not self._baud_manual:
                    self.baud.setCurrentText("921600")
        elif dev in self._last_proto:
            saved = self._last_proto[dev]
            if self.proto.currentData() != saved:
                self.proto.blockSignals(True)
                self.proto.setCurrentIndex(max(0, self.proto.findData(saved)))
                self.proto.blockSignals(False)
                self._baud_manual = False
                self.baud.setCurrentText("115200" if saved == PROTOCOL_RIG_CSV else "921600")
        self.proto.setEnabled(not self.state.connected and not is_sim)

    def _on_port_selected(self, _index: int = -1):
        self._last_new_port_msg = ""
        self._sync_proto_enabled()
        self.update_status_hint()

    def _on_proto_selected(self, _index: int = -1):
        dev = self.port.currentData()
        proto = self.proto.currentData() or PROTOCOL_JSON
        if dev and dev != "SIM":
            self._last_proto[dev] = proto
        self._baud_manual = False
        self.baud.setCurrentText("115200" if proto == PROTOCOL_RIG_CSV else "921600")
        self.update_status_hint()

    def _port_hint_for_proto(self, info: PortInfo) -> str:
        if self.proto.currentData() != PROTOCOL_RIG_CSV:
            return info.hint
        if info.kind == "esp32_uart":
            return "Recommended ESP32 UART port (Real Rig · 115200 baud, 50 Hz CSV / single-key) — ready to connect."
        if info.kind == "esp32_native_usb":
            return "⚠ ESP32-S3 'USB' port — use 'COM' if firmware uses UART, or this port (115200 baud) for USB-CDC."
        if info.kind == "bluetooth":
            return info.hint
        return "Serial port — select the Real Rig baud rate (default 115200) and click Connect."

    def update_status_hint(self, fw: str | None = None) -> None:
        """Seçili porta veya aktif bağlantının el sıkışma (ping/boot) durumuna göre ipucu rozetini günceller."""
        if fw is not None:
            self._last_device_fw = fw
        st = self.state
        if not st.connected:
            dev = self.port.currentData()
            prefix = f"{self._last_new_port_msg} · " if self._last_new_port_msg else ""
            if dev == "SIM":
                n_uart = sum(1 for i in self._port_infos.values() if i.kind == "esp32_uart")
                extra = f" ({n_uart} real ESP32 port(s) ready)" if n_uart else ""
                self._set_hint(f"{prefix}Hardware-free simulation — click Connect{extra}", "neutral")
                return
            info = self._port_infos.get(dev)
            if info is None:
                rig_suffix = " · Real Rig (50 Hz CSV / single-key)" if self.proto.currentData() == PROTOCOL_RIG_CSV else ""
                self._set_hint(f"{prefix}Click Connect to open port{rig_suffix}", "neutral")
                return
            level = {"esp32_uart": "ok", "esp32_native_usb": "warn", "bluetooth": "warn"}.get(info.kind, "neutral")
            self._set_hint(prefix + self._port_hint_for_proto(info), level)
            return

        # Bağlı durumda el sıkışma özeti
        r = st.reader
        tr = getattr(r, "transport", None) if r is not None else None
        port_name = getattr(tr, "name", "?") if tr is not None else "?"
        if st.is_rig_csv:
            if r is None or r.rows_total == 0:
                self._set_hint(
                    f"Connected ({port_name}) — waiting for Real Rig (50 Hz CSV) data… (check baud rate)",
                    "warn",
                )
            elif r.last_rx_monotonic > 0 and (time.monotonic() - r.last_rx_monotonic) > 1.5:
                self._set_hint(
                    f"✓ {port_name} (Real Rig CSV · telemetry paused · single-key)",
                    "warn",
                )
            else:
                self._set_hint(f"✓ {port_name} (Real Rig CSV · 50 Hz, θ=+left, single-key) · Ready", "ok")
            return
        if r is not None and getattr(r, "protocol_mismatch_detected", False):
            self._set_hint(
                f"⚠ {port_name}: Real Rig (CSV) detected! JSON TX blocked — switch Protocol to 'Real Rig'",
                "err",
            )
            return
        if not st.device_info_seen:
            self._set_hint(f"Connected ({port_name}) — waiting for device reply (ping)…", "warn")
            return
        if st.theta_mismatch:
            self._set_hint(f"⚠ {port_name}: θ convention mismatch (theta={st.device_theta!r}) — K not sent", "err")
            return
        if st.device_Ts is not None and abs(st.device_Ts - st.Ts) > 1e-9:
            self._set_hint(
                f"⚠ {port_name}: Ts mismatch (board {st.device_Ts * 1000:g} ms ≠ design {st.Ts * 1000:g} ms) — K not sent",
                "err",
            )
            return
        ts_txt = f"{st.device_Ts * 1000:g} ms" if st.device_Ts else "?"
        fw_txt = f"fw={self._last_device_fw} · " if self._last_device_fw else ""
        lqi_txt = " · LQI" if st.device_lqi else ""
        if st.placeholder_on_real_device:
            self._set_hint(
                f"✓ {port_name} ({fw_txt}Ts={ts_txt}, θ=+left{lqi_txt}) · Placeholder: K requires confirmation",
                "warn",
            )
        else:
            self._set_hint(f"✓ {port_name} ({fw_txt}Ts={ts_txt}, θ=+left{lqi_txt}) · Ready", "ok")

    def toggle(self):
        if self.state.connected:
            self.disconnect()
        else:
            self.connect()

    def _cancel_probe(self):
        if self._probe_timer.isActive():
            self._probe_timer.stop()
        self._probe_reader = None

    def _send_deferred_ping(self):
        r = self._probe_reader
        self._probe_reader = None
        if r is None or self.state.reader is not r:
            return
        if self.state.device_info_seen or getattr(r, "protocol_mismatch_detected", False):
            return
        self.state.send("ping")

    def connect(self):
        self._cancel_probe()
        dev = self.port.currentData()
        proto = PROTOCOL_JSON if dev == "SIM" else (self.proto.currentData() or PROTOCOL_JSON)
        if dev != "SIM":
            self._last_proto[dev] = proto
        if dev == "SIM":
            transport = SimTransport(MockDevice(params=copy.deepcopy(self.state.p), Ts=self.state.Ts,
                                                link_timeout=P.LINK_TIMEOUT_S))
        else:
            transport = SerialTransport(dev, int(self.baud.currentText()))
        hb = None if proto == PROTOCOL_RIG_CSV else P.HB_PERIOD_S
        # Gerçek seri portta JSON seçiliyken, karşı tarafın gerçekten JSON konuştuğu doğrulanana kadar
        # hb gönderilmez; aksi halde '{"cmd":"hb"}' içindeki 'c','h','b' tek-tuş firmware'i tetikleyebilir.
        defer_hb = (dev != "SIM") and (proto == PROTOCOL_JSON)
        reader = TelemetryReader(
            transport, u_max=self.state.p.u_max, heartbeat_s=hb,
            protocol_mode=proto, defer_heartbeat=defer_hb,
        )
        try:
            reader.start()
        except Exception as e:
            extra = ""
            if dev != "SIM":
                extra = (
                    "\n\nPossible causes:\n"
                    "• Arduino IDE Serial Monitor or another terminal is holding the port open.\n"
                    "• The USB cable is charge-only or loose.\n"
                    "• On ESP32-S3, make sure the cable is plugged into the 'COM' (UART) port, not 'USB'."
                )
            QtWidgets.QMessageBox.critical(self, "Connection error", f"Could not open {transport.name}:\n{e}{extra}")
            return
        self._last_device_fw = ""
        self.state.set_reader(reader)
        if proto == PROTOCOL_RIG_CSV:
            self.state.log.emit(
                f"Connected: {transport.name} (Real Rig — SwingUp_LQR_Final 50 Hz CSV / single-key protocol)"
            )
            self.state.log.emit(
                "WARNING: SwingUp_LQR_Final has no heartbeat watchdog; "
                "the motor will NOT auto-stop if this app closes or USB disconnects — keep the power switch handy."
            )
            self.state.send("ping")   # 'p\n' → mevcut durum çıktısını ister
            if self.state.p.placeholder:
                self.state.log.emit(
                    "Tip: Load the 'Real Rig (Measured, Dec 2026)' profile in Model & LQR Design so rail limits, "
                    "rod length, and replay simulations match the physical rig."
                )
            return
        self.state.log.emit(f"Connected: {transport.name}")
        if dev == "SIM":
            # Sanal ESP32 kesin JSON konuşur: hemen ping gönder
            self.state.send("ping")
        else:
            # Gerçek seri portta JSON göndermeden önce 350 ms pasif dinle: karşı taraf Gerçek Rig (CSV/#)
            # basıyorsa protokol uyuşmazlığı yakalanır ve tek-tuş komut tetikleyecek JSON baytları hiç gitmez.
            self._probe_reader = reader
            self._probe_timer.start(350)
        if self.state.placeholder_on_real_device:
            QtWidgets.QMessageBox.warning(self, "Placeholder parameters", PLACEHOLDER_WARNING +
                                          "\n\nK and settings will not be auto-sent (only swing-up on/off is sent).")

    def disconnect(self):
        self._cancel_probe()
        reader = self.state.reader
        if reader is None:
            return
        try:
            if reader.transport.is_open:
                if getattr(reader, "protocol_mode", PROTOCOL_JSON) == PROTOCOL_RIG_CSV:
                    # Gerçek Rig firmware'inde bağlantı bekçisi yok: reader.error olsa bile doğrudan x\n dene
                    reader.transport.write(b"x\n")
                elif reader.error is None and not getattr(reader, "protocol_mismatch_detected", False):
                    reader.send("stop")   # bağlantı keserken motoru durdur
        except Exception:
            pass
        reader.stop()
        self._last_device_fw = ""
        self.state.set_reader(None)
        self.state.log.emit("Disconnected.")

    def _on_conn(self, connected: bool):
        self.connect_btn.setText("Disconnect" if connected else "Connect")
        for w in (self.port, self.baud, self.refresh_btn):
            w.setEnabled(not connected)
        self._sync_proto_enabled()
        self.update_status_hint()
