"""Ana pencere: bağlantı çubuğu + sekmeler + durum çubuğu + 60 FPS yenileme zamanlayıcısı."""

from __future__ import annotations

import queue
import time

from PyQt5 import QtCore, QtWidgets

from pendulum_lab.comm import protocol as P

from .analysis_tab import AnalysisTab
from .connection_panel import ConnectionPanel
from .design_tab import DesignTab
from .live_tab import LiveTab
from .playback_tab import PlaybackTab
from .plot_registry import CustomPlotConfig, load_custom_plots, save_custom_plots
from .tutorial_dialog import TourBanner, TutorialDialog


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, state):
        super().__init__()
        self.state = state
        self.setWindowTitle("Inverted Pendulum Control Interface")
        self.resize(1450, 880)

        central = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(central)
        lay.setContentsMargins(4, 4, 4, 4)
        self.conn = ConnectionPanel(state)
        lay.addWidget(self.conn)
        self.tour = TourBanner(self)
        lay.addWidget(self.tour)
        self.tutorial: TutorialDialog | None = None
        self.tabs = QtWidgets.QTabWidget()
        self.live = LiveTab(state)
        self.design = DesignTab(state)
        self.analysis = AnalysisTab(state)
        self.playback = PlaybackTab(state)
        # Canlı sekmedeki "K'yı Cihaza Gönder" de Tasarım sekmesindeki gibi önce K'yı yeniden hesaplar:
        # Q/R ya da geçiş açısı değiştirilip "K Hesapla"ya basılmadıysa eski K gönderilmesin
        self.live.b_push.clicked.disconnect()
        self.live.b_push.clicked.connect(self.design.send)
        self.tabs.addTab(self.live, "Live Monitor")
        self.tabs.addTab(self.design, "Model & LQR Design")
        self.tabs.addTab(self.analysis, "Analysis & Simulation")
        self.tabs.addTab(self.playback, "Recording Playback")
        self.tabs.currentChanged.connect(self._on_tab_changed)
        self.conn.guide_requested.connect(self.open_tutorial)
        self.tour.step_changed.connect(self.tabs.setCurrentIndex)
        self.tour.open_guide_requested.connect(lambda: self.open_tutorial(0))
        lay.addWidget(self.tabs)
        self._custom_plots_path = state.base_dir / "kayitlar" / "ozel_grafikler.json"
        self._custom_plots: list[CustomPlotConfig] = []
        self._setup_custom_plots()
        self.setCentralWidget(central)

        sb = self.statusBar()
        self.s_conn = QtWidgets.QLabel("Disconnected")
        self.s_rate = QtWidgets.QLabel("")
        self.s_fps = QtWidgets.QLabel("")
        self.s_K = QtWidgets.QLabel("")
        for w in (self.s_conn, self.s_rate, self.s_fps):
            sb.addWidget(w)
        sb.addPermanentWidget(self.s_K)
        state.gains_changed.connect(self._on_gains)
        state.params_changed.connect(self.conn.update_status_hint)
        state.connection_changed.connect(self._on_conn)
        self._on_gains()

        # Esc her yerde acil stop — uygulama düzeyinde olay filtresi, açık bir diyalog varken de çalışır
        self._esc = EscFilter(self._esc_pressed)
        QtWidgets.QApplication.instance().installEventFilter(self._esc)

        if state.startup_warning:
            state.log.emit("WARNING: " + state.startup_warning)

        self._frames, self._fps_t0, self._fps = 0, time.perf_counter(), 0.0
        self._last_hint_poll = 0.0
        self.timer = QtCore.QTimer(self)
        self.timer.setTimerType(QtCore.Qt.PreciseTimer)
        self.timer.setInterval(16)          # ~60 FPS; veri okuma bundan bağımsız, ayrı thread'de
        self.timer.timeout.connect(self._tick)
        self.timer.start()

        # bağlantı bekçisi (hb) okuyucu thread'inden gönderilir (connection_panel → TelemetryReader):
        # buradaki uzun hesaplar (Analiz, Kayıt Oynatma) ana thread'i dondursa da cihaz motoru kesmez

    def _tick(self):
        reader = self.state.reader
        if reader is not None:
            if reader.error is not None:
                err = reader.error
                self.conn.disconnect()
                QtWidgets.QMessageBox.critical(self, "Connection lost", str(err))
                return
            for _ in range(200):
                try:
                    msg = reader.messages.get_nowait()
                except queue.Empty:
                    break
                self.live.handle_message(msg)
                if isinstance(msg, P.Event) and msg.name == "boot":
                    if not self.state.is_rig_csv:
                        self.state.on_device_info(msg.data, boot=True)
                        self.conn.update_status_hint(fw=str(msg.data.get("fw", "")))
                elif isinstance(msg, P.Event) and msg.name == "protocol_mismatch":
                    self.conn.update_status_hint()
                elif isinstance(msg, P.Ack) and msg.cmd == "ping" and msg.ok:
                    self.state.on_device_info(msg.data)
                    self.conn.update_status_hint(fw=str(msg.data.get("fw", "")))
            if self.state.is_rig_csv and time.monotonic() - self._last_hint_poll >= 0.5:
                self._last_hint_poll = time.monotonic()
                self.conn.update_status_hint()
            if self.tabs.currentWidget() is self.live:
                self.live.refresh(reader)
                self._frames += 1
            else:
                self.live.refresh_summary(reader)
            self._update_k_label()
            self.s_rate.setText(f"  Rate: {reader.rate_hz:6.0f} Hz   dropped: {reader.dropped}   "
                                f"parse errors: {reader.parse_errors}")
        now = time.perf_counter()
        if now - self._fps_t0 >= 1.0:
            self._fps = self._frames / (now - self._fps_t0)
            self._frames, self._fps_t0 = 0, now
            self.s_fps.setText(f"  Render: {self._fps:4.0f} FPS" if reader is not None else "")

    def _esc_pressed(self):
        if self.state.connected:
            self.live.estop()

    def _on_gains(self):
        self._update_k_label()
        self.conn.update_status_hint()

    def _update_k_label(self):
        """Durum çubuğundaki K; bağlıyken cihazın onayladığı K'dan farklıysa bunu açıkça yazar
        (ör. Ts uyuşmazlığı ya da yer tutucu yüzünden gönderilmedi)."""
        st = self.state
        text = "K = [" + ", ".join(f"{k:.2f}" for k in st.K) + "]"
        if st.Ki != 0.0:
            text += f"  Ki = {st.Ki:.2f} (LQI)"
        if st.reader is not None:
            if st.is_rig_csv:
                text += "  (fixed on-board K)"
            else:
                dev = st.reader.applied_settings.get("K")
                dev_ki = float(st.reader.applied_settings.get("Ki", 0.0))   # Ki'siz set_gain = 0 (LQR)
                k_diff = dev is None or len(dev) != len(st.K) or any(abs(a - b) > 1e-9 for a, b in zip(dev, st.K))
                if k_diff or abs(dev_ki - st.Ki) > 1e-9:
                    text += "  (not sent to device)"
        if text + "  " != self.s_K.text():
            self.s_K.setText(text + "  ")

    def open_tutorial(self, tab_index: int = 0) -> None:
        """Uygulama ve ESP32 bağlantı rehberi penceresini istenen sekmede açar."""
        if self.tutorial is None:
            self.tutorial = TutorialDialog(self)
            self.tutorial.jump_to_tab.connect(self.tabs.setCurrentIndex)
            self.tutorial.start_tour_requested.connect(self.tour.start)
        self.tutorial.show_tab(tab_index)

    def _plot_stacks(self):
        return (
            ("live", self.live.plot_stack),
            ("analysis", self.analysis.widget(0).plot_stack),
            ("playback", self.playback.plot_stack),
        )

    def _setup_custom_plots(self) -> None:
        all_ids = lambda: {c.id for c in self._custom_plots}
        for _, stack in self._plot_stacks():
            stack._extra_used_ids = all_ids
            stack.custom_plot_created.connect(self._on_custom_plot_created)
            stack.custom_plot_removed.connect(self._on_custom_plot_removed)
        self._custom_plots = load_custom_plots(self._custom_plots_path)
        for cfg in self._custom_plots:
            for tab_name, stack in self._plot_stacks():
                if tab_name in cfg.tabs:
                    stack.add_custom_plot(cfg, emit=False)

    def _on_custom_plot_created(self, cfg: CustomPlotConfig, apply_all_tabs: bool) -> None:
        self._custom_plots = [c for c in self._custom_plots if c.id != cfg.id]
        self._custom_plots.append(cfg)
        if apply_all_tabs:
            for tab_name, stack in self._plot_stacks():
                if tab_name in cfg.tabs and cfg.id not in stack.panels:
                    stack.add_custom_plot(cfg, emit=False)
        save_custom_plots(self._custom_plots_path, self._custom_plots)

    def _on_custom_plot_removed(self, plot_id: str) -> None:
        self._custom_plots = [c for c in self._custom_plots if c.id != plot_id]
        for _, stack in self._plot_stacks():
            if plot_id in stack.panels:
                stack.remove_custom_plot(plot_id, emit=False)
        save_custom_plots(self._custom_plots_path, self._custom_plots)

    def _on_tab_changed(self, idx: int):
        if self.tabs.widget(idx) is self.playback:
            self.playback.refresh_file_list()

    def _on_conn(self, connected: bool):
        r = self.state.reader
        tr = getattr(r, "transport", None) if r is not None else None
        name = getattr(tr, "name", "?") if tr is not None else "?"
        self.s_conn.setText(f"Connected: {name}" if connected and r else "Disconnected")
        self._update_k_label()
        if not connected:
            self.s_rate.setText("")
            self.s_fps.setText("")

    def closeEvent(self, ev):
        if self.tutorial is not None:
            self.tutorial.close()
        self.conn.disconnect()
        super().closeEvent(ev)


class EscFilter(QtCore.QObject):
    """Esc tuşunu hangi pencere/diyalog odakta olursa olsun yakalar (olayı tüketmez)."""

    def __init__(self, callback):
        super().__init__()
        self.callback = callback
        self._last = 0.0

    def eventFilter(self, obj, ev):
        if ev.type() == QtCore.QEvent.KeyPress and ev.key() == QtCore.Qt.Key_Escape and not ev.isAutoRepeat():
            now = time.monotonic()
            if now - self._last > 0.3:      # olay ebeveynlere yayılırken birden çok kez görülür
                self._last = now
                self.callback()
        return False
