"""Genişletilebilir grafik kayıt defteri ve dinamik grafik yığını (PlotStack).

Tüm grafik sekmeleri (Canlı İzleme, Analiz ve Simülasyon, Kayıt Oynatma) grafiklerini bu
modüldeki deklaratif tanımlardan (`PlotSpec`) üretir. Kullanıcı istediği grafiği çalışma
sırasında (denge öncesi, denge sırasında, dondurulmuşken ya da simülasyon/kayıt sonrası)
ekleyip çıkarabilir; gizli grafikler çizim döngüsünde CPU harcamaz.

Yeni bir grafik türü eklemek için örnek::

    from gui.plot_registry import PlotSpec, SeriesSpec, register_plot

    register_plot(PlotSpec(
        id="power",
        name="Mekanik güç (u·ẋ)",
        title="Yaklaşık giriş·hız çarpımı",
        left_label="u·ẋ",
        series=(SeriesSpec("p", label="u·ẋ", color="#8e44ad"),),
        default_visible=False,
        update=lambda panel, f: panel.set_curve("p", f.t, f.u * f.dx),
    ))
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any, Callable

import numpy as np
import pyqtgraph as pg
from PyQt5 import QtCore, QtWidgets

from .widgets import setup_mode_axis


@dataclass
class PlotFrame:
    """Tüm sekmelerin grafiklere aktardığı ortak veri paketi.

    `sim` yalnız Kayıt Oynatma sekmesinde doludur (kayıt ile karşılaştırma eğrileri için).
    İleride eklenecek özel grafikler ek dizileri `extra` sözlüğünden okuyabilir.
    """
    t: np.ndarray
    x: np.ndarray
    dx: np.ndarray
    th: np.ndarray                         # [rad]
    dth: np.ndarray                        # [rad/s]
    u: np.ndarray
    mode: np.ndarray                       # sayısal mod kodları (MODE_CODES)
    params: Any                            # PendulumParams
    gy: np.ndarray | None = None           # MPU6050 jiroskop θ̇ [rad/s]
    t_raw: np.ndarray | None = None        # ham zaman (Canlı İzleme'de AS5600 türevi için)
    sim: PlotFrame | None = None           # Kayıt Oynatma'da karşılaştırma simülasyonu
    is_live: bool = False
    extra: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class SeriesSpec:
    """Bir grafik içindeki tek bir eğri tanımı."""
    key: str
    label: str = ""
    color: str = "#2980b9"
    width: float = 2.0
    style: QtCore.Qt.PenStyle = QtCore.Qt.SolidLine
    axis: str = "left"                     # "left" | "right" (çift Y eksenli grafikler)
    step_mode: str | None = None           # ör. "left" (kesikli mod grafiği)
    downsample: bool = True                # canlı modda peak seyreltme kullanılsın mı


@dataclass
class PlotSpec:
    """Tek bir grafik türünün deklaratif tanımı."""
    id: str
    name: str                              # "Grafikler" menüsünde görünen ad
    title: str
    left_label: str = ""
    left_color: str | None = None
    right_label: str = ""                  # doluysa sağ Y ekseni (çift eksen) kurulur
    right_color: str | None = None
    series: tuple[SeriesSpec, ...] = ()
    default_visible: bool = True
    auto_visibility: bool = False          # True: veri koşuluna göre otomatik aç/kapa (ör. MPU6050)
    show_legend: bool = False
    tooltip: str = ""
    tabs: tuple[str, ...] = ("live", "analysis", "playback")
    is_time_series: bool = True            # False: XLink ve zaman imlecine katılmaz (ör. faz portresi)
    x_label: str = ""                      # yalnız is_time_series=False iken alt eksen etiketi
    setup: Callable[[PlotPanel], None] | None = None
    update: Callable[[PlotPanel, PlotFrame], None] | None = None
    available: Callable[[PlotFrame], bool] | None = None


class PlotPanel:
    """Bir `PlotSpec`'in canlı PyQtGraph karşılığı (PlotItem + isteğe bağlı sağ ViewBox + eğriler)."""

    def __init__(self, spec: PlotSpec, *, live_mode: bool = False, with_cursor: bool = False):
        self.spec = spec
        self.live_mode = live_mode
        self.visible = False
        self.plot = pg.PlotItem(title=spec.title)
        self.plot.showGrid(x=True, y=True, alpha=0.25)
        if live_mode:
            if spec.is_time_series:
                self.plot.setClipToView(True)
                self.plot.setDownsampling(auto=True, mode="peak")
            self.plot.enableAutoRange(axis="y")
        if spec.left_label:
            kw = {"color": spec.left_color} if spec.left_color else {}
            self.plot.setLabel("left", spec.left_label, **kw)
        if spec.left_color:
            ax_l = self.plot.getAxis("left")
            ax_l.setPen(pg.mkPen(spec.left_color))
            ax_l.setTextPen(pg.mkPen(spec.left_color))
        if not spec.is_time_series and spec.x_label:
            self.plot.setLabel("bottom", spec.x_label)

        self.legend = self.plot.addLegend(offset=(8, 5)) if spec.show_legend else None
        self.right_vb: pg.ViewBox | None = None
        if spec.right_label:
            self.right_vb = pg.ViewBox()
            self.right_vb.setMenuEnabled(False)
            self.right_vb.setMouseEnabled(x=False, y=False)
            self.right_vb.setZValue(-10)
            self.right_vb.enableAutoRange(axis="y")
            self.plot.showAxis("right")
            ax_r = self.plot.getAxis("right")
            kw = {"color": spec.right_color} if spec.right_color else {}
            ax_r.setLabel(spec.right_label, **kw)
            if spec.right_color:
                ax_r.setPen(pg.mkPen(spec.right_color))
                ax_r.setTextPen(pg.mkPen(spec.right_color))
            ax_r.linkToView(self.right_vb)
            self.plot.vb.sigResized.connect(self.sync_right_axis)
            self.plot.autoBtn.clicked.connect(lambda *_args: self.right_vb.enableAutoRange(axis="y"))

        self.curves: dict[str, pg.PlotDataItem] = {}
        for s in spec.series:
            pen = pg.mkPen(s.color, width=s.width, style=s.style)
            kw: dict[str, Any] = {"pen": pen}
            if s.label:
                kw["name"] = s.label
            if s.step_mode:
                kw["stepMode"] = s.step_mode
            if s.axis == "right" and self.right_vb is not None:
                curve = pg.PlotDataItem(**kw)
                if live_mode and spec.is_time_series:
                    curve.setClipToView(True)
                    if s.downsample:
                        curve.setDownsampling(auto=True, method="peak")
                self.right_vb.addItem(curve)
                if self.legend is not None and s.label:
                    self.legend.addItem(curve, s.label)
            else:
                curve = self.plot.plot(**kw)
                if not s.downsample:
                    curve.setDownsampling(ds=1, auto=False)
            self.curves[s.key] = curve

        self.cursor: pg.InfiniteLine | None = None
        if with_cursor and spec.is_time_series:
            self.cursor = pg.InfiniteLine(angle=90, pen=pg.mkPen("#f39c12"))
            self.plot.addItem(self.cursor)

        self.extras: dict[str, Any] = {}
        if spec.setup is not None:
            spec.setup(self)

    def attach_scene(self, scene) -> None:
        if self.right_vb is not None and self.right_vb.scene() is not scene:
            scene.addItem(self.right_vb)

    def detach_scene(self) -> None:
        if self.right_vb is not None and self.right_vb.scene() is not None:
            self.right_vb.scene().removeItem(self.right_vb)

    def sync_right_axis(self) -> None:
        if self.right_vb is None or not self.visible:
            return
        rect = self.plot.vb.sceneBoundingRect()
        if rect.width() > 0 and rect.height() > 0:
            self.right_vb.setGeometry(rect)

    def set_curve(self, key: str, x, y) -> None:
        curve = self.curves.get(key)
        if curve is not None:
            curve.setData(x, y)

    def clear_curves(self) -> None:
        for curve in self.curves.values():
            curve.setData([], [])


class PlotStack(QtWidgets.QWidget):
    """Birden çok `PlotSpec`'i tek bir üst araç çubuğu ("Grafikler ▾") ve `GraphicsLayoutWidget` ile yönetir."""

    visibility_changed = QtCore.pyqtSignal(str, bool)
    custom_plot_created = QtCore.pyqtSignal(object, bool)   # (CustomPlotConfig, apply_all_tabs)
    custom_plot_removed = QtCore.pyqtSignal(str)            # plot_id

    def __init__(
        self,
        specs: list[PlotSpec],
        *,
        x_label: str = "t [s]",
        live_mode: bool = False,
        with_cursor: bool = False,
        tab_name: str = "live",
        presets: list[tuple[str, set[str]]] | None = None,
        parent=None,
    ):
        super().__init__(parent)
        self._x_label = x_label
        self._live_mode = live_mode
        self._with_cursor = with_cursor
        self._tab_name = tab_name
        self._specs: dict[str, PlotSpec] = {}
        self._order: list[str] = []
        self._panels: dict[str, PlotPanel] = {}
        self._actions: dict[str, QtWidgets.QAction] = {}
        self._custom_configs: dict[str, CustomPlotConfig] = {}
        self._extra_used_ids: Callable[[], set[str]] | None = None
        self._user_overrides: set[str] = set()
        self._last_frame: PlotFrame | None = None
        self._last_xrange: tuple[float, float, float] | None = None
        self._last_cursor_t: float | None = None
        self._empty_lbl = pg.LabelItem(
            "No plots selected — choose plots from the 'Plots' menu above.",
            color="#7f8c8d",
        )
        self._empty_added = False
        self._presets = presets if presets is not None else [
            ("Essentials (θ, x, Velocity)", {"theta", "x", "velocity"}),
            ("All Time-Series Plots", {"theta", "x", "velocity", "u", "energy", "mode"}),
        ]

        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(2)

        # ---- top bar: Plots menu + quick hint
        bar = QtWidgets.QHBoxLayout()
        bar.setContentsMargins(2, 0, 2, 0)
        self.menu_btn = QtWidgets.QToolButton()
        self.menu_btn.setPopupMode(QtWidgets.QToolButton.InstantPopup)
        self.menu_btn.setToolButtonStyle(QtCore.Qt.ToolButtonTextOnly)
        self.menu = QtWidgets.QMenu(self.menu_btn)
        self.menu_btn.setMenu(self.menu)
        self.menu_btn.setToolTip(
            "Safely toggle plots on/off even mid-run (before/after balance or while frozen). "
            "Hidden plots consume zero CPU; CSV recording still captures every channel."
        )
        bar.addWidget(self.menu_btn)
        self.status_hint = QtWidgets.QLabel("")
        self.status_hint.setStyleSheet("color:#5d6d7e;font-size:11px;")
        bar.addWidget(self.status_hint, 1)
        lay.addLayout(bar)

        self.glw = pg.GraphicsLayoutWidget()
        lay.addWidget(self.glw, 1)

        # Fixed bottom actions: Add/Remove custom plot + presets
        self._menu_sep = self.menu.addSeparator()
        self.add_custom_act = self.menu.addAction("＋ Add Custom Plot…")
        self.add_custom_act.setToolTip("Choose X, Left Y, and optional Right Y signals to create a new plot")
        self.add_custom_act.triggered.connect(self.open_custom_plot_dialog)
        self.remove_custom_menu = self.menu.addMenu("✕ Remove Custom Plot")
        self.remove_custom_menu.menuAction().setVisible(False)
        self._preset_sep = self.menu.addSeparator()
        self._preset_actions: list[QtWidgets.QAction] = []
        for label, ids in self._presets:
            act = self.menu.addAction(label)
            act.triggered.connect(lambda _chk=False, s=ids: self.apply_preset(s))
            self._preset_actions.append(act)
        self._reset_act = self.menu.addAction("Reset to Defaults")
        self._reset_act.triggered.connect(self.reset_defaults)

        for spec in specs:
            self.add_plot(spec, _relayout_now=False)
        self._relayout()

    # ------------------------------------------------------------ dış API
    @property
    def specs(self) -> list[PlotSpec]:
        return [self._specs[pid] for pid in self._order]

    @property
    def panels(self) -> dict[str, PlotPanel]:
        return self._panels

    @property
    def cursors(self) -> list[pg.InfiniteLine]:
        """Zaman serisi grafiklerindeki imleç çizgileri (tüm zaman serileri, sırayla)."""
        return [self._panels[pid].cursor for pid in self._order if self._panels[pid].cursor is not None]

    def panel(self, plot_id: str) -> PlotPanel:
        return self._panels[plot_id]

    def visible_ids(self) -> list[str]:
        return [pid for pid in self._order if self._panels[pid].visible]

    def is_visible(self, plot_id: str) -> bool:
        return self._panels[plot_id].visible

    def add_plot(self, spec: PlotSpec, index: int | None = None, *, _relayout_now: bool = True) -> PlotPanel:
        """Çalışma anında ya da başlangıçta yeni bir grafik türü ekler."""
        if spec.id in self._specs:
            raise ValueError(f"Plot ID already registered: {spec.id}")
        panel = PlotPanel(spec, live_mode=self._live_mode, with_cursor=self._with_cursor)
        panel.attach_scene(self.glw.scene())
        panel.visible = bool(spec.default_visible)
        panel.plot.setVisible(panel.visible)
        if panel.right_vb is not None:
            panel.right_vb.setVisible(panel.visible)

        self._specs[spec.id] = spec
        self._panels[spec.id] = panel
        if index is None or index >= len(self._order):
            self._order.append(spec.id)
            before_act = self._menu_sep
        else:
            pos = max(0, index)
            self._order.insert(pos, spec.id)
            before_act = self._actions[self._order[pos + 1]] if pos + 1 < len(self._order) else self._menu_sep

        act = QtWidgets.QAction(spec.name, self.menu)
        act.setCheckable(True)
        act.setChecked(panel.visible)
        if spec.tooltip:
            act.setToolTip(spec.tooltip)
            act.setStatusTip(spec.tooltip)
        act.toggled.connect(lambda checked, pid=spec.id: self._on_action_toggled(pid, checked))
        self.menu.insertAction(before_act, act)
        self._actions[spec.id] = act

        if _relayout_now:
            self._relayout()
            if panel.visible:
                self._redraw_panel(spec.id)
        return panel

    def remove_plot(self, plot_id: str) -> None:
        """Kayıtlı bir grafiği panelden ve menüden temiz biçimde kaldırır."""
        if plot_id not in self._specs:
            return
        panel = self._panels.pop(plot_id)
        self._specs.pop(plot_id)
        self._order.remove(plot_id)
        self._custom_configs.pop(plot_id, None)
        self._user_overrides.discard(plot_id)
        act = self._actions.pop(plot_id)
        self.menu.removeAction(act)
        act.deleteLater()
        panel.plot.setXLink(None)
        if panel.right_vb is not None:
            panel.right_vb.setXLink(None)
        if panel.plot in self.glw.ci.items:
            self.glw.removeItem(panel.plot)
        panel.detach_scene()
        self._rebuild_remove_custom_menu()
        self._relayout()

    def add_custom_plot(self, cfg: CustomPlotConfig, *, emit: bool = False, apply_all_tabs: bool = True) -> PlotPanel:
        """Kullanıcının tanımladığı özel bir grafiği bu yığına ekler (gerekirse benzersiz kimlik verir)."""
        pid = cfg.id
        if pid in self._specs:
            # Aynı kimlik varsa üzerine yazmak yerine varsa atla (emit=False senkronunda tekrar ekleme olmaz)
            if not emit:
                return self._panels[pid]
            n = 1
            while f"{pid}_{n}" in self._specs:
                n += 1
            cfg = CustomPlotConfig(
                id=f"{pid}_{n}", name=cfg.name, x_key=cfg.x_key, y1_key=cfg.y1_key,
                y2_key=cfg.y2_key, y1_color=cfg.y1_color, y2_color=cfg.y2_color, tabs=cfg.tabs,
            )
        spec = build_custom_plot_spec(cfg, playback=(self._tab_name == "playback"))
        panel = self.add_plot(spec)
        self._custom_configs[cfg.id] = cfg
        self._rebuild_remove_custom_menu()
        if emit:
            self.custom_plot_created.emit(cfg, apply_all_tabs)
        return panel

    def remove_custom_plot(self, plot_id: str, *, emit: bool = True) -> None:
        if plot_id not in self._custom_configs:
            return
        self.remove_plot(plot_id)
        if emit:
            self.custom_plot_removed.emit(plot_id)

    def clear_custom_plots(self, *, emit: bool = True) -> None:
        for pid in list(self._custom_configs):
            self.remove_custom_plot(pid, emit=emit)

    def open_custom_plot_dialog(self) -> CustomPlotConfig | None:
        """Özel grafik oluşturma penceresini açar ve onaylanırsa grafiği ekler."""
        from .custom_plot_dialog import CustomPlotDialog
        used = set(self._specs)
        if self._extra_used_ids is not None:
            used |= self._extra_used_ids()
        dlg = CustomPlotDialog(existing_ids=used, tab_name=self._tab_name, parent=self)
        if dlg.exec_() != QtWidgets.QDialog.Accepted:
            return None
        cfg, all_tabs = dlg.result_config()
        self.add_custom_plot(cfg, emit=True, apply_all_tabs=all_tabs)
        return cfg

    def _rebuild_remove_custom_menu(self) -> None:
        self.remove_custom_menu.clear()
        if not self._custom_configs:
            self.remove_custom_menu.menuAction().setVisible(False)
            return
        self.remove_custom_menu.menuAction().setVisible(True)
        for pid, cfg in self._custom_configs.items():
            act = self.remove_custom_menu.addAction(f"Remove: {cfg.name}")
            act.triggered.connect(lambda _c=False, p=pid: self.remove_custom_plot(p, emit=True))
        self.remove_custom_menu.addSeparator()
        all_act = self.remove_custom_menu.addAction("Remove All Custom Plots")
        all_act.triggered.connect(lambda _c=False: self.clear_custom_plots(emit=True))

    def set_visible(self, plot_id: str, visible: bool, *, user: bool = True) -> None:
        """Bir grafiği açar veya kapatır. Yeni açılan grafik son veriden anında çizilir."""
        if plot_id not in self._panels:
            return
        if user:
            self._user_overrides.add(plot_id)
        panel = self._panels[plot_id]
        changed = panel.visible != bool(visible)
        panel.visible = bool(visible)
        act = self._actions[plot_id]
        if act.isChecked() != panel.visible:
            act.blockSignals(True)
            act.setChecked(panel.visible)
            act.blockSignals(False)
        if not changed:
            return
        self._relayout()
        if panel.visible:
            self._redraw_panel(plot_id)
        self.visibility_changed.emit(plot_id, panel.visible)

    def toggle(self, plot_id: str) -> bool:
        new_state = not self.is_visible(plot_id)
        self.set_visible(plot_id, new_state, user=True)
        return new_state

    def apply_preset(self, ids: set[str]) -> None:
        for pid in self._order:
            self.set_visible(pid, pid in ids, user=True)

    def reset_defaults(self) -> None:
        self._user_overrides.clear()
        for pid in self._order:
            spec = self._specs[pid]
            if spec.auto_visibility and self._last_frame is not None and spec.available is not None:
                vis = bool(spec.available(self._last_frame))
            else:
                vis = bool(spec.default_visible)
            self.set_visible(pid, vis, user=False)

    def update(self, frame: PlotFrame) -> None:
        """Görünür grafikleri yeni veriyle günceller; otomatik grafik koşullarını denetler."""
        self._last_frame = frame
        # 1. Otomatik görünürlüklü grafikler (ör. MPU6050): kullanıcı elle kilitlemediyse veriye göre aç/kapa
        for pid in self._order:
            spec = self._specs[pid]
            if spec.auto_visibility and pid not in self._user_overrides and spec.available is not None:
                want = bool(spec.available(frame))
                if want != self._panels[pid].visible:
                    self.set_visible(pid, want, user=False)
        # 2. Yalnız görünür grafikleri çiz (kapalı grafikler 0 CPU)
        for pid in self._order:
            panel = self._panels[pid]
            if panel.visible and self._specs[pid].update is not None:
                self._specs[pid].update(panel, frame)
                if not self._live_mode:
                    panel.plot.enableAutoRange(axis="y")
                    if panel.right_vb is not None:
                        panel.right_vb.enableAutoRange(axis="y")
        # 3. Simülasyon/Kayıt modunda (canlı değilken) tüm görünür zaman grafiklerini [t_min, t_max] aralığına oturt
        if not self._live_mode and len(frame.t) >= 2:
            t_lo = float(frame.t[0])
            t_hi = float(frame.t[-1])
            if frame.sim is not None and len(frame.sim.t) >= 2:
                t_lo = min(t_lo, float(frame.sim.t[0]))
                t_hi = max(t_hi, float(frame.sim.t[-1]))
            if t_hi > t_lo:
                self.set_x_range(t_lo, t_hi, padding=0.02)

    def set_x_range(self, lo: float, hi: float, *, padding: float = 0.0) -> None:
        """Tüm görünür zaman serisi grafiklerinin X eksenini günceller (θ gizli olsa bile)."""
        self._last_xrange = (lo, hi, padding)
        master = self._time_master()
        if master is not None:
            master.plot.setXRange(lo, hi, padding=padding)

    def set_cursor(self, t_val: float) -> None:
        """Tüm zaman imleçlerini verilen zamana taşır."""
        self._last_cursor_t = float(t_val)
        for c in self.cursors:
            c.setValue(t_val)

    # ------------------------------------------------------------ iç yardımcılar
    def _on_action_toggled(self, plot_id: str, checked: bool) -> None:
        self.set_visible(plot_id, checked, user=True)

    def _time_master(self) -> PlotPanel | None:
        for pid in self._order:
            panel = self._panels[pid]
            if panel.visible and self._specs[pid].is_time_series:
                return panel
        return None

    def _redraw_panel(self, plot_id: str) -> None:
        panel = self._panels[plot_id]
        spec = self._specs[plot_id]
        if self._last_frame is not None and spec.update is not None:
            spec.update(panel, self._last_frame)
        if self._live_mode and self._last_xrange is not None and spec.is_time_series:
            master = self._time_master()
            if master is not None:
                lo, hi, pad = self._last_xrange
                master.plot.setXRange(lo, hi, padding=pad)
        if self._last_cursor_t is not None and panel.cursor is not None:
            panel.cursor.setValue(self._last_cursor_t)
        panel.sync_right_axis()

    def _sync_all_right_vbs(self) -> None:
        for pid in self._order:
            self._panels[pid].sync_right_axis()

    def _relayout(self) -> None:
        # Canlı olmayan modda grafik aç/kapa sırasında kullanıcının mevcut X yakınlaştırmasını koru
        prev_xrange: tuple[float, float] | None = None
        if not self._live_mode and self._last_xrange is not None:
            prev_master = self._time_master()
            if prev_master is not None and prev_master.plot in self.glw.ci.items:
                xr = prev_master.plot.viewRange()[0]
                if len(xr) == 2 and xr[1] > xr[0]:
                    prev_xrange = (float(xr[0]), float(xr[1]))
        # Mevcut satırları temizle (gizli grafiklerde boşluk kalmasın)
        if self._empty_added:
            self.glw.removeItem(self._empty_lbl)
            self._empty_added = False
        for pid in self._order:
            p = self._panels[pid].plot
            if p in self.glw.ci.items:
                self.glw.removeItem(p)

        visible_panels: list[PlotPanel] = []
        visible_time: list[PlotPanel] = []
        for pid in self._order:
            panel = self._panels[pid]
            panel.plot.setVisible(panel.visible)
            if panel.right_vb is not None:
                panel.right_vb.setVisible(panel.visible)
            if panel.visible:
                visible_panels.append(panel)
                if self._specs[pid].is_time_series:
                    visible_time.append(panel)

        if not visible_panels:
            self.glw.addItem(self._empty_lbl, row=0, col=0)
            self._empty_added = True
        else:
            for row, panel in enumerate(visible_panels):
                self.glw.addItem(panel.plot, row=row, col=0)

        # Dinamik XLink: görünür ilk zaman grafiği master olur; sağ ViewBox'lar da tek adımla
        # doğrudan master'a bağlanır. Ayrıca tüm görünür zaman grafiklerinin sol/sağ eksen
        # genişlikleri eşitlenir: PyQtGraph XLink sahne piksellerini hizaladığı için sağ ekseni
        # olan grafik daha dar kalırsa canlı modda en güncel veriyi (t ≈ 0) sağdan kırpar.
        if visible_time:
            has_right = any(p.right_vb is not None for p in visible_time)
            left_w = 68
            right_w = 62 if has_right else 0
            master = visible_time[0].plot
            master.setXLink(None)
            if visible_time[0].right_vb is not None:
                visible_time[0].right_vb.setXLink(master)
            for p in visible_time[1:]:
                p.plot.setXLink(master)
                if p.right_vb is not None:
                    p.right_vb.setXLink(master)
            for p in visible_time:
                p.plot.getAxis("left").setWidth(left_w)
                if p.right_vb is not None:
                    p.plot.showAxis("right")
                    p.plot.getAxis("right").setWidth(right_w)
                elif has_right:
                    p.plot.showAxis("right")
                    ax_r = p.plot.getAxis("right")
                    ax_r.setStyle(showValues=False, tickLength=0)
                    ax_r.setPen(pg.mkPen(None))
                    ax_r.setWidth(right_w)
                else:
                    p.plot.hideAxis("right")
                p.plot.setLabel("bottom", self._x_label if p is visible_time[-1] else None)
            if self._live_mode and self._last_xrange is not None:
                lo, hi, pad = self._last_xrange
                master.setXRange(lo, hi, padding=pad)
            elif prev_xrange is not None:
                master.setXRange(prev_xrange[0], prev_xrange[1], padding=0)
            elif self._last_xrange is not None:
                lo, hi, pad = self._last_xrange
                master.setXRange(lo, hi, padding=pad)
            elif not self._live_mode:
                master.enableAutoRange(axis="x")
        # Zaman serisi olmayan ama çift eksenli özel grafiklerin sağ ekseni kendi grafiğine bağlı kalır
        for panel in visible_panels:
            if not panel.spec.is_time_series and panel.right_vb is not None:
                panel.right_vb.setXLink(panel.plot)
        # Gizli zaman grafiklerinin eski link/etiketini temizle
        for pid in self._order:
            panel = self._panels[pid]
            if not panel.visible and self._specs[pid].is_time_series:
                panel.plot.setXLink(None)
                if panel.right_vb is not None:
                    panel.right_vb.setXLink(None)
                panel.plot.setLabel("bottom", None)

        n_vis, n_tot = len(visible_panels), len(self._order)
        self.menu_btn.setText(f"Plots ({n_vis}/{n_tot}) ▾")
        names = ", ".join(self._specs[pid].name for pid in self._order if self._panels[pid].visible)
        self.status_hint.setText(names if names else "No plots selected")
        self._sync_all_right_vbs()
        QtCore.QTimer.singleShot(0, self._sync_all_right_vbs)


# ============================================================ yerleşik grafik tanımları

def _wrap_deg(th: np.ndarray) -> np.ndarray:
    return np.degrees(np.arctan2(np.sin(th), np.cos(th)))


def _energy_vec(p, th: np.ndarray, dth: np.ndarray) -> np.ndarray:
    return 0.5 * p.J * (dth ** 2) + p.m * p.g * p.l * (np.cos(th) - 1.0)


def _setup_theta_live(panel: PlotPanel) -> None:
    lines = [pg.InfiniteLine(angle=0, pen=pg.mkPen("#27ae60", style=QtCore.Qt.DashLine)) for _ in range(2)]
    for ln in lines:
        panel.plot.addItem(ln)
    panel.extras["catch_lines"] = lines


def _setup_x_live(panel: PlotPanel) -> None:
    lines = [pg.InfiniteLine(angle=0, pen=pg.mkPen("#c0392b", style=QtCore.Qt.DashLine)) for _ in range(2)]
    for ln in lines:
        panel.plot.addItem(ln)
    panel.extras["rail_lines"] = lines


def _setup_energy(panel: PlotPanel) -> None:
    panel.plot.addItem(pg.InfiniteLine(angle=0, pen=pg.mkPen("#27ae60", style=QtCore.Qt.DashLine)))


def _setup_mode(panel: PlotPanel) -> None:
    setup_mode_axis(panel.plot)


def _setup_velocity(panel: PlotPanel) -> None:
    # Sol eksende sıfır referansı (yön değişimi kolay okunsun)
    panel.plot.addItem(pg.InfiniteLine(angle=0, pen=pg.mkPen("#bdc3c7", style=QtCore.Qt.DotLine)))


def _update_theta_single(panel: PlotPanel, f: PlotFrame) -> None:
    y = np.degrees(f.th) if f.is_live else _wrap_deg(f.th)
    panel.set_curve("th", f.t, y)


def _update_theta_playback(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("rec", f.t, _wrap_deg(f.th))
    if f.sim is not None:
        panel.set_curve("sim", f.sim.t, _wrap_deg(f.sim.th))


def _update_x_single(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("x", f.t, f.x)


def _update_x_playback(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("rec", f.t, f.x)
    if f.sim is not None:
        panel.set_curve("sim", f.sim.t, f.sim.x)


def _update_velocity_single(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("dth", f.t, f.dth)
    panel.set_curve("dx", f.t, f.dx)


def _update_velocity_playback(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("rec_dth", f.t, f.dth)
    panel.set_curve("rec_dx", f.t, f.dx)
    if f.sim is not None:
        panel.set_curve("sim_dth", f.sim.t, f.sim.dth)
        panel.set_curve("sim_dx", f.sim.t, f.sim.dx)


def _update_u_single(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("u", f.t, f.u)


def _update_u_playback(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("rec", f.t, f.u)
    if f.sim is not None:
        panel.set_curve("sim", f.sim.t, f.sim.u)


def _update_energy_single(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("e", f.t, _energy_vec(f.params, f.th, f.dth))


def _update_energy_playback(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("rec", f.t, _energy_vec(f.params, f.th, f.dth))
    if f.sim is not None:
        panel.set_curve("sim", f.sim.t, _energy_vec(f.sim.params, f.sim.th, f.sim.dth))


def _update_mode_single(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("m", f.t, f.mode)


def _update_mode_playback(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("rec", f.t, f.mode)
    if f.sim is not None:
        panel.set_curve("sim", f.sim.t, f.sim.mode)


def _has_gyro(f: PlotFrame) -> bool:
    return f.gy is not None and bool(np.isfinite(f.gy).any())


def _update_gyro_live(panel: PlotPanel, f: PlotFrame) -> None:
    if not _has_gyro(f):
        panel.clear_curves()
        return
    tt = f.t_raw if f.t_raw is not None else f.t
    if len(tt) >= 2:
        d_th = np.diff(np.unwrap(f.th)) / np.maximum(np.diff(tt), 1e-6)
        panel.set_curve("diff", f.t[1:], d_th)
    panel.set_curve("gyro", f.t, f.gy)
    panel.set_curve("used", f.t, f.dth)


def _update_gyro_analysis(panel: PlotPanel, f: PlotFrame) -> None:
    if not _has_gyro(f):
        panel.clear_curves()
        return
    dth_diff = f.extra.get("dth_diff")
    dth_used = f.extra.get("dth_used")
    if dth_used is None:
        dth_used = f.dth
    if dth_diff is not None:
        panel.set_curve("diff", f.t, dth_diff)
    panel.set_curve("gyro", f.t, f.gy)
    panel.set_curve("used", f.t, dth_used)


def _update_gyro_playback(panel: PlotPanel, f: PlotFrame) -> None:
    if not _has_gyro(f):
        panel.clear_curves()
        return
    panel.set_curve("rec_w", f.t, f.dth)
    panel.set_curve("rec_gy", f.t, f.gy)
    if f.sim is not None:
        panel.set_curve("sim_w", f.sim.t, f.sim.dth)


def _update_phase_single(panel: PlotPanel, f: PlotFrame) -> None:
    th_deg = np.degrees(f.th) if f.is_live else _wrap_deg(f.th)
    panel.set_curve("phase", th_deg, f.dth)


def _update_phase_playback(panel: PlotPanel, f: PlotFrame) -> None:
    panel.set_curve("rec", _wrap_deg(f.th), f.dth)
    if f.sim is not None:
        panel.set_curve("sim", _wrap_deg(f.sim.th), f.sim.dth)


# Dışarıdan yeni grafik türleri eklemek için global genişletme listesi
_CUSTOM_SPECS: list[tuple[PlotSpec, int | None]] = []


def register_plot(spec: PlotSpec, index: int | None = None) -> None:
    """Yeni bir grafik türünü global kayıt defterine ekler (yeni açılan tüm sekmelerde görünür)."""
    unregister_plot(spec.id)
    _CUSTOM_SPECS.append((spec, index))


def unregister_plot(plot_id: str) -> None:
    """Önceden `register_plot` ile eklenmiş özel bir grafiği kayıttan siler."""
    _CUSTOM_SPECS[:] = [(s, idx) for s, idx in _CUSTOM_SPECS if s.id != plot_id]


def default_plot_specs(tab: str) -> list[PlotSpec]:
    """Verilen sekme ('live' | 'analysis' | 'playback') için yerleşik + özel grafik tanımlarını döner."""
    dash = QtCore.Qt.DashLine
    vel_tip = (
        "Angular velocity θ̇ (left axis, rad/s; + left) and cart linear velocity ẋ (right axis, m/s; + right) together. "
        "Near upright (|θ| < release) Kalman estimate is shown; at large angles filtered diff / gyro is used."
    )
    if tab == "live":
        specs = [
            PlotSpec(
                id="theta", name="Pendulum Angle θ [°]",
                title="Pendulum angle θ [°]  (0 = upright, + left)",
                series=(SeriesSpec("th", color="#2980b9", width=2.0),),
                setup=_setup_theta_live, update=_update_theta_single,
            ),
            PlotSpec(
                id="x", name="Cart Position x [m]",
                title="Cart position x [m]",
                series=(SeriesSpec("x", color="#16a085", width=2.0),),
                setup=_setup_x_live, update=_update_x_single,
            ),
            PlotSpec(
                id="velocity", name="Velocity (θ̇ & ẋ)",
                title="Velocities: angular θ̇ [rad/s] (left) & linear ẋ [m/s] (right)",
                left_label="θ̇ [rad/s]", left_color="#2980b9",
                right_label="ẋ [m/s]", right_color="#16a085",
                show_legend=True, tooltip=vel_tip,
                series=(
                    SeriesSpec("dth", label="θ̇ [rad/s] (left)", color="#2980b9", width=2.0, axis="left"),
                    SeriesSpec("dx", label="ẋ [m/s] (right)", color="#16a085", width=2.0, axis="right"),
                ),
                setup=_setup_velocity, update=_update_velocity_single,
            ),
            PlotSpec(
                id="u", name="Control Input u",
                title="Control input u",
                series=(SeriesSpec("u", color="#c0392b", width=1.5),),
                update=_update_u_single,
            ),
            PlotSpec(
                id="energy", name="Pendulum Energy E [J]",
                title="Pendulum energy E [J]  (0 = upright)",
                series=(SeriesSpec("e", color="#e67e22", width=1.8),),
                setup=_setup_energy, update=_update_energy_single,
            ),
            PlotSpec(
                id="mode", name="Controller Mode",
                title="Controller mode  (3 = swing-up, 4 = LQR)",
                series=(SeriesSpec("m", color="#8e44ad", width=2.0, step_mode="left", downsample=False),),
                setup=_setup_mode, update=_update_mode_single,
            ),
            PlotSpec(
                id="gyro", name="MPU6050 θ̇ Comparison",
                title="θ̇ [rad/s]: AS5600 diff (PC) / gyro / used",
                show_legend=True, default_visible=False, auto_visibility=True,
                series=(
                    SeriesSpec("diff", label="AS5600 diff", color="#95a5a6", width=1.0),
                    SeriesSpec("gyro", label="gyro", color="#e67e22", width=1.5),
                    SeriesSpec("used", label="used (dth)", color="#2980b9", width=2.0),
                ),
                update=_update_gyro_live, available=_has_gyro,
            ),
            PlotSpec(
                id="phase", name="Phase Portrait (θ – θ̇)",
                title="Phase portrait: θ [°] – θ̇ [rad/s]",
                left_label="θ̇ [rad/s]", x_label="θ [°]",
                is_time_series=False, default_visible=False,
                tooltip="Pendulum state-space trajectory (θ–θ̇). Independent of the time axis.",
                series=(SeriesSpec("phase", color="#34495e", width=1.6, downsample=False),),
                update=_update_phase_single,
            ),
        ]
    elif tab == "analysis":
        specs = [
            PlotSpec(
                id="theta", name="Pendulum Angle θ [°]", title="θ [°]",
                series=(SeriesSpec("th", color="#2980b9", width=2.0),),
                update=_update_theta_single,
            ),
            PlotSpec(
                id="x", name="Cart Position x [m]", title="x [m]",
                series=(SeriesSpec("x", color="#16a085", width=2.0),),
                update=_update_x_single,
            ),
            PlotSpec(
                id="velocity", name="Velocity (θ̇ & ẋ)",
                title="Velocities: θ̇ [rad/s] (left) & ẋ [m/s] (right)",
                left_label="θ̇ [rad/s]", left_color="#2980b9",
                right_label="ẋ [m/s]", right_color="#16a085",
                show_legend=True, tooltip=vel_tip,
                series=(
                    SeriesSpec("dth", label="θ̇ [rad/s] (left)", color="#2980b9", width=2.0, axis="left"),
                    SeriesSpec("dx", label="ẋ [m/s] (right)", color="#16a085", width=2.0, axis="right"),
                ),
                setup=_setup_velocity, update=_update_velocity_single,
            ),
            PlotSpec(
                id="u", name="Control Input u", title="u",
                series=(SeriesSpec("u", color="#c0392b", width=1.0),),
                update=_update_u_single,
            ),
            PlotSpec(
                id="energy", name="Pendulum Energy E [J]", title="Energy E [J]  (0 = upright)",
                series=(SeriesSpec("e", color="#e67e22", width=1.8),),
                setup=_setup_energy, update=_update_energy_single,
            ),
            PlotSpec(
                id="mode", name="Controller Mode", title="mode  (3 = swing-up, 4 = LQR, 5 = fault)",
                series=(SeriesSpec("m", color="#8e44ad", width=2.0, step_mode="left", downsample=False),),
                setup=_setup_mode, update=_update_mode_single,
            ),
            PlotSpec(
                id="gyro", name="MPU6050 θ̇ Comparison",
                title="θ̇ [rad/s]: AS5600 diff / gyro / used",
                show_legend=True, default_visible=False, auto_visibility=True,
                series=(
                    SeriesSpec("diff", label="AS5600 diff", color="#95a5a6", width=1.0),
                    SeriesSpec("gyro", label="gyro", color="#e67e22", width=1.5),
                    SeriesSpec("used", label="used", color="#2980b9", width=1.8),
                ),
                update=_update_gyro_analysis, available=_has_gyro,
            ),
            PlotSpec(
                id="phase", name="Phase Portrait (θ – θ̇)",
                title="Phase portrait: θ [°] – θ̇ [rad/s]",
                left_label="θ̇ [rad/s]", x_label="θ [°]",
                is_time_series=False, default_visible=False,
                tooltip="Pendulum state-space trajectory (θ–θ̇). Independent of the time axis.",
                series=(SeriesSpec("phase", color="#34495e", width=1.6, downsample=False),),
                update=_update_phase_single,
            ),
        ]
    elif tab == "playback":
        specs = [
            PlotSpec(
                id="theta", name="Pendulum Angle θ [°]",
                title="θ [°]  (solid: Recording, dashed: Simulation)",
                show_legend=True,
                series=(
                    SeriesSpec("rec", label="Recording", color="#2980b9", width=2.0),
                    SeriesSpec("sim", label="Simulation", color="#1b4f72", width=1.8, style=dash),
                ),
                update=_update_theta_playback,
            ),
            PlotSpec(
                id="x", name="Cart Position x [m]", title="x [m]",
                series=(
                    SeriesSpec("rec", color="#16a085", width=2.0),
                    SeriesSpec("sim", color="#0e6251", width=1.8, style=dash),
                ),
                update=_update_x_playback,
            ),
            PlotSpec(
                id="velocity", name="Velocity (θ̇ & ẋ)",
                title="Velocities: θ̇ [rad/s] (left) & ẋ [m/s] (right)  (solid: Rec, dashed: Sim)",
                left_label="θ̇ [rad/s]", left_color="#2980b9",
                right_label="ẋ [m/s]", right_color="#16a085",
                show_legend=True, tooltip=vel_tip,
                series=(
                    SeriesSpec("rec_dth", label="Rec θ̇ (left)", color="#2980b9", width=2.0, axis="left"),
                    SeriesSpec("sim_dth", label="Sim θ̇", color="#1b4f72", width=1.6, style=dash, axis="left"),
                    SeriesSpec("rec_dx", label="Rec ẋ (right)", color="#16a085", width=2.0, axis="right"),
                    SeriesSpec("sim_dx", label="Sim ẋ", color="#0e6251", width=1.6, style=dash, axis="right"),
                ),
                setup=_setup_velocity, update=_update_velocity_playback,
            ),
            PlotSpec(
                id="u", name="Control Input u", title="u",
                series=(
                    SeriesSpec("rec", color="#c0392b", width=1.5),
                    SeriesSpec("sim", color="#78281f", width=1.5, style=dash),
                ),
                update=_update_u_playback,
            ),
            PlotSpec(
                id="energy", name="Pendulum Energy E [J]", title="Energy E [J]  (0 = upright)",
                series=(
                    SeriesSpec("rec", color="#e67e22", width=1.8),
                    SeriesSpec("sim", color="#935116", width=1.6, style=dash),
                ),
                setup=_setup_energy, update=_update_energy_playback,
            ),
            PlotSpec(
                id="mode", name="Controller Mode", title="mode",
                series=(
                    SeriesSpec("rec", color="#8e44ad", width=2.0, step_mode="left", downsample=False),
                    SeriesSpec("sim", color="#4a235a", width=1.6, style=dash, step_mode="left", downsample=False),
                ),
                setup=_setup_mode, update=_update_mode_playback,
            ),
            PlotSpec(
                id="gyro", name="MPU6050 θ̇ Comparison",
                title="θ̇ [rad/s]  (rec: used / gyro; dashed: sim)",
                default_visible=False, auto_visibility=True,
                series=(
                    SeriesSpec("rec_w", color="#2980b9", width=1.8),
                    SeriesSpec("rec_gy", color="#e67e22", width=1.4),
                    SeriesSpec("sim_w", color="#1b4f72", width=1.6, style=dash),
                ),
                update=_update_gyro_playback, available=_has_gyro,
            ),
            PlotSpec(
                id="phase", name="Phase Portrait (θ – θ̇)",
                title="Phase portrait: θ [°] – θ̇ [rad/s]  (solid: Rec, dashed: Sim)",
                left_label="θ̇ [rad/s]", x_label="θ [°]",
                is_time_series=False, default_visible=False,
                tooltip="Pendulum state-space trajectory (θ–θ̇). Independent of the time axis.",
                series=(
                    SeriesSpec("rec", color="#34495e", width=1.8, downsample=False),
                    SeriesSpec("sim", color="#7f8c8d", width=1.5, style=dash, downsample=False),
                ),
                update=_update_phase_playback,
            ),
        ]
    else:
        raise ValueError(f"Bilinmeyen sekme: {tab!r}")

    for custom_spec, idx in _CUSTOM_SPECS:
        if tab in custom_spec.tabs:
            if idx is None or idx >= len(specs):
                specs.append(custom_spec)
            else:
                specs.insert(max(0, idx), custom_spec)
    return specs


# ============================================================ kullanıcı tanımlı özel grafikler

@dataclass(frozen=True)
class SignalDef:
    """Özel grafik oluşturucuda seçilebilen bir sinyal."""
    key: str
    name: str
    unit: str
    color: str
    extract: Callable[[PlotFrame], np.ndarray]

    @property
    def label(self) -> str:
        return f"{self.name} {self.unit}".strip()


def _sig_th_deg(f: PlotFrame) -> np.ndarray:
    return np.degrees(f.th) if f.is_live else _wrap_deg(f.th)


def _sig_gy(f: PlotFrame) -> np.ndarray:
    return f.gy if f.gy is not None else np.full(len(f.t), np.nan)


SIGNAL_CATALOG: tuple[SignalDef, ...] = (
    SignalDef("t", "Time t", "[s]", "#2c3e50", lambda f: f.t),
    SignalDef("th_deg", "Pendulum angle θ", "[°]", "#2980b9", _sig_th_deg),
    SignalDef("th_rad", "Pendulum angle θ (rad)", "[rad]", "#2471a3", lambda f: f.th),
    SignalDef("dth", "Angular velocity θ̇", "[rad/s]", "#2980b9", lambda f: f.dth),
    SignalDef("x", "Cart position x", "[m]", "#16a085", lambda f: f.x),
    SignalDef("dx", "Linear velocity ẋ", "[m/s]", "#16a085", lambda f: f.dx),
    SignalDef("u", "Control input u", "[V]", "#c0392b", lambda f: f.u),
    SignalDef("E", "Total energy E", "[J]", "#e67e22", lambda f: _energy_vec(f.params, f.th, f.dth)),
    SignalDef("E_kin", "Kinetic energy ½Jθ̇²", "[J]", "#d35400", lambda f: 0.5 * f.params.J * (f.dth ** 2)),
    SignalDef("E_pot", "Potential energy mgl(cosθ−1)", "[J]", "#27ae60",
              lambda f: f.params.m * f.params.g * f.params.l * (np.cos(f.th) - 1.0)),
    SignalDef("u_dx", "Input · velocity (u·ẋ)", "[V·m/s]", "#8e44ad", lambda f: f.u * f.dx),
    SignalDef("mode", "Controller mode", "", "#8e44ad", lambda f: f.mode),
    SignalDef("gy", "MPU6050 gyro θ̇", "[rad/s]", "#e67e22", _sig_gy),
)
SIGNAL_MAP: dict[str, SignalDef] = {s.key: s for s in SIGNAL_CATALOG}

# Color palette (custom plot dialog)
CUSTOM_COLORS: tuple[tuple[str, str], ...] = (
    ("Blue", "#2980b9"),
    ("Teal", "#16a085"),
    ("Red", "#c0392b"),
    ("Orange", "#e67e22"),
    ("Purple", "#8e44ad"),
    ("Navy", "#34495e"),
    ("Green", "#27ae60"),
    ("Crimson", "#922b21"),
)

# One-click custom plot templates: (display name, x_key, y1_key, y2_key, y1_color, y2_color)
CUSTOM_PLOT_TEMPLATES: tuple[tuple[str, str, str, str, str, str], ...] = (
    ("Kinetic & Potential Energy", "t", "E_kin", "E_pot", "#d35400", "#27ae60"),
    ("Cart Phase Portrait (x – ẋ)", "x", "dx", "", "#16a085", ""),
    ("Angle & Control Input (θ & u)", "t", "th_deg", "u", "#2980b9", "#c0392b"),
    ("Position & Angle (x & θ)", "t", "x", "th_deg", "#16a085", "#2980b9"),
    ("Angular Velocity & Control Input (θ̇ & u)", "t", "dth", "u", "#2980b9", "#c0392b"),
    ("Input · Velocity Product (u·ẋ)", "t", "u_dx", "", "#8e44ad", ""),
    ("Angle – Control Input Relation (θ – u)", "th_deg", "u", "", "#c0392b", ""),
)


@dataclass(frozen=True)
class CustomPlotConfig:
    """Kullanıcının arayüzden oluşturduğu özel grafik ayarı (JSON olarak saklanabilir)."""
    id: str
    name: str
    x_key: str = "t"
    y1_key: str = "u"
    y2_key: str = ""
    y1_color: str = ""
    y2_color: str = ""
    tabs: tuple[str, ...] = ("live", "analysis", "playback")

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "x_key": self.x_key,
            "y1_key": self.y1_key,
            "y2_key": self.y2_key,
            "y1_color": self.y1_color,
            "y2_color": self.y2_color,
            "tabs": list(self.tabs),
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> CustomPlotConfig:
        x_key = str(d.get("x_key", "t"))
        y1_key = str(d.get("y1_key", ""))
        y2_key = str(d.get("y2_key", "") or "")
        if x_key not in SIGNAL_MAP or y1_key not in SIGNAL_MAP:
            raise ValueError(f"Invalid signal key: x={x_key!r}, y1={y1_key!r}")
        if y2_key and y2_key not in SIGNAL_MAP:
            raise ValueError(f"Invalid right Y signal: {y2_key!r}")
        pid = str(d.get("id", "")).strip()
        if not pid:
            raise ValueError("Custom plot ID cannot be empty")
        tabs_raw = d.get("tabs") or ("live", "analysis", "playback")
        tabs = tuple(t for t in tabs_raw if t in ("live", "analysis", "playback")) or ("live", "analysis", "playback")
        name = str(d.get("name", "")).strip() or default_custom_name(x_key, y1_key, y2_key)
        return cls(
            id=pid, name=name, x_key=x_key, y1_key=y1_key, y2_key=y2_key,
            y1_color=str(d.get("y1_color", "") or ""),
            y2_color=str(d.get("y2_color", "") or ""),
            tabs=tabs,
        )


def default_custom_name(x_key: str, y1_key: str, y2_key: str = "") -> str:
    s1 = SIGNAL_MAP[y1_key]
    if x_key == "t":
        if y2_key:
            s2 = SIGNAL_MAP[y2_key]
            return f"{s1.name} & {s2.name}"
        return s1.label
    sx = SIGNAL_MAP[x_key]
    if y2_key:
        s2 = SIGNAL_MAP[y2_key]
        return f"{sx.name} → {s1.name} & {s2.name}"
    return f"{sx.name} – {s1.name}"


def _contrast_color(primary: str, fallback: str) -> str:
    if fallback and fallback.lower() != primary.lower():
        return fallback
    return "#e67e22" if primary.lower() != "#e67e22" else "#16a085"


def _signal_label_for_params(sig: SignalDef, params) -> str:
    """`u` ve `u_dx` sinyallerinin birimini aktif input_mode'a (voltage/force/acceleration) uyarlar."""
    mode = getattr(params, "input_mode", "voltage")
    if sig.key == "u":
        unit = {"voltage": "[V]", "force": "[N]", "acceleration": "[m/s²]"}.get(mode, "[V]")
        return f"{sig.name} {unit}"
    if sig.key == "u_dx":
        unit = {"voltage": "[V·m/s]", "force": "[W]", "acceleration": "[m²/s³]"}.get(mode, "[V·m/s]")
        return f"{sig.name} {unit}"
    return sig.label


def _sync_custom_units(panel: PlotPanel, params, sx: SignalDef, s1: SignalDef, s2: SignalDef | None,
                       c1: str, c2: str) -> None:
    if s1.key in ("u", "u_dx"):
        kw = {"color": c1} if s2 is not None else {}
        panel.plot.setLabel("left", _signal_label_for_params(s1, params), **kw)
    if s2 is not None and s2.key in ("u", "u_dx"):
        panel.plot.getAxis("right").setLabel(_signal_label_for_params(s2, params), color=c2)
    if sx.key in ("u", "u_dx") and not panel.spec.is_time_series:
        panel.plot.setLabel("bottom", _signal_label_for_params(sx, params))


def build_custom_plot_spec(cfg: CustomPlotConfig, *, playback: bool = False) -> PlotSpec:
    """`CustomPlotConfig`'den tek/çift eksenli, zaman serisi veya X–Y `PlotSpec` üretir."""
    sx = SIGNAL_MAP[cfg.x_key]
    s1 = SIGNAL_MAP[cfg.y1_key]
    s2 = SIGNAL_MAP[cfg.y2_key] if cfg.y2_key else None
    is_time = cfg.x_key == "t"
    c1 = cfg.y1_color or s1.color
    c2 = _contrast_color(c1, cfg.y2_color or (s2.color if s2 else "")) if s2 else ""
    dash = QtCore.Qt.DashLine
    down = is_time and cfg.y1_key != "mode"
    step1 = "left" if (is_time and cfg.y1_key == "mode") else None
    step2 = "left" if (is_time and cfg.y2_key == "mode") else None

    if playback:
        series_list = [
            SeriesSpec("rec_y1", label=f"Rec {s1.name}" + (" (left)" if s2 else ""), color=c1, width=2.0,
                       axis="left", step_mode=step1, downsample=down),
            SeriesSpec("sim_y1", label=f"Sim {s1.name}", color=c1, width=1.4, style=dash,
                       axis="left", step_mode=step1, downsample=down),
        ]
        if s2 is not None:
            down2 = is_time and cfg.y2_key != "mode"
            series_list += [
                SeriesSpec("rec_y2", label=f"Rec {s2.name} (right)", color=c2, width=2.0,
                           axis="right", step_mode=step2, downsample=down2),
                SeriesSpec("sim_y2", label=f"Sim {s2.name}", color=c2, width=1.4, style=dash,
                           axis="right", step_mode=step2, downsample=down2),
            ]

        def _upd_pb(panel: PlotPanel, f: PlotFrame) -> None:
            _sync_custom_units(panel, f.params, sx, s1, s2, c1, c2)
            xv = sx.extract(f)
            panel.set_curve("rec_y1", xv, s1.extract(f))
            if s2 is not None:
                panel.set_curve("rec_y2", xv, s2.extract(f))
            if f.sim is not None:
                sxv = sx.extract(f.sim)
                panel.set_curve("sim_y1", sxv, s1.extract(f.sim))
                if s2 is not None:
                    panel.set_curve("sim_y2", sxv, s2.extract(f.sim))

        upd = _upd_pb
        title = f"{cfg.name}  (solid: Rec, dashed: Sim)"
    else:
        series_list = [
            SeriesSpec("y1", label=s1.label + (" (left)" if s2 else ""), color=c1, width=2.0,
                       axis="left", step_mode=step1, downsample=down),
        ]
        if s2 is not None:
            down2 = is_time and cfg.y2_key != "mode"
            series_list.append(
                SeriesSpec("y2", label=f"{s2.label} (right)", color=c2, width=2.0,
                           axis="right", step_mode=step2, downsample=down2)
            )

        def _upd_single(panel: PlotPanel, f: PlotFrame) -> None:
            _sync_custom_units(panel, f.params, sx, s1, s2, c1, c2)
            xv = sx.extract(f)
            panel.set_curve("y1", xv, s1.extract(f))
            if s2 is not None:
                panel.set_curve("y2", xv, s2.extract(f))

        upd = _upd_single
        title = cfg.name

    return PlotSpec(
        id=cfg.id,
        name=f"★ {cfg.name}",
        title=title,
        left_label=s1.label,
        left_color=c1 if s2 is not None else None,
        right_label=s2.label if s2 is not None else "",
        right_color=c2 if s2 is not None else None,
        series=tuple(series_list),
        default_visible=True,
        show_legend=(s2 is not None or playback),
        tooltip=f"Custom plot: X={sx.label}, Left Y={s1.label}" + (f", Right Y={s2.label}" if s2 else ""),
        tabs=cfg.tabs,
        is_time_series=is_time,
        x_label="" if is_time else sx.label,
        setup=_setup_velocity if s2 is not None else None,
        update=upd,
    )


def load_custom_plots(path: str | Path) -> list[CustomPlotConfig]:
    """Kaydedilmiş özel grafikleri JSON'dan okur; dosya yoksa veya bozuksa boş liste döner."""
    p = Path(path)
    if not p.exists():
        return []
    try:
        raw = json.loads(p.read_text(encoding="utf-8"))
        if not isinstance(raw, list):
            return []
        out: list[CustomPlotConfig] = []
        seen: set[str] = set()
        for item in raw:
            if not isinstance(item, dict):
                continue
            try:
                cfg = CustomPlotConfig.from_dict(item)
            except (ValueError, TypeError):
                continue
            if cfg.id not in seen:
                seen.add(cfg.id)
                out.append(cfg)
        return out
    except (OSError, ValueError, TypeError):
        return []


def save_custom_plots(path: str | Path, configs: list[CustomPlotConfig]) -> bool:
    """Özel grafikleri JSON dosyasına kaydeder; yazılamazsa False döner (uygulama çökmez)."""
    p = Path(path)
    try:
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps([c.to_dict() for c in configs], ensure_ascii=False, indent=2), encoding="utf-8")
        return True
    except OSError:
        return False
