"""Kullanıcının arayüzden kendi özel grafiğini oluşturması için pencere (X, Sol Y, Sağ Y)."""

from __future__ import annotations

from PyQt5 import QtGui, QtWidgets

from .plot_registry import (
    CUSTOM_COLORS,
    CUSTOM_PLOT_TEMPLATES,
    SIGNAL_CATALOG,
    SIGNAL_MAP,
    CustomPlotConfig,
    default_custom_name,
)


def _color_icon(hex_color: str) -> QtGui.QIcon:
    pm = QtGui.QPixmap(14, 14)
    pm.fill(QtGui.QColor(hex_color))
    return QtGui.QIcon(pm)


class CustomPlotDialog(QtWidgets.QDialog):
    """Tek eksenli, çift Y eksenli veya X–Y (faz/ilişki) özel grafik oluşturma penceresi."""

    def __init__(self, existing_ids: set[str] | None = None, tab_name: str = "live", parent=None):
        super().__init__(parent)
        self.setWindowTitle("Create Custom Plot")
        self.resize(470, 340)
        self._existing_ids = set(existing_ids or ())
        self._tab_name = tab_name
        self._auto_title = True

        lay = QtWidgets.QVBoxLayout(self)

        form = QtWidgets.QFormLayout()
        # Preset templates (one-click fill)
        self.tpl_cb = QtWidgets.QComboBox()
        self.tpl_cb.addItem("— Custom selection —", None)
        for tpl in CUSTOM_PLOT_TEMPLATES:
            self.tpl_cb.addItem(tpl[0], tpl)
        form.addRow("Preset template:", self.tpl_cb)

        # X axis
        self.x_cb = QtWidgets.QComboBox()
        for sig in SIGNAL_CATALOG:
            self.x_cb.addItem(sig.label, sig.key)
        self.x_cb.setCurrentIndex(0)  # Time t [s]
        form.addRow("X axis:", self.x_cb)

        # Left Y axis (curve 1) + color
        y1_row = QtWidgets.QHBoxLayout()
        self.y1_cb = QtWidgets.QComboBox()
        for sig in SIGNAL_CATALOG:
            if sig.key != "t":
                self.y1_cb.addItem(sig.label, sig.key)
        self.y1_cb.setCurrentIndex(self.y1_cb.findData("u"))
        self.y1_color = self._make_color_combo("#c0392b")
        y1_row.addWidget(self.y1_cb, 1)
        y1_row.addWidget(self.y1_color)
        form.addRow("Left Y axis (curve 1):", y1_row)

        # Right Y axis (optional curve 2) + color
        y2_row = QtWidgets.QHBoxLayout()
        self.y2_cb = QtWidgets.QComboBox()
        self.y2_cb.addItem("— None (single axis) —", "")
        for sig in SIGNAL_CATALOG:
            if sig.key != "t":
                self.y2_cb.addItem(sig.label, sig.key)
        self.y2_color = self._make_color_combo("#2980b9")
        self.y2_color.setEnabled(False)
        y2_row.addWidget(self.y2_cb, 1)
        y2_row.addWidget(self.y2_color)
        form.addRow("Right Y axis (curve 2):", y2_row)

        # Title
        self.name_edit = QtWidgets.QLineEdit()
        self.name_edit.setPlaceholderText("Leave blank for automatic title")
        form.addRow("Plot title:", self.name_edit)

        self.all_tabs_cb = QtWidgets.QCheckBox("Add to all tabs and save (Live, Analysis, Playback)")
        self.all_tabs_cb.setChecked(True)
        form.addRow(self.all_tabs_cb)
        lay.addLayout(form)

        self.preview_lbl = QtWidgets.QLabel("")
        self.preview_lbl.setWordWrap(True)
        self.preview_lbl.setStyleSheet(
            "color:#1b4f72;background:#ebf5fb;border:1px solid #aed6f1;border-radius:4px;padding:6px 8px;font-size:11px;"
        )
        lay.addWidget(self.preview_lbl)

        btns = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        btns.button(QtWidgets.QDialogButtonBox.Ok).setText("Add Plot")
        btns.button(QtWidgets.QDialogButtonBox.Cancel).setText("Cancel")
        lay.addWidget(btns)

        self.tpl_cb.currentIndexChanged.connect(self._on_template)
        self.x_cb.currentIndexChanged.connect(self._sync_preview)
        self.y1_cb.currentIndexChanged.connect(self._on_y1_changed)
        self.y2_cb.currentIndexChanged.connect(self._on_y2_changed)
        self.name_edit.textEdited.connect(self._on_name_edited)
        btns.accepted.connect(self._on_accept)
        btns.rejected.connect(self.reject)
        self._sync_preview()

    def _make_color_combo(self, default_hex: str) -> QtWidgets.QComboBox:
        cb = QtWidgets.QComboBox()
        cb.setFixedWidth(105)
        for cname, chex in CUSTOM_COLORS:
            cb.addItem(_color_icon(chex), cname, chex)
        idx = cb.findData(default_hex)
        if idx >= 0:
            cb.setCurrentIndex(idx)
        return cb

    def _set_color(self, cb: QtWidgets.QComboBox, chex: str) -> None:
        idx = cb.findData(chex)
        if idx >= 0:
            cb.setCurrentIndex(idx)

    def _on_template(self, _idx: int) -> None:
        tpl = self.tpl_cb.currentData()
        if tpl is None:
            return
        title, xk, y1k, y2k, c1, c2 = tpl
        self.x_cb.setCurrentIndex(max(0, self.x_cb.findData(xk)))
        self.y1_cb.setCurrentIndex(max(0, self.y1_cb.findData(y1k)))
        self.y2_cb.setCurrentIndex(max(0, self.y2_cb.findData(y2k)))
        if c1:
            self._set_color(self.y1_color, c1)
        if c2:
            self._set_color(self.y2_color, c2)
        self._auto_title = False
        self.name_edit.setText(title)
        self._sync_preview()

    def _on_y1_changed(self, _idx: int) -> None:
        key = self.y1_cb.currentData()
        if key in SIGNAL_MAP:
            self._set_color(self.y1_color, SIGNAL_MAP[key].color)
        self._sync_preview()

    def _on_y2_changed(self, _idx: int) -> None:
        key = self.y2_cb.currentData()
        self.y2_color.setEnabled(bool(key))
        if key in SIGNAL_MAP:
            c2 = SIGNAL_MAP[key].color
            if c2 == self.y1_color.currentData():
                c2 = "#e67e22" if c2 != "#e67e22" else "#16a085"
            self._set_color(self.y2_color, c2)
        self._sync_preview()

    def _on_name_edited(self, text: str) -> None:
        self._auto_title = not text.strip()

    def _sync_preview(self) -> None:
        xk = self.x_cb.currentData()
        y1k = self.y1_cb.currentData()
        y2k = self.y2_cb.currentData() or ""
        if self._auto_title and xk and y1k:
            self.name_edit.setText(default_custom_name(xk, y1k, y2k))
        sx = SIGNAL_MAP[xk]
        s1 = SIGNAL_MAP[y1k]
        if xk == "t":
            if y2k:
                s2 = SIGNAL_MAP[y2k]
                msg = (f"<b>Type:</b> Time series (dual Y axis) · Left: {s1.label} · Right: {s2.label}. "
                       "Shares synchronized X axis and time cursor with other time-series plots.")
            else:
                msg = (f"<b>Type:</b> Time series (single Y axis) · {s1.label}. "
                       "Shares synchronized X axis and time cursor with other time-series plots.")
        else:
            if y2k:
                s2 = SIGNAL_MAP[y2k]
                msg = (f"<b>Type:</b> X–Y relation (dual Y axis) · X: {sx.label} · Left: {s1.label} · Right: {s2.label}. "
                       "Independent phase/relation plot; does not affect the time axis.")
            else:
                msg = (f"<b>Type:</b> X–Y phase/relation plot · X: {sx.label} · Y: {s1.label}. "
                       "Independent axes; does not affect the time axis.")
        self.preview_lbl.setText(msg)

    def _on_accept(self) -> None:
        xk = self.x_cb.currentData()
        y1k = self.y1_cb.currentData()
        y2k = self.y2_cb.currentData() or ""
        if xk == y1k:
            QtWidgets.QMessageBox.warning(self, "Invalid selection", "X axis and Left Y axis cannot be the same signal.")
            return
        if y2k and y2k == y1k:
            QtWidgets.QMessageBox.warning(self, "Invalid selection", "Choose different signals for Left Y and Right Y axes.")
            return
        self.accept()

    def _next_id(self) -> str:
        n = 1
        while f"custom_{n}" in self._existing_ids:
            n += 1
        return f"custom_{n}"

    def result_config(self) -> tuple[CustomPlotConfig, bool]:
        xk = self.x_cb.currentData()
        y1k = self.y1_cb.currentData()
        y2k = self.y2_cb.currentData() or ""
        name = self.name_edit.text().strip() or default_custom_name(xk, y1k, y2k)
        all_tabs = self.all_tabs_cb.isChecked()
        tabs = ("live", "analysis", "playback") if all_tabs else (self._tab_name,)
        cfg = CustomPlotConfig(
            id=self._next_id(),
            name=name,
            x_key=xk,
            y1_key=y1k,
            y2_key=y2k,
            y1_color=self.y1_color.currentData() or "",
            y2_color=(self.y2_color.currentData() or "") if y2k else "",
            tabs=tabs,
        )
        return cfg, all_tabs
