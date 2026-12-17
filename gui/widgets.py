"""Ortak arayüz bileşenleri."""

from __future__ import annotations

import math
import sys
import traceback

import pyqtgraph as pg
from PyQt5 import QtGui, QtWidgets

def install_excepthook(app, log=None, log_path=None) -> None:
    """Bir buton/zamanlayıcı fonksiyonundaki yakalanmamış hata PyQt5 ≥ 5.5'te uygulamayı KAPATIR. Kapanınca
    bağlantı da kesilir ve cihaz (dengedeyse) bağlantı bekçisiyle motoru keser. Bunun yerine hatayı göster,
    uygulama açık kalsın.
    Aynı anda TEK pencere: pencere açıkken zamanlayıcılar (ör. 60 FPS'lik _tick) çalışmaya devam eder; her
    tetiklemedeki hata yeni bir pencere açsaydı pencereler iç içe birikir, Esc/DURDUR'a ulaşmak zorlaşırdı.
    Hiçbir hata kaybolmaz: hepsi stderr'e ve (log_path verilmişse) tam ayrıntısıyla dosyaya yazılır; pencere
    açıkken gelenler ayrıca log(metin) ile arayüzdeki log alanına tek satır düşer, pencere kapanınca da kaç
    hata daha olduğu özetlenir."""
    showing = [False]
    in_hook = [False]          # log/dosya yazarken yeni bir hata olursa sonsuz döngüye girme
    suppressed = [0]

    def note(msg: str) -> None:
        if log is not None:
            try:
                log(msg)
            except Exception:
                pass

    def to_file(text: str) -> None:
        if log_path is None:
            return
        try:
            from pathlib import Path
            import time
            path = Path(log_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            with open(path, "a", encoding="utf-8") as f:
                f.write(f"===== {time.strftime('%Y-%m-%d %H:%M:%S')}\n{text}\n")
        except Exception:
            pass

    def hook(exc_type, exc, tb):
        text = "".join(traceback.format_exception(exc_type, exc, tb))
        sys.stderr.write(text)
        if in_hook[0]:
            return
        in_hook[0] = True
        try:
            to_file(text)
            if showing[0]:
                suppressed[0] += 1
                note(f"!!! Error: {exc_type.__name__}: {exc}" + (f"  (details: {log_path})" if log_path else ""))
                return
        finally:
            in_hook[0] = False
        showing[0] = True
        suppressed[0] = 0
        note(f"!!! Error: {exc_type.__name__}: {exc}")
        try:
            where = f" Full tracebacks are saved to {log_path}." if log_path else ""
            box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Critical, "Unexpected error",
                                        f"{exc_type.__name__}: {exc}\n\nThe application remained open; the action was aborted. "
                                        f"Additional errors while this dialog is open are written to the log.{where}")
            box.setDetailedText(text)
            box.exec_()
        except Exception:                      # pencere de açılamazsa stderr/dosya/log'a yazılmış olur
            pass
        finally:
            showing[0] = False
            if suppressed[0]:
                note(f"!!! {suppressed[0]} additional error(s) occurred while the error dialog was open"
                     + (f"; details: {log_path}" if log_path else ""))
    sys.excepthook = hook


MODE_COLORS = {
    "IDLE": "#7f8c8d", "HOMING": "#8e44ad", "WAIT": "#2980b9",
    "SWING_UP": "#e67e22", "BALANCE": "#27ae60", "FAULT": "#c0392b", "FRICTION": "#16a085",
    "STEP": "#d35400",
}
MODE_TR = {
    "IDLE": "IDLE", "HOMING": "HOMING", "WAIT": "LIFT BY HAND",
    "SWING_UP": "SWING-UP", "BALANCE": "BALANCE (LQR)", "FAULT": "FAULT / STOP",
    "FRICTION": "FRICTION TEST", "STEP": "STEP TEST",
}


class PendulumView(pg.PlotWidget):
    """Araba-sarkaç çizimi. θ = 0 dik, θ > 0 sarkaç SOLA yatık (mekatronik raporu 8.1.3, #50)."""

    def __init__(self, rail_half: float = 0.4, length: float = 0.3, parent=None,
                 com_length: float | None = None):
        super().__init__(parent)
        self.setAspectLocked(True)
        self.hideButtons()
        self.setMenuEnabled(False)
        self.setMouseEnabled(False, False)
        self.getPlotItem().hideAxis("left")
        self.setLabel("bottom", "x [m]")
        self.getAxis("bottom").enableAutoSIPrefix(False)
        self.rail = self.plot(pen=pg.mkPen("#95a5a6", width=4))
        self.ends = pg.ScatterPlotItem(symbol="s", size=12, brush=pg.mkBrush("#c0392b"), pen=None)
        self.addItem(self.ends)
        self.cart = QtWidgets.QGraphicsRectItem(0, 0, 1, 1)
        self.cart.setBrush(QtGui.QBrush(QtGui.QColor("#34495e")))
        self.cart.setPen(pg.mkPen(None))
        self.addItem(self.cart)
        self.rod = self.plot(pen=pg.mkPen("#2c3e50", width=4))
        self.bob = pg.ScatterPlotItem(size=18, brush=pg.mkBrush("#e67e22"), pen=pg.mkPen("#2c3e50"))
        self.addItem(self.bob)
        self.com_dot = pg.ScatterPlotItem(size=9, brush=pg.mkBrush("#2980b9"), pen=pg.mkPen("#ffffff", width=1))
        self.addItem(self.com_dot)
        self.ref = pg.InfiniteLine(angle=90, pen=pg.mkPen("#27ae60", style=2))
        self.addItem(self.ref)
        self.com_length: float | None = None
        self.set_geometry(rail_half, length, com_length=com_length)
        self.set_state(0.0, math.pi)

    def set_geometry(self, rail_half: float, length: float, com_length: float | None = None):
        self._raw_length = float(length)
        self.rail_half, self.length = rail_half, max(length, 0.1)
        self.com_length = com_length
        self.cw, self.ch = 0.12, 0.06
        self.cart.setRect(-self.cw / 2, -self.ch / 2, self.cw, self.ch)
        self.rail.setData([-rail_half, rail_half], [0, 0])
        self.ends.setData([-rail_half, rail_half], [0, 0])
        m = 0.08
        self.setXRange(-rail_half - m, rail_half + m, padding=0)
        self.setYRange(-self.length - m, self.length + m, padding=0)

    def set_state(self, x: float, th: float, x_ref: float | None = None):
        self.cart.setPos(x, 0)
        tx, ty = x - self.length * math.sin(th), self.length * math.cos(th)    # θ > 0 → uç arabanın solunda
        self.rod.setData([x, tx], [0, ty])
        self.bob.setData([tx], [ty])
        if self.com_length is not None and abs(self.com_length - self._raw_length) > 1e-3:
            cx, cy = x - self.com_length * math.sin(th), self.com_length * math.cos(th)
            self.com_dot.setData([cx], [cy])
        else:
            self.com_dot.setData([], [])
        if x_ref is not None:
            self.ref.setValue(x_ref)


def spin(value: float, lo: float, hi: float, decimals: int = 3, step: float | None = None,
         suffix: str = "") -> QtWidgets.QDoubleSpinBox:
    s = QtWidgets.QDoubleSpinBox()
    s.setRange(lo, hi)
    s.setDecimals(decimals)
    s.setSingleStep(step if step is not None else 10 ** -max(0, decimals - 1))
    if suffix:
        s.setSuffix(" " + suffix)
    s.setValue(value)
    s.setKeyboardTracking(False)
    return s


def mono_font() -> QtGui.QFont:
    f = QtGui.QFont("Consolas")
    f.setStyleHint(QtGui.QFont.Monospace)
    f.setPointSize(9)
    return f


MODE_SHORT = {"HOMING": "HOME", "SWING_UP": "SWING", "BALANCE": "LQR", "FRICTION": "FRIC", "STEP": "STEP"}


def setup_mode_axis(plot):
    """Mod grafiğinin eksenini mod listesinden kurar (yeni mod eklenince elle güncellemek gerekmez)."""
    from pendulum_lab.control.supervisor import MODE_CODES
    plot.getAxis("left").setTicks([[(c, MODE_SHORT.get(m.value, m.value)) for m, c in MODE_CODES.items()]])
    plot.setYRange(-0.5, max(MODE_CODES.values()) + 0.5, padding=0)


PLACEHOLDER_WARNING = ("Parameters are still marked as PLACEHOLDER (config/params.json, \"placeholder\": true) "
                       "and you are connected to a real board.\n\nThe LQR gain K computed from these values "
                       "will drive the physical motor. Enter measured values and check \"Measured real values\" first.")


def push_with_confirm(parent, state) -> bool:
    """K'yı cihaza gönderir; yer tutucu parametrelerle gerçek karta göndermeden önce onay ister."""
    if not state.placeholder_on_real_device:
        return state.push_to_device()
    ans = QtWidgets.QMessageBox.warning(parent, "Placeholder parameters", PLACEHOLDER_WARNING +
                                        "\n\nSend anyway?",
                                        QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                                        QtWidgets.QMessageBox.No)
    return ans == QtWidgets.QMessageBox.Yes and state.push_to_device(force=True)
