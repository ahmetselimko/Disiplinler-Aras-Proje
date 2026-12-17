"""Dinamik grafik yığını (PlotStack), çift eksenli Hız (Velocity) grafiği ve genişletilebilirlik testleri."""

from __future__ import annotations

import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from PyQt5 import QtWidgets

ROOT = Path(__file__).resolve().parents[1]
PARAMS_JSON = ROOT / "config" / "params.json"

from gui.analysis_tab import SimulationPage
from gui.custom_plot_dialog import CustomPlotDialog
from gui.live_tab import LiveTab
from gui.main_window import MainWindow
from gui.playback_tab import PlaybackTab
from gui.plot_registry import (
    CUSTOM_PLOT_TEMPLATES,
    CustomPlotConfig,
    PlotFrame,
    PlotSpec,
    PlotStack,
    SeriesSpec,
    load_custom_plots,
    register_plot,
    save_custom_plots,
    unregister_plot,
)
from gui.state import AppState
from pendulum_lab.comm.protocol import encode_telemetry
from pendulum_lab.comm.reader import COLUMNS, RingBuffer, TelemetryReader
from pendulum_lab.recorder import Recorder


@pytest.fixture(scope="module")
def qapp():
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    app = QtWidgets.QApplication.instance()
    if app is None:
        app = QtWidgets.QApplication(["test"])
    yield app


def _dummy_reader(rows):
    class _R:
        rate_hz = 200.0
        last = None
        applied_settings = {}
        def __init__(self, data):
            self.buffer = RingBuffer(max(200, len(data) + 10), len(COLUMNS))
            self.buffer.extend(data)
    return _R(rows)


def test_velocity_plot_default_visible_and_dual_axis_in_all_tabs(qapp):
    """Velocity (θ̇ sol + ẋ sağ) üç sekmede de varsayılan açık ve çift Y eksenli olmalı."""
    st = AppState(PARAMS_JSON)
    live = LiveTab(st)
    sim = SimulationPage(st)
    play = PlaybackTab(st)

    for tab in (live, sim, play):
        assert tab.plot_stack.is_visible("velocity")
        panel = tab.plot_stack.panel("velocity")
        assert panel.right_vb is not None
        assert panel.right_vb.isVisible()
        assert panel.plot.getAxis("right").isVisible()
        assert panel.right_vb.scene() is tab.glw.scene()

    # Canlı veride θ̇ (sol) ve ẋ (sağ) birebir doğru çizilmeli ve sağ eksen X aralığını kırpmamalı
    live.resize(1000, 700)
    qapp.processEvents()
    rows = [[i * 0.005, 0.01 * i, 0.25 + 0.01 * i, 0.1, -3.5 + 0.2 * i, 1.0, 4.0, math.nan] for i in range(20)]
    rd = _dummy_reader(rows)
    live.refresh(rd)
    qapp.processEvents()
    assert live.p_v.viewRange()[0] == pytest.approx([-live.window.value(), 0.0], abs=1e-3)
    assert live.plot_stack.panel("velocity").right_vb.viewRange()[0] == pytest.approx([-live.window.value(), 0.0], abs=1e-3)
    _, y_dth = live.c_dth.getData()
    _, y_dx = live.c_dx.getData()
    np.testing.assert_allclose(y_dth, [r[4] for r in rows])
    np.testing.assert_allclose(y_dx, [r[2] for r in rows])

    # Analiz sekmesinde de hem θ̇ hem ẋ simülasyon durumunu doğru çizmeli ve tüm [0, T] aralığı görünmeli
    sim.resize(1000, 700)
    qapp.processEvents()
    sim.T.setValue(2.0)
    sim.run()
    qapp.processEvents()
    _, s_dth = sim.c_dth.getData()
    _, s_dx = sim.c_dx.getData()
    np.testing.assert_allclose(s_dth, sim.result.s[:, 3])
    np.testing.assert_allclose(s_dx, sim.result.s[:, 1])
    assert sim.p_th.viewRange()[0][1] >= 1.99
    assert sim.p_v.viewRange()[0][1] >= 1.99
    assert sim.plot_stack.panel("velocity").right_vb.viewRange()[0][1] >= 1.99

    live.close()
    sim.close()
    play.close()


def test_hide_before_data_skips_drawing_and_show_while_frozen_backfills(qapp):
    """Gizli grafikler çizim döngüsünde güncellenmemeli; Dondur açıkken sonradan açılınca son veriden çizilmeli."""
    st = AppState(PARAMS_JSON)
    live = LiveTab(st)

    # Denge/veri başlamadan önce velocity grafiğini kapat
    live.plot_stack.set_visible("velocity", False)
    assert not live.plot_stack.is_visible("velocity")
    assert not live.p_v.isVisible()
    assert not live.plot_stack.panel("velocity").right_vb.isVisible()

    rows = [[i * 0.005, 0.02 * i, 0.4, 0.05, 2.5, 1.0, 4.0, math.nan] for i in range(25)]
    rd = _dummy_reader(rows)
    live.refresh(rd)

    # Gizliyken eğriye hiç veri yazılmamış olmalı (0 CPU kuralı)
    xd, yd = live.c_dth.getData()
    assert xd is None or len(xd) == 0

    # "Dondur" açıkken velocity grafiğini sonradan aç → boş kalmamalı, dondurulmuş veriden anında dolmalı
    live.pause_cb.setChecked(True)
    live.plot_stack.set_visible("velocity", True)
    assert live.p_v.isVisible()
    assert live.plot_stack.panel("velocity").right_vb.isVisible()
    _, y_dth = live.c_dth.getData()
    _, y_dx = live.c_dx.getData()
    np.testing.assert_allclose(y_dth, 2.5)
    np.testing.assert_allclose(y_dx, 0.4)
    live.close()


def test_hide_theta_and_mode_preserves_xlink_and_bottom_axis_label(qapp):
    """θ veya mod gizlenince XLink kopmamalı, zaman etiketi en alttaki görünür zaman grafiğine taşınmalı."""
    st = AppState(PARAMS_JSON)
    live = LiveTab(st)

    live.plot_stack.set_visible("theta", False)
    live.plot_stack.set_visible("mode", False)

    # Yeni master 'x', yeni en alt zaman grafiği 'energy' olmalı
    assert live.plot_stack._time_master().spec.id == "x"
    assert live.p_e.getAxis("bottom").labelText == "time [s] (0 = now)"
    assert not live.p_m.getAxis("bottom").labelText

    # X aralığı güncellemesi θ gizliyken de hatasız çalışmalı
    rows = [[i * 0.01, 0.0, 0.1, 0.0, 0.2, 0.0, 4.0, math.nan] for i in range(20)]
    live.refresh(_dummy_reader(rows))
    xr = live.p_x.viewRange()[0]
    assert xr[0] == pytest.approx(-live.window.value(), abs=0.05)
    assert xr[1] == pytest.approx(0.0, abs=0.05)

    # Tüm grafikleri kapatıp tekrar açmak çökmemeli
    for spec in live.plot_stack.specs:
        live.plot_stack.set_visible(spec.id, False)
    assert live.plot_stack.visible_ids() == []
    assert live.plot_stack._empty_added
    live.refresh(_dummy_reader(rows))

    live.plot_stack.reset_defaults()
    assert "theta" in live.plot_stack.visible_ids()
    assert "velocity" in live.plot_stack.visible_ids()
    assert not live.plot_stack._empty_added
    live.close()


def test_simulation_and_playback_show_plot_after_run_syncs_cursor_and_data(qapp, tmp_path):
    """Simülasyon ve Kayıt Oynatma bittikten sonra açılan grafik veriyi ve sarı zaman imlecini anında senkronlamalı."""
    st = AppState(PARAMS_JSON)
    sim = SimulationPage(st)
    sim.plot_stack.set_visible("velocity", False)
    sim.T.setValue(0.4)
    sim.run()
    mid = len(sim.result.t) // 2
    sim.slider.setValue(mid)

    # Simülasyon bittikten ve slider kaydırıldıktan sonra velocity'yi aç
    sim.plot_stack.set_visible("velocity", True)
    _, y_dth = sim.c_dth.getData()
    _, y_dx = sim.c_dx.getData()
    np.testing.assert_allclose(y_dth, sim.result.s[:, 3])
    np.testing.assert_allclose(y_dx, sim.result.s[:, 1])
    assert sim.plot_stack.panel("velocity").cursor.value() == pytest.approx(float(sim.result.t[mid]))
    sim.close()

    # Kayıt Oynatma: kayıt CSV oluştur, velocity kapalıyken karşılaştır, sonra aç
    csv_path = tmp_path / "kayit.csv"
    rec = Recorder(csv_path, meta={"kaynak": "test", **st.get_metadata()})
    reader = TelemetryReader(SimpleNamespace())
    reader.sinks.append(rec)
    lines = [
        encode_telemetry(i, i * 0.005, 0.001 * i, 0.2, 0.05, -0.4, 0.5, "BALANCE")
        for i in range(60)
    ]
    reader._handle_lines(lines)
    rec.close()

    play = PlaybackTab(st)
    play.plot_stack.set_visible("velocity", False)
    play.load_file(csv_path)
    assert play.comparison is not None
    play.slider.setValue(10)
    play.plot_stack.set_visible("velocity", True)
    _, rec_dth = play.c_rec_dth.getData()
    _, rec_dx = play.c_rec_dx.getData()
    _, sim_dth = play.c_sim_dth.getData()
    _, sim_dx = play.c_sim_dx.getData()
    np.testing.assert_allclose(rec_dth, play.comparison.dth)
    np.testing.assert_allclose(rec_dx, play.comparison.dx)
    np.testing.assert_allclose(sim_dth, play.comparison.sim.s[:, 3])
    np.testing.assert_allclose(sim_dx, play.comparison.sim.s[:, 1])
    assert play.plot_stack.panel("velocity").cursor.value() == pytest.approx(float(play.comparison.t[10]))
    play.close()


def test_toggle_during_live_trial_does_not_affect_recording_or_summary(qapp, tmp_path):
    """Denge çalışırken grafik açıp kapatmak CSV kaydını ve deneme özetini etkilememeli."""
    st = AppState(PARAMS_JSON)
    live = LiveTab(st)
    live.resize(1000, 700)
    qapp.processEvents()
    reader = TelemetryReader(SimpleNamespace())
    reader._rate = 200.0
    st.set_reader(reader)
    csv_path = tmp_path / "canli.csv"
    rec = Recorder(csv_path, meta={"kaynak": "test", **st.get_metadata()})
    reader.sinks.append(rec)

    # Faz 1: SWING_UP sırasında velocity kapalı
    live.plot_stack.set_visible("velocity", False)
    reader._handle_lines([
        encode_telemetry(i, i * 0.005, 0.01, 0.3, 2.5, 8.0, 6.0, "SWING_UP")
        for i in range(50)
    ])
    live.refresh(reader)

    # Faz 2: BALANCE'a geçerken velocity'yi aç, energy'yi kapat
    live.plot_stack.set_visible("velocity", True)
    live.plot_stack.set_visible("energy", False)
    reader._handle_lines([
        encode_telemetry(50 + i, (50 + i) * 0.005, 0.02, 0.05, 0.01, 0.1, 0.4, "BALANCE")
        for i in range(50)
    ])
    live.refresh(reader)
    rec.close()

    # Tüm 100 satır kayda yazılmış olmalı (gizli grafiklerden bağımsız)
    assert rec.rows == 100
    # Velocity grafiği hem SWING_UP hem BALANCE geçişini içeriyor olmalı
    _, y_dth = live.c_dth.getData()
    assert np.isclose(y_dth[0], 8.0) and np.isclose(y_dth[-1], 0.1)
    live.close()


def test_gyro_manual_override_respected_until_reset(qapp):
    """Kullanıcı MPU6050 grafiğini elle kapatırsa otomatik görünürlük üzerine yazmamalı; Varsayılanlar geri açmalı."""
    st = AppState(PARAMS_JSON)
    live = LiveTab(st)
    rows_gy = [[i * 0.005, 0, 0, 0.1, 0.2, 0, 4.0, 0.21] for i in range(20)]
    rd = _dummy_reader(rows_gy)
    live.refresh(rd)
    assert live.p_w.isVisible()

    # Kullanıcı elle kapattı
    live.plot_stack.set_visible("gyro", False, user=True)
    live.refresh(rd)
    assert not live.p_w.isVisible()

    # Varsayılanlara dönülünce jiroskop verisi olduğu için tekrar açılır
    live.plot_stack.reset_defaults()
    assert live.p_w.isVisible()
    live.close()


def test_non_time_series_phase_plot_and_custom_registration(qapp):
    """Faz portresi (is_time_series=False) ve dışarıdan register_plot ile yeni grafik türü ekleme çalışmalı."""
    st = AppState(PARAMS_JSON)
    custom = PlotSpec(
        id="test_power",
        name="Test güç (u·ẋ)",
        title="u·ẋ",
        left_label="u·ẋ",
        series=(SeriesSpec("pw", color="#8e44ad", width=1.5),),
        default_visible=True,
        update=lambda panel, f: panel.set_curve("pw", f.t, f.u * f.dx),
    )
    register_plot(custom)
    try:
        live = LiveTab(st)
        sim = SimulationPage(st)
        assert "test_power" in live.plot_stack.panels
        assert "test_power" in sim.plot_stack.panels

        # Faz portresini aç: zaman serisi olmadığı için zaman imleci üretmemeli
        sim.plot_stack.set_visible("phase", True)
        assert sim.plot_stack.panel("phase").cursor is None
        sim.T.setValue(0.2)
        sim.run()
        px, py = sim.plot_stack.panel("phase").curves["phase"].getData()
        assert len(px) == len(sim.result.t)
        np.testing.assert_allclose(py, sim.result.s[:, 3])

        # Özel kayıtlı grafik doğru hesaplanmış olmalı
        _, pw = sim.plot_stack.panel("test_power").curves["pw"].getData()
        np.testing.assert_allclose(pw, sim.result.u * sim.result.s[:, 1])

        # Çalışma anında ekle / kaldır (add_plot / remove_plot)
        live.plot_stack.remove_plot("test_power")
        assert "test_power" not in live.plot_stack.panels
        live.plot_stack.add_plot(PlotSpec(
            id="runtime_dual",
            name="Dinamik çift eksen",
            title="Dinamik",
            left_label="L", right_label="R",
            series=(
                SeriesSpec("l", axis="left"),
                SeriesSpec("r", axis="right"),
            ),
            update=lambda p, f: (p.set_curve("l", f.t, f.x), p.set_curve("r", f.t, f.u)),
        ))
        assert live.plot_stack.is_visible("runtime_dual")
        vb2 = live.plot_stack.panel("runtime_dual").right_vb
        assert vb2 is not None and vb2.scene() is live.glw.scene()
        live.plot_stack.remove_plot("runtime_dual")
        assert vb2.scene() is None

        live.close()
        sim.close()
    finally:
        unregister_plot("test_power")


def test_custom_plot_dialog_templates_validation_and_Dual_XY(qapp, monkeypatch):
    """CustomPlotDialog şablonları doldurmalı, geçersiz X==Y1 seçimini reddetmeli ve zaman/X-Y üretebilmeli."""
    dlg = CustomPlotDialog(existing_ids={"custom_1"}, tab_name="live")
    # 1. şablon: Kinetik & Potansiyel Enerji (zaman serisi, çift eksen)
    dlg.tpl_cb.setCurrentIndex(1)
    cfg, all_tabs = dlg.result_config()
    assert cfg.id == "custom_2"
    assert cfg.x_key == "t" and cfg.y1_key == "E_kin" and cfg.y2_key == "E_pot"
    assert cfg.name == CUSTOM_PLOT_TEMPLATES[0][0]
    assert all_tabs is True

    # 2. şablon: Araba Faz Portresi (x - dx, X-Y grafiği)
    dlg.tpl_cb.setCurrentIndex(2)
    cfg_xy, _ = dlg.result_config()
    assert cfg_xy.x_key == "x" and cfg_xy.y1_key == "dx" and cfg_xy.y2_key == ""

    # Aynı eksen seçimi (X == Y1) _on_accept() tarafından uyarı ile reddedilmeli (dialog kabul edilmemeli)
    warnings: list[tuple] = []
    monkeypatch.setattr(QtWidgets.QMessageBox, "warning", lambda *a, **kw: warnings.append(a))
    dlg.x_cb.setCurrentIndex(dlg.x_cb.findData("x"))
    dlg.y1_cb.setCurrentIndex(dlg.y1_cb.findData("x"))
    dlg._on_accept()
    assert len(warnings) == 1
    assert dlg.result() != QtWidgets.QDialog.Accepted
    dlg.close()


def test_custom_plots_cross_tab_sync_rendering_and_persistence(qapp, tmp_path):
    """Özel grafikler üç sekmede senkron olmalı, doğru çizilmeli, JSON'a kaydolup yeniden açılınca geri gelmeli."""
    st = AppState(PARAMS_JSON)
    st.base_dir = tmp_path  # gerçek kayitlar/ klasörüne dokunma

    win = MainWindow(st)
    cfg_dual = CustomPlotConfig(
        id="custom_1", name="Kinetik & Potansiyel", x_key="t", y1_key="E_kin", y2_key="E_pot",
        y1_color="#d35400", y2_color="#27ae60",
    )
    cfg_xy = CustomPlotConfig(
        id="custom_2", name="Araba Faz (x-dx)", x_key="x", y1_key="dx",
    )

    # Canlı sekmeden oluştur -> Analiz ve Kayıt Oynatma'da da otomatik görünmeli + JSON'a yazılmalı
    win.live.plot_stack.add_custom_plot(cfg_dual, emit=True, apply_all_tabs=True)
    win.live.plot_stack.add_custom_plot(cfg_xy, emit=True, apply_all_tabs=True)

    sim_page = win.analysis.widget(0)
    for stack in (win.live.plot_stack, sim_page.plot_stack, win.playback.plot_stack):
        assert "custom_1" in stack.panels and stack.is_visible("custom_1")
        assert "custom_2" in stack.panels and stack.is_visible("custom_2")
        assert stack.panel("custom_1").right_vb is not None
        assert stack.panel("custom_2").cursor is None  # X-Y grafiği zaman imlecine katılmaz
        assert stack.remove_custom_menu.menuAction().isVisible()

    # Analiz simülasyonunda özel grafiklerin sayısal değerlerini doğrula
    sim_page.resize(1000, 700)
    qapp.processEvents()
    sim_page.T.setValue(0.3)
    sim_page.run()
    qapp.processEvents()
    r = sim_page.result
    _, y_kin = sim_page.plot_stack.panel("custom_1").curves["y1"].getData()
    _, y_pot = sim_page.plot_stack.panel("custom_1").curves["y2"].getData()
    np.testing.assert_allclose(y_kin, 0.5 * st.p.J * (r.s[:, 3] ** 2))
    np.testing.assert_allclose(y_pot, st.p.m * st.p.g * st.p.l * (np.cos(r.th) - 1.0))

    xy_x, xy_dx = sim_page.plot_stack.panel("custom_2").curves["y1"].getData()
    np.testing.assert_allclose(xy_x, r.x)
    np.testing.assert_allclose(xy_dx, r.s[:, 1])

    # Playback sekmesinde de Kayıt + Sim eğrileri oluşturulmuş olmalı
    assert set(win.playback.plot_stack.panel("custom_1").curves) == {"rec_y1", "sim_y1", "rec_y2", "sim_y2"}

    # Kalıcı JSON dosyası oluşmuş olmalı ve yeni bir MainWindow açıldığında geri yüklenmeli
    saved_path = tmp_path / "kayitlar" / "ozel_grafikler.json"
    assert saved_path.exists()
    loaded = load_custom_plots(saved_path)
    assert [c.id for c in loaded] == ["custom_1", "custom_2"]
    win.close()

    st2 = AppState(PARAMS_JSON)
    st2.base_dir = tmp_path
    win2 = MainWindow(st2)
    assert "custom_1" in win2.live.plot_stack.panels
    assert "custom_2" in win2.analysis.widget(0).plot_stack.panels
    assert "custom_1" in win2.playback.plot_stack.panels

    # Silme: bir sekmeden silinince tüm sekmelerden ve JSON'dan kalkmalı
    win2.live.plot_stack.remove_custom_plot("custom_1", emit=True)
    assert "custom_1" not in win2.live.plot_stack.panels
    assert "custom_1" not in win2.analysis.widget(0).plot_stack.panels
    assert "custom_1" not in win2.playback.plot_stack.panels
    assert [c.id for c in load_custom_plots(saved_path)] == ["custom_2"]

    win2.live.plot_stack.clear_custom_plots(emit=True)
    assert load_custom_plots(saved_path) == []
    assert not win2.live.plot_stack.remove_custom_menu.menuAction().isVisible()
    win2.close()

    # Bozuk JSON dosyası uygulamayı çökertmemeli
    bad = tmp_path / "bozuk.json"
    bad.write_text("{bozuk json", encoding="utf-8")
    assert load_custom_plots(bad) == []
    assert save_custom_plots(tmp_path / "ok.json", [cfg_xy])


def test_plot_stack_right_vb_autorange_xy_cliptoview_zoom_and_dynamic_u_unit(qapp):
    """O8, S8, S9, S10 regresyonları: sağ eksen autoRange, X-Y clipToView kapalı, zoom koruma, dinamik u birimi."""
    st = AppState(PARAMS_JSON)
    sim = SimulationPage(st)
    sim.T.setValue(0.4)
    sim.run()

    # O8: sağ ViewBox manuel daraltıldıktan sonra yeni simülasyonda Y autoRange geri açılmalı
    rvb = sim.plot_stack.panel("velocity").right_vb
    rvb.setYRange(50.0, 60.0)
    assert not rvb.autoRangeEnabled()[1]
    sim.run()
    assert rvb.autoRangeEnabled()[1]
    # A (autoBtn) düğmesi de sağ ViewBox autoRange'ini geri açmalı
    rvb.setYRange(50.0, 60.0)
    auto_btn = sim.plot_stack.panel("velocity").plot.autoBtn
    auto_btn.clicked.emit(auto_btn)
    assert rvb.autoRangeEnabled()[1]

    # S9: Analiz sekmesinde kullanıcı X yakınlaştırması yaptıktan sonra bir grafiği aç/kapatmak zoom'u sıfırlamamalı
    master = sim.plot_stack.panel("theta").plot
    master.setXRange(0.10, 0.25, padding=0)
    sim.plot_stack.set_visible("energy", False, user=True)
    assert master.viewRange()[0] == pytest.approx([0.10, 0.25], abs=1e-3)
    sim.plot_stack.set_visible("energy", True, user=True)
    assert master.viewRange()[0] == pytest.approx([0.10, 0.25], abs=1e-3)

    # S8: Canlı modda X-Y (zaman serisi olmayan) özel grafiklerde clipToView kapalı olmalı
    live = LiveTab(st)
    cfg_xy = CustomPlotConfig(id="xy_test", name="Faz", x_key="x", y1_key="dx", tabs=("live",))
    panel_xy = live.plot_stack.add_custom_plot(cfg_xy, emit=False)
    assert not panel_xy.curves["y1"].opts.get("clipToView", False)

    # S10: Özel grafikte u birimi input_mode='force' iken [N] olmalı
    cfg_u = CustomPlotConfig(id="u_test", name="Giriş", x_key="t", y1_key="u", tabs=("analysis",))
    panel_u = sim.plot_stack.add_custom_plot(cfg_u, emit=False)
    st.p.input_mode = "force"
    t = np.linspace(0, 1, 20)
    z = np.zeros_like(t)
    sim.plot_stack.update(PlotFrame(t=t, x=z, dx=z, th=z, dth=z, u=z, mode=z, params=st.p))
    assert "[N]" in panel_u.plot.getAxis("left").labelText
    sim.close()
    live.close()


