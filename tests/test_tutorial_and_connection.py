"""Uygulama içi rehber, etkileşimli tur ve akıllı ESP32 port sınıflandırma/bağlantı paneli testleri."""

from __future__ import annotations

import os
from pathlib import Path
from types import SimpleNamespace

import pytest
from PyQt5 import QtWidgets

from gui.main_window import MainWindow
from gui.state import AppState
from gui.tutorial_dialog import TOUR_STEPS
from pendulum_lab.comm.transport import PortInfo, SerialTransport, classify_port

ROOT = Path(__file__).resolve().parents[1]
PARAMS_JSON = ROOT / "config" / "params.json"


@pytest.fixture(scope="module")
def qapp():
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    app = QtWidgets.QApplication.instance()
    if app is None:
        app = QtWidgets.QApplication(["test"])
    yield app


def test_classify_port_identifies_uart_native_usb_and_bluetooth():
    cp = classify_port("COM5", "Silicon Labs CP210x USB to UART Bridge (COM5)", vid=0x10C4, pid=0xEA60)
    assert cp.kind == "esp32_uart" and "ESP32 UART" in cp.badge

    ch = classify_port("COM6", "USB-Enhanced-SERIAL CH343 (COM6)", vid=0x1A86, pid=0x55D3)
    assert ch.kind == "esp32_uart"

    s3_usb = classify_port("COM7", "USB Serial Device (COM7)", vid=0x303A, pid=0x1001)
    assert s3_usb.kind == "esp32_native_usb" and "COM" in s3_usb.hint

    bt = classify_port("COM3", "Standard Serial over Bluetooth link (COM3)", hwid="BTHENUM\\DEV_1234")
    assert bt.kind == "bluetooth"

    gen = classify_port("COM9", "Communications Port (COM9)")
    assert gen.kind == "other"


def test_list_port_infos_sorts_esp32_uart_first(monkeypatch):
    fake_ports = [
        SimpleNamespace(device="COM3", description="Standard Serial over Bluetooth link", manufacturer="", hwid="BTHENUM", vid=None, pid=None),
        SimpleNamespace(device="COM8", description="USB JTAG/serial debug unit", manufacturer="Espressif", hwid="USB\\VID_303A", vid=0x303A, pid=0x1001),
        SimpleNamespace(device="COM5", description="Silicon Labs CP210x USB to UART Bridge", manufacturer="Silicon Labs", hwid="USB\\VID_10C4", vid=0x10C4, pid=0xEA60),
    ]
    import serial.tools.list_ports as lp
    monkeypatch.setattr(lp, "comports", lambda: fake_ports)
    infos = SerialTransport.list_port_infos()
    assert [i.device for i in infos] == ["COM5", "COM8", "COM3"]
    assert infos[0].kind == "esp32_uart"
    assert infos[1].kind == "esp32_native_usb"
    assert infos[2].kind == "bluetooth"


def test_connection_panel_detects_newly_plugged_port_and_shows_hints(qapp, monkeypatch, tmp_path):
    ports: list[PortInfo] = [
        classify_port("COM3", "Bluetooth link", hwid="BTHENUM"),
    ]
    monkeypatch.setattr(SerialTransport, "list_port_infos", staticmethod(lambda: list(ports)))

    st = AppState(PARAMS_JSON)
    st.base_dir = tmp_path
    win = MainWindow(st)
    assert win.conn.port.currentData() == "SIM"
    assert "simulation" in win.conn.conn_hint.text().lower()

    # ESP32-S3'ün 'COM' (CP210x) portu yeni takılsın → Refresh otomatik seçip rozette göstermeli
    ports.append(classify_port("COM5", "Silicon Labs CP210x USB to UART Bridge", vid=0x10C4))
    win.conn.refresh(detect_new=True)
    assert win.conn.port.currentData() == "COM5"
    assert "New port detected: COM5" in win.conn.conn_hint.text()

    # Native USB portu seçilince açıkça 'COM' portuna takma uyarısı göstermeli
    ports.append(classify_port("COM8", "USB JTAG/serial debug unit", vid=0x303A))
    win.conn.refresh(detect_new=False)
    win.conn.port.setCurrentIndex(win.conn.port.findData("COM8"))
    assert "COM" in win.conn.conn_hint.text() and "⚠" in win.conn.conn_hint.text()

    # Sanal ESP32'ye bağlanınca el sıkışma (ping) sonrası rozet 'Hazır' göstermeli
    win.conn.port.setCurrentIndex(win.conn.port.findData("SIM"))
    win.conn.connect()
    assert "ping" in win.conn.conn_hint.text().lower()
    st.on_device_info({"fw": "mock-1.2", "Ts": 0.002, "theta": "sol", "lqi": 1})
    win.conn.update_status_hint(fw="mock-1.2")
    assert "mock-1.2" in win.conn.conn_hint.text()
    assert "Ready" in win.conn.conn_hint.text() and "LQI" in win.conn.conn_hint.text()

    # Ts uyuşmazlığı rozette anında uyarıya dönmeli
    st.Ts = 0.005
    win.conn.update_status_hint()
    assert "Ts mismatch" in win.conn.conn_hint.text()

    win.close()


def test_tutorial_dialog_and_interactive_tour_flow(qapp, tmp_path):
    st = AppState(PARAMS_JSON)
    st.base_dir = tmp_path
    win = MainWindow(st)

    # Bağlantı Yardımı butonu doğrudan 3. sekmede (indeks 2: ESP32 Bağlantısı) açmalı
    win.conn.conn_guide_btn.click()
    assert win.tutorial is not None
    assert not win.tutorial.isHidden()
    assert win.tutorial.tabs.currentIndex() == 2
    assert win.tutorial.tabs.count() == 4

    # Rehber / Tur butonu 1. sekmeyi (Hızlı Başlangıç) açmalı
    win.conn.help_btn.click()
    assert win.tutorial.tabs.currentIndex() == 0

    # Bölümler sekmesinden doğrudan Kayıt Oynatma sekmesine atlama
    win.tutorial.jump_to_tab.emit(3)
    assert win.tabs.currentIndex() == 3

    # Etkileşimli turu başlat: diyalog kapanmalı, tur çubuğu açılmalı ve tüm adımlarda sekmeleri gezmeli
    win.tutorial.tour_btn.click()
    assert win.tutorial.isHidden()
    assert not win.tour.isHidden()
    assert win.tour.current_step == 0
    assert win.tabs.currentIndex() == TOUR_STEPS[0].tab_index

    visited_tabs = [win.tabs.currentIndex()]
    for expected_step in range(1, len(TOUR_STEPS)):
        win.tour.next_btn.click()
        assert win.tour.current_step == expected_step
        visited_tabs.append(win.tabs.currentIndex())
    assert set(visited_tabs) == {0, 1, 2, 3}

    # Geri adım çalışmalı
    win.tour.prev_btn.click()
    assert win.tour.current_step == len(TOUR_STEPS) - 2
    win.tour.next_btn.click()
    # Son adımda "Turu Bitir" çubuğu kapatmalı
    win.tour.next_btn.click()
    assert win.tour.isHidden()

    win.close()
