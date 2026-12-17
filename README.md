# Ters Sarkaç — Kontrol, Simülasyon ve Donanım Telemetri Arayüzü

[![Testler](https://github.com/ahmetselimko/Disiplinler-Aras-Proje/actions/workflows/test.yml/badge.svg)](https://github.com/ahmetselimko/Disiplinler-Aras-Proje/actions/workflows/test.yml)

![Arayüz: bağlan → kalibre et → swing-up → LQR ile denge → dürtme](docs/media/demo.gif)

🎬 Tam tanıtım videosu: [docs/media/demo.webm](docs/media/demo.webm) · 📖 Ekran görüntülü anlatım: [docs/kullanim_kilavuzu.md](docs/kullanim_kilavuzu.md)

**ENG401 Mekatronik + Bilgisayar Mühendisliği** disiplinlerarası araba üzerinde ters sarkaç projesinin kontrol tasarımı, simülasyon ve canlı donanım izleme yazılımı:

* **`pendulum_lab/`**: MATLAB'ın yerine geçen bağımsız Python modelleme ve kontrol kütüphanesi. Lineer olmayan dinamik, analitik doğrusallaştırma, sürekli/ayrık **LQR** ve **LQI** (integral konum takibi), histerezisli enerji bazlı swing-up, Kalman filtresi ve türev/MPU6050 jiroskop birleştirme, sistem tanılama, hassasiyet analizi, kontrolcü karşılaştırma (LQR / LQI / Kutup Yerleştirme / Kaskad PID), MATLAB uyumluluk, seri haberleşme protokolleri ve CSV/TXT kayıt & oynatma.
* **`gui/` + `main.py`**: 60 FPS canlı izleme ve kontrol arayüzü (PyQt5 + PyQtGraph, **İngilizce arayüz**). Özelleştirilebilir/genişletilebilir çoklu grafik sistemi (çift eksenli **Velocity `θ̇ & ẋ`** ve **＋ Add Custom Plot…** özel grafik oluşturucu dahil), uygulama içi 4 sekmeli **Rehber (Guide)** ve 6 adımlı **Etkileşimli Tur (Tour)**, akıllı ESP32 USB-UART port algılama, hem **Mekatronik Gerçek Rig (`SwingUp_LQR_Final_log.ino`)** hem de **Referans JSON ESP32** firmware desteği.
* **Sanal ESP32 (`MockDevice`)**: Fiziksel donanım bağlı değilken bile arayüzün uçtan uca çalıştırılabilmesi için gömülü simülatör.
* **`firmware/esp32_pendulum/`**: Python kontrol döngüsüyle birebir aynı 500 Hz JSON referans ESP32 kodu (GitHub Actions'ta ESP32-S3 ve klasik ESP32 × iki core sürümüyle otomatik derleniyor).
* **`matlab/`**: Mekatronik ekibinin MATLAB/Simulink dosyaları (`cart_pendulum_lqr.m`, `cart_pendulum_application.m`, `cart_pendulum_lqr_sim.slx`); Python kütüphanesiyle çapraz doğrulandı (bkz. [matlab/README.md](matlab/README.md)).
* **`docs/`**: Protokol, mimari, parametre tablosu, hassasiyet analizi, swing-up karar çalışması, kontrolcü karşılaştırma, kabul kriterleri, sistem tanılama ve kullanım kılavuzu.

Proje durumu ve geçmiş kararlar için bkz. **[docs/proje_durumu.md](docs/proje_durumu.md)**. Güncel görevler: **[Görevler](https://github.com/ahmetselimko/Disiplinler-Aras-Proje/issues)** · **[Pano](https://github.com/users/ahmetselimko/projects/4)**.

**İşaret Kuralları:** `θ = 0` dik konumdur; `θ > 0` sarkaç **SOLA** (CCW) yatıktır; `x > 0` araba **SAĞA** gider. Python, MATLAB ve Gerçek Rig firmware'i aynı işaret kuralını kullanır.

---

## Hızlı Başlangıç

### Yöntem 1: Tek Tıkla Başlatma (Windows)
Depoyu indirdikten (veya ZIP paketini klasöre çıkardıktan) sonra doğrudan çift tıklayın:
```bat
launch_app.bat
```
Başlatıcı Python 3.10+ kurulumunu kontrol eder, `requirements.txt` içindeki eksik paketleri otomatik yükler ve arayüzü açar.

### Yöntem 2: Komut Satırından Çalıştırma (Windows / Linux / macOS)
**Python 3.10+** gerekir (Python 3.12 ile test edildi).
```bash
python -m pip install -r requirements.txt
python main.py
```
İsteğe bağlı komut satırı seçenekleri:
* `python main.py --params config/params_gercek_rig.json` — doğrudan ölçülmüş Gerçek Rig profiliyle başlatır.
* `python main.py --demo` — Sanal ESP32'ye bağlanır, kalibre eder ve swing-up + LQR başlatır.

### İlk 60 Saniye (Donanım Gerekmez)
1. Üst çubukta **★ Virtual ESP32 (simulation)** seçili gelir → **Connect** butonuna basın.
2. **HOME (Calibrate)** → araba sola limit switch'e gidip ortaya döner.
3. **START** → sarkaç `180°` aşağıdan swing-up ile kalkar, `±15°` içinde LQR dengesine geçer.
4. **Push** ile dayanıklılığı deneyin (kuvvet, süre ve hedef **pendulum** veya **cart** seçilebilir). **Esc** her yerde Acil Stop'tur.
5. Grafiklerin üzerindeki **Plots ▾** menüsünden istediğiniz grafiği açıp kapatabilir (**Velocity `θ̇ & ẋ`**, **Phase Portrait** vb.) veya **＋ Add Custom Plot…** ile kendi özel X–Y / çift Y eksenli grafiklerinizi ekleyebilirsiniz.
6. **● Start Recording** ile CSV kaydı alıp **Recording Playback** sekmesinde aynı başlangıç koşullu lineer olmayan simülasyonla üst üste çizdirebilir ve RMSE görebilirsiniz.
7. Üst çubuktaki **? Guide / Tour** butonuyla 4 sekmeli rehberi veya 6 adımlı etkileşimli turu istediğiniz zaman açabilirsiniz.

---

## Arayüz Sekmeleri

| Sekme | İçerik |
|---|---|
| **Live Monitor** | 60 FPS kayan grafikler (θ, x, çift eksenli Velocity `θ̇ & ẋ`, u, Energy, Mode, Phase Portrait, MPU6050 Gyro + kullanıcı tanımlı özel grafikler), fiziksel çubuk boyu ve kütle merkezi işaretli araba-sarkaç animasyonu, deneme özeti, Acil Stop (`Esc`), Gerçek Rig tek-tuş kontrol çubuğu, Sanal ESP32 Push/Pause/Reset, sürtünme ve açık çevrim basamak testi, CSV kayıt |
| **Model & LQR Design** | Tek tıkla parametre profili seçici (`Real Rig (Measured, Dec 2026)`, `+20 g`, `Bare rod`, `+50 g`, `Mechatronics Design`), fiziksel ve DC motor parametreleri (pivot Coulomb sürtünmesi `T_piv`, çubuk boyu `L_rod` ve `encoder_m_per_tick` dahil), Q/R ağırlıkları ve isteğe bağlı **LQI** integral konum ağırlığı `q_i`, kutup haritası ve kontrol edilebilirlik, swing-up ve LQR geçiş şartları, küre/küp geometri hesaplayıcı, `gains.h` C başlık dosyası dışa aktarma |
| **Analysis & Simulation** | Lineer olmayan tam simülasyon (başlangıç konum/hızları, 12-bit AS5600 ve enkoder kuantalama, Kalman / MPU6050 jiroskop birleştirme, döngü gecikmesi, dürtme, model uyumsuzluğu) + animasyon; **MATLAB uyumlu mod** (`cart_pendulum_application.m`); basamak yanıtı ve kök eğrisi |
| **Recording Playback** | Arayüz `.csv` kayıtlarını ve **Gerçek Rig 50 Hz `.csv`/`.txt` seri port kayıtlarını** açar; `START` anından itibaren aynı başlangıç koşullu simülasyonla üst üste çizer, RMSE(θ), RMSE(x), RMSE(u) verir ve `0.25x`–`2x` hızında senkronize oynatır |

---

## Gerçek Donanımla Kullanım

Üst bağlantı çubuğu USB-UART köprülerini (CP210x, CH340, FTDI) otomatik tanır, ESP32-S3 yanlışlıkla native USB/JTAG portuna takıldıysa `COM` (UART) portu için uyarır ve iki protokolü destekler:

### 1. Mekatronik Gerçek Rig (`SwingUp_LQR_Final_log.ino`) — Fiziksel Maket
1. ESP32'yi USB ile PC'ye takın ve üst çubukta **Refresh**'e basın (yeni takılan COM portu otomatik seçilir).
2. **Protocol** seçeneğini **Real Rig (SwingUp_LQR_Final — 50 Hz CSV / single-key)** yapın — baud hızı otomatik **115200** olur (seçilen protokol COM portuna göre hatırlanır).
3. **Connect**'e basın. Live Monitor'da **Real Rig (SwingUp_LQR_Final — single-key)** kontrol çubuğu görünür:
   * `s` (Swing-up ile BAŞLAT) · `b` (Elle kaldırarak LQR BAŞLAT) · `x` / `Esc` (Acil Stop)
   * `h` (Home) · `c` (Merkeze al) · `z` (Açıyı sıfırla) — maket hareket halindeyken kazara basmaya karşı onay penceresi çıkar
   * `a`/`d` (`vAmp ±0.2 V`) · `q`/`e` (`E_ratio ±0.02`) · `j`/`l` (`Trim ±0.1°`) · `p` (Durum yazdır)
4. **Model & LQR Design** sekmesinden **Real Rig (Measured, Dec 2026)** (`config/params_gercek_rig.json`) profilini yükleyin; böylece animasyon geometrisi (`L_rod = 0.27 m`, kütle merkezi `l = 0.11 m`), ray sınırı (`±0.60 m`), gerilim sınırı (`11.76 V`), pivot Coulomb sürtünmesi (`T_piv = 0.0034 N·m`) ve enkoder ölçeği (`218.531 µm/tick`) fiziksel maketle birebir eşleşir.
5. **Güvenlik Uyarısı:** `SwingUp_LQR_Final` yazılımında PC bağlantı bekçisi (heartbeat watchdog) **yoktur** — USB çıkarsa veya uygulama kapanırsa motor kendiliğinden durmaz. Fiziksel güç anahtarını/fişi her zaman elinizin altında tutun.
6. **Protokol Koruma Kalkanı:** Yanlışlıkla **JSON** protokolü seçiliyken Gerçek Rig (CSV) basan karta bağlanılırsa, uygulama ilk 350 ms pasif dinleme penceresinde bunu yakalar ve tek-tuş komutları tetikleyebilecek hiçbir JSON baytının gönderilmesine izin vermez.

#### Ölçülmüş Gerçek Rig Profili (`config/params_gercek_rig.json`)
Mekatronik ekibinin MATLAB R2025b `interface_model.json` ve `cartpole_real` modeliyle çapraz doğrulandı (durum-uzayı matrisleri ve 500 Hz DLQR `K` kazancı `< 1e-12` hassasiyetle birebir, lineer olmayan yörüngeler `4 ms` içinde eşleşiyor):
* Araba kütlesi `M = 1.25 kg` · Sarkaç kütlesi `m = 0.25 kg` · Kütle merkezi `l = 0.11 m` · Çubuk boyu `L_rod = 0.27 m` · Atalet `I = 0.00193 kg·m²`
* Ray yarım uzunluğu `±0.60 m` · Etkin gerilim sınırı `u_max = 11.76 V` (`V_max = 12.0 V`)
* Pivot Coulomb sürtünmesi `T_piv = 0.0034 N·m` · Araba viskoz sürtünmesi `b = 0.10 N·s/m` · Enkoder `0.000218531 m/tick`

### 2. Referans JSON Firmware (`firmware/esp32_pendulum/`)
* **Protocol: JSON (Reference ESP32 — 500 Hz)** ve **921600 baud** seçin (veya **★ Virtual ESP32**).
* Canlı `K` / `Ki` kazanç gönderimi, parametre eşitleme, heartbeat watchdog, homing, sürtünme ölçümü ve açık çevrim basamak testini destekler.
* Pin bağlantıları (`board_pins.h`) ve ilk açılış kontrol listesi için bkz. [firmware/esp32_pendulum/README.md](firmware/esp32_pendulum/README.md).

---

## Testler ve Mühendislik Analizleri

Tüm otomatik test paketini (429+ fizik, kontrol, protokol, gerçek rig ve PyQt5 arayüz testi) çalıştırmak için:
```bash
python -m pytest -q
```
Testler her push ve PR'da GitHub Actions (`.github/workflows/test.yml`) ile otomatik çalışır; aynı iş akışında ESP32-S3 ve klasik ESP32 firmware derlemeleri de doğrulanır.

### Analiz ve Doğrulama Araçları (`tools/`)
* `python tools/hassasiyet_analizi.py` — tek parametreli hassasiyet taraması ([docs/hassasiyet_raporu.md](docs/hassasiyet_raporu.md))
* `python tools/swingup_karar.py` — swing-up parametre karar çalışması ([docs/swingup_karar_calismasi.md](docs/swingup_karar_calismasi.md))
* `python tools/kontrolcu_karsilastirma.py` — LQR, LQI, Kutup Yerleştirme ve Kaskad PID kıyası ([docs/kontrolcu_karsilastirma.md](docs/kontrolcu_karsilastirma.md))
* `python tools/sistem_tanilama.py` — açık çevrim basamak yanıtından motor/araba parametre tanılama ([docs/sistem_tanilama.md](docs/sistem_tanilama.md))
* `python tools/motor_karsilastirma.py` — motor adaylarının karşılaştırılması
* Kabul kriterleri dokümanı: [docs/kabul_kriterleri.md](docs/kabul_kriterleri.md) · Görev katkıları: [docs/katki_3_6_13.md](docs/katki_3_6_13.md)

---

## Klasör Yapısı
```text
launch_app.bat          Tek tıkla Windows başlatıcı (Python/paket kontrolü + main.py)
main.py                 Uygulama giriş noktası
requirements.txt        Python bağımlılıkları
pendulum_lab/           Modelleme, LQR/LQI, swing-up, simülasyon, Kalman, protokoller, kayıt, export
gui/                    PyQt5 + PyQtGraph arayüzü (main_window, live_tab, design_tab, analysis_tab,
                        playback_tab, connection_panel, plot_registry, custom_plot_dialog,
                        tutorial_dialog, state, widgets)
config/                 Parametre profilleri:
                          params.json                    (varsayılan +20 g tasarım)
                          params_gercek_rig.json         (ölçülmüş Gerçek Rig — MATLAB R2025b doğrulamalı)
                          params_ucsuz.json              (uçsuz çubuk)
                          params_50g.json                (+50 g uç kütleli)
                          params_mekatronik_tasarim.json
firmware/               esp32_pendulum/ (referans JSON firmware, CI'da derleniyor)
matlab/                 Mekatronik ekibinin MATLAB/Simulink dosyaları
docs/                   Mimari, protokol, kılavuzlar, hassasiyet, kontrolcü kıyaslama ve tanılama raporları
tools/                  Çevrimdışı analiz, sistem tanılama ve demo kayıt araçları
tests/                  Pytest test paketi (fizik, kontrol, haberleşme, gerçek rig, GUI)
kayitlar/               Arayüzden alınan CSV kayıtları (otomatik oluşur, git dışı)
```
