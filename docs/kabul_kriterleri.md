# Kabul Kriterleri ve Doğrulama İzlenebilirliği

*Ters sarkaç, bilgisayar mühendisliği tarafı · 06.12.2026*

Bu belge "sistem çalışıyor" demek için hangi ölçümün hangi eşiği geçmesi gerektiğini ve her kriterin nasıl
doğrulandığını tek tabloda toplar. Simülasyonla ya da sanal ESP32 ile doğrulanabilen her kriterin bir otomatik testi
var (`tests/test_kabul_kriterleri.py`, ~20 s); donanım gerektirenler için §3'te deney ve grafik planı var.

**Koşullar.** `config/params.json` (mekatronik ara raporunun tasarım değerleri, +20 g uç kütlesi, `placeholder: true`:
ölçüm değil), arayüz varsayılanları (Q = diag(10, 1, 100, 1), R = 0.1, Ts = 2 ms, yakalama 15° / bırakma 30°,
E_ratio 1.05), 12-bit açı + 44 CPR × 19 enkoder kuantalaması, dik bölgede Kalman (firmware gibi), ray ±0.40 m,
yazılımsal ray payı 0.03 m. Parametreler ölçülünce testler yeniden çalıştırılır; eşik değişirse belge ve testteki
sabit birlikte değişir (`test_doc_thresholds_match_tests` denetler).

**Durum etiketleri:** *sim'de geçiyor* — otomatik test geçiyor, donanımda henüz denenmedi · *sim'de geçmiyor* —
hedef, bugünkü kontrolcüyle karşılanmıyor (test `xfail`) · *donanım bekliyor* — yalnız kartta ölçülebilir.

## 1. Kriter tablosu

| AC | Ölçüt | Eşik | Gerekçe / kaynak (sim'de ölçülen) | Yöntem | Test | Durum |
|---|---|---|---|---|---|---|
| **AC-1** | Dik dengede kalıcı açı: 5°'den bırakılır, 10 s koşunun son 2 s'si | \|θ\| ≤ 2°, mod hep BALANCE, FAULT yok | ±2° bandı `evaluate_result`/`classify`'daki başarı tanımı (rapor şekilleri, hassasiyet raporu). Ölçülen: 0.14° | Simülasyon | `test_ac1_balance_steady_state_angle` | sim'de geçiyor |
| **AC-2a** | Dengede araba konumu (kabul), AC-1 koşusu, son 2 s | \|x\| ≤ 0.15 m | LQR 3 N Coulomb sürtünmesini telafi etmez; araba F_c/(α·\|K_x\|) ≈ 0.14 m'lik ölü bantta durur (`mekatronik_on_degerlendirme.md` §3). Ölçülen: 0.13 m (ray yarısının %33'ü) | Simülasyon | `test_ac2a_balance_cart_position_current` | sim'de geçiyor |
| **AC-2b** | Dengede araba konumu (hedef) | \|x\| ≤ 5 cm | Ray ortasında, dürtmeye pay bırakan konum. Dengede sürtünme telafisi ya da integral etki (LQI, ayrı dalda) gerekiyor | Simülasyon | `test_ac2b_balance_cart_position_target` | **sim'de geçmiyor** (xfail; telafi/LQI gelince test XPASS verir, xfail kaldırılır) |
| **AC-3** | Aşağıdan kalkış (θ₀ = 180°, 20 s) | LQR'a geçiş ≤ 6 s; LQR bırakmadan, ray payının %75'ini aşmadan dengede biter (`classify` = BAŞARILI) | Ölçülen: geçiş 4.32 s, max \|x\| 0.142 m (`media/rapor/README.md` §1). 6 s, ±%5 model hatasına (AC-8) pay bırakır. Sim gürültüsüz (yalnız kuantalama); gürültünün etkisi donanımda (§3) görülür | Simülasyon | `test_ac3_swing_up_from_rest` | sim'de geçiyor |
| **AC-4** | Dürtmeden toparlanma: dengedeyken sarkaca 0.5 N × 50 ms itme (t = 1 s) | İtme bittikten sonra 1 s içinde ±2°'ye dönüp kalır; swing-up'a düşmez, FAULT yok | Kurtarılabilen en büyük itme ≈ 0.8 N (rapor §2); 0.5 N onun ≈ %60'ı. Ölçülen: 0.47 s | Simülasyon | `test_ac4_push_recovery` | sim'de geçiyor |
| **AC-5** | Ray sınırı güvenliği | AC-1/3/4 koşularında max \|x\| < ray − 0.03 m (FAULT'suz); yazılımsal sınıra girildiğinde aynı adımda FAULT ve u = 0 | `Supervisor.update` / firmware ray kontrolü; protokol.md §5 | Simülasyon + Sanal ESP32 | `test_ac5_rail_margin_in_nominal_runs`, `test_ac5_rail_soft_limit_faults_and_cuts_motor` | sim'de geçiyor; donanımda §3 |
| **AC-6** | PC bağlantısı kopunca motor durur | Son satırdan sonra ≤ 1 s (+ 10 ms algılama payı) içinde FAULT `link`, u = 0 | `LINK_TIMEOUT_S` = 1.0 s (protokol.md §4, firmware `LINK_TIMEOUT_MS`, eşliği `test_firmware_link_watchdog_matches_protocol` denetler). Pay: satır bir sonraki döngüde sayılır ve bekçi "> 1 s" ile tetiklenir. Ölçülen: 1.004 s | Sanal ESP32 | `test_ac6_link_loss_faults_within_timeout` | sim'de geçiyor; donanımda §3 |
| **AC-7** | Acil stop | Komutun işlendiği adımda FAULT `estop`, u = 0; FAULT'tan doğrudan BAŞLAT reddedilir | protokol.md §5, §4 incelemesi (estop baskın) | Sanal ESP32 | `test_ac7_estop_same_step_and_blocks_start` | sim'de geçiyor; donanımda §3 |
| **AC-8** | Model hatasına dayanıklılık: gerçek m ve l birlikte ±%5, aşağıdan 15 s | `classify` = BAŞARILI | Rapor §4: −%5 … +%15 temiz; **−%10'da LQR bir kez bırakıyor** (DÜŞTÜ), +%20'de ray ucuna yakın. Bu yüzden eşik ±%5. Rapor §4 gibi I sabit tutulur (J ≈ %7 değişir); I'nın tek başına sapması hassasiyet raporunda (m ve I KRİTİK) | Simülasyon | `test_ac8_mass_length_mismatch` | sim'de geçiyor |
| **AC-9** | Homing tekrarlanabilirliği (farklı başlangıç konumlarından) | Sıfır hatası < 3 mm | `test_uc_sensorleri.py` ile aynı ölçüt (~40 enkoder sayımı). Sanal switch ideal olduğundan sim'de hata 0; asıl değer donanımda | Sanal ESP32 + Donanım | `test_ac9_homing_zero_error` | sim'de geçiyor; donanım bekliyor (§3) |
| **AC-10** | Gerçek zaman: kontrol döngüsü 500 Hz, telemetri 200 Hz | Döngü periyodu 2 ms ± 0.1 ms (%99'u), telemetride kayıp satır < %1 (10 dk) | Mimari: döngü ESP32'de (mimari.md). Sim, kartın zamanlamasını ölçemez | Donanım | — | donanım bekliyor |
| **AC-11** | Sensör arızası: hareketli modda AS5600 okunamaz (I2C hatası) | Art arda 3 hatalı okumada (≈ 3 döngü) FAULT `sensor`, motor kesilir | Firmware `SENSOR_FAIL_LIMIT`; IDLE'da FAULT verilmez. Mıknatıs durumu yalnız açılış kalibrasyonunda denetlenir, çalışırken değil. Sanal ESP32 I2C hatasını modellemiyor | Donanım | — | donanım bekliyor |
| **AC-12** | Model doğrulama: aynı başlangıçlı simülasyonla kayıt karşılaştırması | İlk denemeden sonra belirlenecek (öneri: dürtmeden sonraki 2 s'de θ RMSE ≤ 2°) | Kayıt Oynatma sekmesi RMSE verir; eşik gerçek veri olmadan gerekçelendirilemez | Donanım | — | donanım bekliyor |

Sim'de ölçülen değerler 06.12.2026'da yukarıdaki koşullarla alındı; testler eşikleri denetler, ölçülen değerleri
değil.

## 2. Mekatronik raporuyla farklar ve açık noktalar

* **Geçiş eşikleri:** biz 15° / 30°, mekatronik 10° / 25° + \|θ̇\| ≤ 1.5 rad/s, \|x\| ≤ 0.25 m, \|ẋ\| ≤ 0.70 m/s
  (Bölüm 8.4). AC-3 ve AC-8 bizim kuralla ölçülüyor; mekatroniğin kuralı +20 g'de sağlam değil
  (`swingup_karar_calismasi.md`). Karar #11'de.
* **Döngü ve telemetri hızı (AC-10):** mekatronik raporu Bölüm 1.6'da 1 kHz döngü ve 500–1000 Hz telemetri yazıyor;
  Bölüm 8 ve bizim yazılım 500 Hz / 200 Hz. Eşik bugünkü tasarıma göre; karar #2'de.
* **Dengede konum (AC-2):** mekatronik raporu dengede kaymadan söz etmiyor. 3 N'lık sürtünme ölçülmemiş bir tasarım
  değeri; gerçek sürtünme küçükse AC-2b donanımda kendiliğinden geçebilir, büyükse AC-2a da zorlanır.
* **İtme (AC-4):** mekatronik raporunda itme kriteri yok. Hafif (+20 g) sarkaçta LQR'ın kurtardığı itme ≈ 0.8 N;
  +50 g seçilirse eşik yükseltilebilir.
* **Sürtünme telafisi:** AC-3 telafi açıkken ölçülüyor (params.json'daki T_f). `swingup_karar_calismasi.md`'ye göre
  +20 g telafi kapalıyken sağlam değil: donanımda AC-3'ten önce "Sürtünme Ölç" yapılmalı.

## 3. Donanım test planı

Her deney arayüzden CSV kaydıyla yapılır (`kayitlar/`), sonra Kayıt Oynatma sekmesinde aynı başlangıçlı simülasyonla
üst üste çizilir. Grafikler `tools/rapor_sekilleri.py` biçiminde: zaman ekseni, mod bantları (swing-up gri, denge mavi,
hata kırmızı).

| AC | Deney | Ölçülen / grafik | Geçme şartı |
|---|---|---|---|
| AC-1, AC-2 | Homing → sarkaç elle dike yakın tutulur, BAŞLAT; 60 s dengede bırakılır (3 tekrar) | θ–t ve x–t (son 30 s), \|θ\| ve \|x\| histogramı | Son 30 s'de AC-1, AC-2a; AC-2b raporlanır |
| AC-3 | Sarkaç aşağıda durağan, BAŞLAT (10 tekrar) | Şekil 1 benzeri: \|θ\|–t, x–t, u–t; LQR'a geçiş anı | 10/10'da ≤ 6 s ve bırakmadan denge; max \|x\| tablosu |
| AC-4 | Dengedeyken kalibre edilmiş itme: sarkaca ipli 50 g'lık sarkaç-çekiç ya da yaylı kuvvet ölçer (≈ 0.5 N, kısa) (10 tekrar) | Şekil 2 benzeri: θ–t, x–t; itmeden sonra ±2°'ye dönüş süresi | 10/10'da 1 s içinde, swing-up'a düşmeden |
| AC-5 | (a) x_ref'i ray ucuna doğru adım adım kaydır; (b) dengedeyken arabayı elle yavaşça uca it. Motor beslemesi elde | x–t, mod; FAULT olay satırı ve sebebi | Araba mekanik uca çarpmadan FAULT `rail`/`limit`; FAULT'tan sonra u = 0 |
| AC-6 | Dengedeyken USB kablosu çekilir (ve ayrıca arayüz Görev Yöneticisi'nden kapatılır) | Kartın seri log'u / yeniden bağlanınca son FAULT; telefonla 240 fps video | Motor ≤ 1 s'de durur |
| AC-7 | Swing-up ve denge sırasında Esc / ACİL STOP (5'er tekrar) | Mod–t, u–t | Aynı örnekte FAULT `estop`, u = 0 |
| AC-9 | Rayın 5 farklı noktasından KALİBRE ET; her seferinde arabayı ray ortasındaki işarete götür | Okunan x değerleri tablosu | Yayılım < 3 mm |
| AC-10 | Firmware'de döngü süresi ölçümü (`micros()` farkı, telemetriye geçici alan) ile 10 dk denge | Periyot histogramı; arayüz durum çubuğundaki kayıp satır sayacı | %99 2 ± 0.1 ms; kayıp < %1 |
| AC-11 | Swing-up başında (sarkaç aşağıya yakın, araba yavaşken) AS5600'ün SDA/SCL kablosu çıkarılır; motor beslemesi elde | FAULT olayı ve sebebi, u–t | Birkaç döngüde FAULT `sensor`, motor kesilir |
| AC-12 | AC-4 kayıtları Kayıt Oynatma'da simülasyonla karşılaştırılır | θ ve x üst üste, RMSE | Eşik ilk kayıtlardan sonra belirlenip bu tabloya yazılır |

## 4. Yeniden çalıştırma

```
python -m pytest -q tests/test_kabul_kriterleri.py
```

Eşik değişikliği: test dosyasının başındaki sabit ve bu tablodaki sayı birlikte değişir. Yeni kriter: tabloya
satır (Test sütununda `test_acN_…` ya da donanım için "—") ve aynı adla test.
