# ESP32 Referans Firmware

**Durum:** Bilgisayar ekibi tarafından protokolü ve kontrol mantığını tanımlamak için yazılmış bir iskelettir. **Hatasız derleniyor, ama kartta henüz denenmedi.** Mekatronik ekibi kendi donanımına göre uyarlamalıdır.

## Gereken
* Arduino IDE 2.x + "esp32 by Espressif" kart paketi (core 2.x ve 3.x desteklenir)
* Kütüphane: **ArduinoJson** (v7)
* Kart: **ESP32-S3-DevKitC-1 N16R8** (BOM v3) ya da klasik ESP32-WROOM-32. İkisi de çift çekirdek; pinler kartın türüne göre `board_pins.h`'den otomatik seçilir

## Derleme
Hatasız ve uyarısız (`--warnings all`) derlendiği doğrulanan sürümler:

| Araç | Sürüm |
|---|---|
| arduino-cli | 1.5.1 |
| esp32 by Espressif | **3.3.12** ve **2.0.17** |
| ArduinoJson | 7.4.3 |
| Kart seçimi | ESP32S3 Dev Module (`esp32:esp32:esp32s3`) ya da ESP32 Dev Module (`esp32:esp32:esp32`) |

Komut satırından:
```bash
arduino-cli core install esp32:esp32 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli lib install ArduinoJson
arduino-cli compile --fqbn esp32:esp32:esp32s3 firmware/esp32_pendulum   # ESP32-S3
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/esp32_pendulum     # klasik ESP32
```
Aynı derleme her push ve PR'da GitHub Actions'ta iki kart × iki core sürümüyle tekrarlanır (`.github/workflows/test.yml`).

**θ işaret kuralı (#50, firmware `ref-1.2`):** θ > 0 sarkaç **sola** yatık (mekatronik raporu 8.1.3). Firmware boot olayında ve ping yanıtında `"theta":"sol"` bildirir; arayüz bunu bildirmeyen (eski) karta K göndermez. #50'den önce dışa aktarılmış bir `gains.h` (`THETA_POSITIVE_LEFT` makrosu yok) **derlenmez** (`#error`): onda K'nın θ, θ̇ kazançları ve Kalman matrisleri ters işaretlidir. Arayüzden yeniden dışa aktarın.

**ESP32-S3-DevKitC-1'de iki USB portu var:** bilgisayara **"COM" (UART)** yazan port bağlanmalı; `Serial` (921600 baud) oradan çıkar. Arduino IDE'de "USB CDC On Boot" **Disabled** (varsayılan) kalmalı.

## Dosyalar
| Dosya | İçerik |
|---|---|
| `esp32_pendulum.ino` | 500 Hz kontrol görevi (çekirdek 1) + iletişim görevi (çekirdek 0) |
| `gains.h` | LQR kazancı, eşikler ve LQR'a geçiş şartları (`CATCH_*`), swing-up kazançları ve hedef enerji oranı (`SU_*`), model sabitleri, redüktör oranı ve kasnak yarıçapı, Kalman matrisleri (`KALMAN_AD/BD/L`). PC arayüzünden üretilir (**gains.h Dışa Aktar**). Eski bir `gains.h`'de olmayan değerler için `.ino`'daki `#ifndef` varsayılanları kullanılır; Kalman matrisleri yoksa Kalman uyarıyla kapalı derlenir |

Araba konumu enkoder sayımından `x = sayım · 2π·PULLEY_R_M / (ENC_CPR_MOTOR · MOTOR_GEAR)` ile hesaplanır. Redüktör (`MOTOR_GEAR`) ve kasnak (`PULLEY_R_M`) `gains.h`'den gelir: motor veya kasnak değişince arayüzde girip yeniden dışa aktarmak yeter. Motor milindeki enkoder çözünürlüğü (`ENC_CPR_MOTOR` = **44**: JGB37-520, mekatronik raporunda 836 sayım / çıkış turu ÷ 19; motorda doğrulanacak) ise motora özgüdür. Yanlış CPR/redüktör x ölçeğini doğrudan bozar: ör. eski 48 CPR × 10:1 (480) varsayımı 836 sayımlık motorda x'i ~1.74 kat (≈ %74) büyük okurdu; motor değişirse `.ino`'da elle düzenlenir.

## Pinler (`board_pins.h` — kart türüne göre otomatik)
| İşlev | ESP32-S3-DevKitC-1 N16R8 | Klasik ESP32 |
|---|---|---|
| I2C SDA / SCL (AS5600 0x36; isteğe bağlı MPU6050 0x68, aynı hat) | 8 / 9 (400 kHz) | 21 / 22 |
| Enkoder A / B (harici 10k pull-up, **3.3 V'a**) | 4 / 5 | 32 / 33 |
| BTS7960 RPWM / LPWM / EN | 6 / 7 / 15 | 25 / 26 / 27 |
| Uç sensörü sol / sağ (INPUT_PULLUP; `END_SENSORS 2`'de dış kademe mikro switch) | 16 / 17 | 18 / 19 |
| İç kademe optik sol / sağ (yalnız `END_SENSORS 2`; TCST2103, INPUT_PULLUP + harici pull-up) | 10 / 11 | 13 / 14 |

**Enkoder gerilimi:** ESP32 / ESP32-S3 pinleri 5 V'a dayanıklı değildir. Motor enkoderi 5 V ile besleniyorsa çıkışları 5 V'a çekilmemeli: pull-up'lar 3.3 V'a bağlanmalı (açık kollektör çıkışta) ya da seviye dönüştürücü / gerilim bölücü kullanılmalı. Hall enkoder 3.3 V ile çalışabiliyorsa en basiti 3.3 V'tan beslemektir (datasheet'e bakın).

**S3 N16R8'de neden eski pinler olmuyor:** 22–25 S3'te yok; 26–32 SPI flash'a, 33–37 8 MB oktal PSRAM'e bağlı. Ayrıca 0/3/45/46 (açılış), 19/20 (yerel USB), 43/44 (`Serial`), 38/48 (RGB LED) kullanılmadı. `board_pins.h` S3 pinlerini derleme anında denetler; yasak bir pin seçilirse derleme durur.

**Uç sensörü düzeni** (`.ino` başında `END_SENSORS`; derleme bayrağıyla da verilebilir: `-DEND_SENSORS=2`):

| `END_SENSORS` | Düzen | Homing referansı | Çalışırken | Not |
|---|---|---|---|---|
| 0 | Sensör yok | Elle ortalama | Yalnız yazılımsal ray sınırı (`rail`) | Aşağıdaki bölüm |
| **1 (varsayılan)** | Her uçta tek sensör (16/17), ray sonunda | O sensör (x = −rail_half) | `limit` | |
| 2 | İçte **optik** (10/11), dışta **mikro switch** (16/17); optik, switch'ten `OPT_FROM_END_M` = 3 cm içeride (mekatronik raporu 8.4) | Optik (x = −rail_half + 0.03) | Optik → `limit`, mikro switch → `hard_limit` | Homing'de mikro switch → `homing_overrun`. Mikro switch basılıyken `start`/`home`/`friction` her modda reddedilir. Mikro switch basılıp aynı taraftaki optik görmüyorsa `sensor_mismatch` olayı (optik arızalı/kaymış) |

`END_SENSORS 2` bağlantı şeması (her uç için; 3.3 V mantık):
```
   3.3V ──[R 100Ω]──► TCST2103 LED (A→K) ──► GND          optik: iç kademe (raydan 3 cm içeride)
   3.3V ──[4.7–10kΩ]──┬── TCST2103 kollektör ── emiter ── GND
                      └──────────────────────► PIN_OPT_L (10) / PIN_OPT_R (11)   (yarık kapalı → HIGH)
   PIN_LIM_L (16) / PIN_LIM_R (17) ──► mikro switch NC ── GND   dış kademe (ray sonunda); basılı/kopuk → HIGH
```
Arabadaki bayrak önce optiğin yarığına girer, araba durmazsa 3 cm sonra mikro switch'e basar. **Bayrak şartı:** bayrak, optik konumundan mekanik uca kadar (≥ 3 cm + aşma payı) yarığı kesintisiz kapatacak uzunlukta olmalı; araba optik ile uç arasındayken optik hep "etkin" okunmalı. **Üst sınır:** araba optik bölgesinin en derininden (mekanik uçtan) sağa **5 cm** (`HOME_SW_CLEAR_M`) gittiğinde optik bırakmış olmalı; yani optiğin tetiklendiği nokta ile mekanik uç arası (3 cm + aşma payı) **5 cm'den kısa** olmalı. Uzunsa uçta başlatılan her homing yanlış `homing_switch` verir (faz 3 geri çekilme). Ölçüyü mekatronikle teyit edin. Kısa bayrakta mikro switch'e her çarpışta yanlış `sensor_mismatch` gelir ve uçta verilen `home` yanlış hata verebilir. Optik konumu yazılımsal ray sınırıyla (`SOFT_MARGIN` = 3 cm) aynı yerde: firmware'de optik 3 okumalık (6 ms) parazit filtresinden geçtiği için ~0.1 m/s'nin üstündeki hızlarda FAULT sebebi önce `rail` görünebilir (sanal ESP32'de filtre yok, orada `limit`); iki durumda da motor aynı adımda kesilir. İki sensör de kopuk kabloda "etkin" okunur (güvenli tarafta). Gerçek montaj mesafesi farklıysa `OPT_FROM_END_M` (firmware) ve `OPT_FROM_END` (`mock_device.py`) birlikte değiştirilir (test eşliği denetler).

`END_SENSORS 1`'de sensör tipi: BOM'da iki seçenek var, ikisi de aynı pinlere ve aynı ayarla bağlanır:
* **Limit switch (DC163-3):** **NC (normalde kapalı) bağlantı önerilir**: basılı veya kablo kopuk → HIGH → güvenli taraf. NO kullanılırsa `LIM_PRESSED = LOW` yapın; o zaman kopuk kablo fark edilmez.
* **Yarık optik sensör (TCST2103):** IR LED'e akım sınırlama direnci (3.3 V'ta ~100 Ω, 5 V'ta ~220 Ω → ~15–20 mA), fototransistör çıkışına 3.3 V'a **harici 4.7–10 kΩ pull-up**. Arabadaki bayrak yarığa girince çıkış HIGH olur; kablo koparsa da HIGH → `LIM_PRESSED = HIGH` değişmez. Ortam ışığından etkilenmemesi için yarık kapalı tarafa bakmalı.

### MPU6050 jiroskopu (`USE_MPU6050 1`, isteğe bağlı, #50 Aşama 5)
Varsayılan `USE_MPU6050 0`: firmware MPU6050'ye hiç dokunmaz, davranış eskisiyle aynıdır. MPU6050 **sarkaç koluna** takılırsa jiroskop θ̇'yı doğrudan ölçer (AS5600 açısının türevinden daha az gürültülü); açı yine AS5600'den okunur (ivmeölçer dönen sarkaçta bozulur, jiroskop integrali kayar).
* **Bağlantı:** AS5600 ile aynı I²C hattı (SDA/SCL, yukarıdaki tablo), VCC 3.3 V, GND; **AD0 = GND** (adres 0x68). Sarkaç kolundan gelen kablo dönme eksenine yakın ve esnek olmalı (kablo sarkacı frenlemesin).
* **Ayar (`.ino` başı):** `USE_MPU6050 1`; `MPU_AXIS` (0 = X, 1 = Y, 2 = Z: dönme eksenine paralel eksen) ve `MPU_SIGN` (±1). Açılışta WHO_AM_I okunur, DLPF ~98 Hz, aralık ±2000 °/s ayarlanır; sarkaç hareketsizken jiroskop sıfırı (bias) ölçülür (`calib` olayında `gyro_bias`).
* **Eksen/işaret kontrolü:** BEKLEMEDE'de sarkacı elle **+θ yönüne (sola)** itin: Canlı İzleme'deki θ̇ grafiğinde jiroskop çizgisi (gy) AS5600 türeviyle aynı yönde, pozitif olmalı. Ters ise `MPU_SIGN`'i, hiç tepki yoksa `MPU_AXIS`'i değiştirin. İşaret ya da eksen yanlışsa hızlıca itince tutarlılık denetimi (aşağıda) birkaç on ms içinde `{"evt":"gyro","ok":false}` gönderip jiroskobu kapatır ve `gy` telemetriden kalkar: MPU bozuk değildir, ayarı düzeltip kartı resetleyin. Yan etkisi iyidir: yanlış takılmış jiroskop γ > 0 iken bile kontrolü bozmadan kapanır.
* **Kullanım:** `gyro_mix` (0…1, varsayılan 0) θ̇'nın ne kadarının jiroskoptan alınacağını seçer (`set_param gyro_mix`; arayüzde "Karışımı gönder"). 0'da jiroskop yalnız telemetride `gy` olarak görünür, kontrolü etkilemez. Önce 0 ile kayıt alıp Analiz/Kayıt Oynatma sekmelerinde karşılaştırın, sonra artırın. Karışım yalnız Kalman bölgesinin dışında (|θ| > release ya da Kalman kapalıyken, ör. swing-up) kullanılır; Kalman bölgesinde Kalman tahmini aynen kalır (jiroskobun Kalman'a ölçüm olarak eklenmesi ileride).
* **Açılışta `gyro ok:false`:** `WHO_AM_I` yalnız 0x68 kabul edilir. Piyasadaki bazı "MPU6050" modülleri klon ya da MPU6500/9250'dir (0x70, 0x71, 0x98 …) ve bu yüzden kapanır; modülün yongasını kontrol edin.
* **Arıza:** art arda 3 okuma başarısız olursa, MPU resetlenmiş bulunursa (100 ms'de bir PWR_MGMT_1 okunur; güç kesintisinden sonra MPU uykuya döner, I²C'ye yanıt verir ama 0 okur) ya da jiroskop AS5600 türevinden 50 ms boyunca 3 rad/s'den fazla saparsa jiroskop kapatılır, θ̇ yeniden yalnız AS5600'den gelir, bir kez `{"evt":"gyro","ok":false}` gönderilir; FAULT olmaz.
* **I²C süresi:** her adımda AS5600 ve MPU6050'den 2'şer bayt okunur (MPU'dan yalnız seçilen eksen; ayrıca 100 ms'de bir 1 baytlık PWR_MGMT_1 denetimi); 400 kHz'de tahminen ~0.2 ms (500 Hz döngüde ~%10). Gerçek değeri `ping` yanıtındaki `i2c_us` gösterir; döngü süresine sığmıyorsa `USE_MPU6050 0`'a dönün.

### Uç sensörsüz çalışma (`END_SENSORS 0`, isteğe bağlı)
Varsayılan `END_SENSORS 1`. Sensörler henüz takılmamışken kartı denemek gerekirse `0` yapılır (eski ad `LIMIT_SWITCHES 0` da çalışır, derleme uyarısıyla); yoksa NC ayarındaki boş pinler "basılı" okunur ve kart hemen `limit` hatasına düşer. Bu modda:
* **KALİBRE ET = elle ortalama:** araba elle ray ortasına konur, durağanken `home` gönderilir; enkoderin o anki okuması x = 0 olur. Motor hareket etmez. Araba hareket ediyorsa (> 0.01 m/s) reddedilir.
* Ray güvenliğini **yalnız enkoder** sağlar: |x| > rail_half − 3 cm → FAULT `rail`. Araba ortaya yanlış konursa sınırlar o kadar kayar; enkoder sayım kaçırırsa araba uca çarpabilir. **Ray uçlarına mekanik durdurucu/tampon konmalıdır.**
* Sensörler takılınca `.ino`'nun başındaki ayar yeniden `1` (ya da iki kademe için `2`) yapılır; otomatik homing ve sensör korumaları geri gelir.

**Donanımsal acil stop** (motor beslemesini kesen mantar buton) yazılımdan bağımsız olarak eklenmelidir; yazılımdaki `estop` ve limit switch'ler bunun yerine geçmez (switch'ler yalnız kart çalışırken motoru durdurur). Mekatronik şimdilik buton koymayı planlamıyor (16.11.2026); en azından motor beslemesi elle kolayca kesilebilmeli.

## Güvenlik davranışları (inceleme sonrası eklendi)
| Durum | Davranış |
|---|---|
| Hareketli modda (HOMING/SWING_UP/WAIT/BALANCE/FRICTION/STEP) 1 s boyunca PC'den satır gelmedi (USB koptu, arayüz çöktü) | FAULT `link`, motor kesilir. Arayüz bağlıyken 0.25 s'de bir `{"cmd":"hb"}` gönderir (`LINK_TIMEOUT_MS`, protokol.md §4) |
| Uç sensöründe tek bir parazitli okuma | Dikkate alınmaz: art arda `LIM_DEBOUNCE` = 3 okuma (6 ms) basılıysa basılı, 3 okuma boşsa bırakılmış sayılır (iki yönlü filtre; tek boş okuma homing'in geri çekilme fazını şaşırtmaz) |
| Yeni `home` başladı | Önceki kalibrasyon geçersiz; homing yarıda `stop` edilirse `start` reddedilir |
| Homing'de sağ switch'e basıldı | FAULT `homing_wrong_side` (motor veya enkoder yönü ters; ya da sağ sensör kablosu kopuk/sürekli basılı) |
| Homing'de sola dayandıktan 5 cm sonra sol sensör hâlâ basılı | FAULT `homing_switch` (sol sensör kablosu kopuk ya da takılı; sıfır yanlış olurdu) |
| Homing'de \|ẋ\| > 0.30 m/s ya da gerilim 0.3 s'den uzun doyumda | FAULT `homing_runaway` (hız döngüsü kontrolden çıktı; ek güvenlik) |
| Homing 20 s'yi aştı / rayın 2 katından fazla yol gidildi | FAULT `homing_timeout` / `homing_travel` |
| Homing başlarken sol switch zaten basılı | `END_SENSORS 1`: hemen sıfırlanır (switch ray sonunda, seviyesine bakılır). `END_SENSORS 2`: sol optik zaten etkinse araba optik ile uç arasında, sıfır 3 cm'ye kadar kayardı: araba önce sağa çekilip optiği bırakır, `HOME_BACKOFF_M` (1 cm) daha gider, sonra kenara yeniden yaklaşıp sıfırı kenardan alır. Geri çekilirken 5 cm'de optik bırakmazsa `homing_switch` |
| `END_SENSORS 2`: çalışırken optik / mikro switch | FAULT `limit` / `hard_limit` (mikro switch önceliklidir) |
| `END_SENSORS 2`: homing'de mikro switch | FAULT `homing_overrun` (optik görmedi) |
| `END_SENSORS 2`: mikro switch basılı | `start`, `home`, `friction`, `step` her modda reddedilir; arabayı elle uçtan uzaklaştırın |
| `END_SENSORS 2`: mikro switch basıldı, aynı taraftaki optik görmüyor | `sensor_mismatch` olayı (arayüzde uyarı) |
| Yalnız `END_SENSORS 0`: `home` gelirken araba hareket ediyor | `home` reddedilir; araba durunca tekrar |
| AS5600 art arda 3 kez okunamadı | FAULT `sensor`; I2C zaman aşımı 2 ms (döngü takılmaz) |
| Açılış kalibrasyonu: mıknatıs yok/zayıf ya da sarkaç hareket ediyor | `calib ok:false`, `start` reddedilir; sarkaç durunca `calib` komutu |
| Aynı anda estop ve start/home | estop kazanır |
| Araba ray ucuna 0.10 m'den yakın veya 0.2 m/s'den hızlı | `start` sebebi yazılarak reddedilir |
| IDLE / FAULT | Sürücü EN = LOW (motor serbest) |
| `gains.h` eski veya Ts kesirli ms / giriş türü voltage değil | Derleme hatası (`#error`) |

## Python ile birebir eşleşen parçalar
| Firmware | Python |
|---|---|
| `ctrlTask` mod makinesi | `pendulum_lab/control/supervisor.py` |
| `swingUpAccel` | `pendulum_lab/control/swingup.py` |
| `FrictionTest`, `friction` komutu (sürtünme ölçümü) | `pendulum_lab/control/friction.py`, `mock_device.py` (test: `test_firmware_friction_matches_python`) |
| `StepTest`, `step` komutu (açık çevrim basamak, sistem tanılama) | `pendulum_lab/control/step_test.py`, `mock_device.py` (test: `test_sysid.py::test_firmware_step_matches_python`) |
| `accelToVolt` (Coulomb telafisi dahil) | `pendulum_lab/model/dynamics.py::accel_to_input`, `coulomb_compensation` (test: `test_firmware_coulomb_compensation_matches_python`) |
| `VelEst` (25 Hz) | `pendulum_lab/filters.py::VelocityEstimator` |
| `KalmanEst` (dik bölgede, `USE_KALMAN 1`; `0` ile kapatılır) | `pendulum_lab/filters.py::KalmanFilter`, `design_kalman` (test: `test_firmware_kalman_matches_python`) |
| `ENC_CPR_MOTOR` (44), `X_PER_COUNT` | `pendulum_lab/filters.py::ENC_CPR_MOTOR`, `encoder_resolution` (test: `test_simulated_encoder_resolution_matches_firmware`) |
| telemetri `snprintf` biçimi | `pendulum_lab/comm/protocol.py::encode_telemetry` |
| LQI integratörü (`lqi_z`, BALANCE dalı; `set_gain` `Ki`) | `supervisor.py::Supervisor.lqi_input`, `set_gain` (test: `tests/test_lqi.py::test_firmware_lqi_matches_supervisor`) |
| `PARAM_LIMITS`, komut kabul/ret kuralları | `protocol.py::SET_PARAM_LIMITS`, `mock_device.py::_handle` (test: `test_firmware_param_limits_match_python`) |

Birinde yapılan değişiklik diğerine de yansıtılmalıdır. Python tarafı testlerle doğrulanır (`tests/test_control.py`).

## LQI — araba konumuna integral etki (isteğe bağlı, varsayılan kapalı)
`gains.h` LQI kapalıyken dışa aktarıldıysa (varsayılan) `LQR_KI_INIT` / `LQI_ULIM` içermez; firmware `#ifndef` ile Ki = 0 (saf LQR) ve sınır 3 V alır, davranış eskisiyle birebir aynıdır. Arayüzde LQI açıkken dışa aktarılan `gains.h` bu iki makroyu yazar (LQR_K o zaman LQI tasarımının K'sıdır). Çalışırken `set_gain` `"Ki"` ve `set_param lqi_ulim` ile değişir; cihaz boot/ping'de `"lqi":1` bildirir. Kanun ve anti-windup kuralları: `docs/protokol.md` §2. CI bu yolu ayrıca `-DLQR_KI_INIT=-31.0f` ile derler. Başka bir firmware kullanılacaksa LQI'yi destekleyene kadar arayüzde kapalı tutun (PC zaten `lqi` bildirmeyen cihaza LQI'li K göndermez).

## Coulomb sürtünme telafisi (#12, firmware'e eklendi — derleyen/düzenleyen için not)
"Modele Coulomb sürtünmesi eklemek" görevinde (#12) firmware'e bilerek eklenen parçalar. Derleme hatalarını düzeltirken (#8) **kaldırılmamalı veya değiştirilmemelidir**; Python'daki karşılığıyla birebir aynı olmalı:

| Firmware | Ne yapar | Python karşılığı |
|---|---|---|
| `#ifndef P_FC … #define P_FC 0.0f` (derleme anı denetimlerinde) | Eski `gains.h`'de `P_FC` yoksa telafiyi kapatır, derleme bozulmaz | — |
| `FC_V_COMP = 0.01f` | Bu hızın [m/s] altında araba duruyor sayılır | `dynamics.V_COMP` |
| `accelToVolt` içindeki `F += / -= fc_N` | Kuvvete motorun kuru sürtünmesi kadar ek: araba hareket ediyorsa hareket yönünde, duruyorsa istenen ivme yönünde. `fc_N` başta `P_FC`'dir; `set_param fc_volt` gelince `fc_volt·MOTOR_ALPHA` olur | `dynamics.coulomb_compensation` |
| `gains.h` → `P_FC` | Sürtünme kuvveti T_f·N/r [N]; arayüzden üretilir (şu anki `gains.h`'de rapordaki 3 N tasarım değeri; ölçülmedi) | `export.gains_header` |
| `gains.h` → `P_B` | Artık motor mili viskoz sürtünmesini de (B_m·N²/r²) içerir | `PendulumParams.b_cart` |

**Neden:** Kuru sürtünme swing-up'ın küçük itmelerini yutar. Mekatronik tasarım değerleriyle (3 N) telafisiz +20 g sarkaç ancak ~7 s'de, uçsuz sarkaç hiç kalkmıyor; telafiyle +20 g ~4.3 s'de kalkıyor (`docs/mekatronik_on_degerlendirme.md`). Telafi yalnız swing-up'ta çalışır; LQR'da ve homing'de yoktur. Homing sürtünmeyi hız döngüsünün integraliyle (PI, `HOME_KI`) yener; böylece T_f yanlış tahmin edilse ya da hiç ölçülmese de KALİBRE ET biter (#30). `params.json`'da T_f şimdilik rapordaki 3 N'dan (tasarım değeri). Parametreler yer tutucu sayıldığı sürece arayüz bunu gerçek karta onaysız göndermez; kart `gains.h`'deki `P_FC` (3 N) ile çalışır. Simülasyonda gerçek sürtünme 0–4.5 N iken de bu telafiyle kalkış sürüyor; yine de **Sürtünme Ölç** ile gerçek değer bulunmalı (aşağıdaki kontrol listesi, 4. adım).

## İlk açılış kontrol listesi
1. Motor sürücüsünün EN pini bağlı değilken yükleyin, Seri Monitör'de (921600) telemetrinin geldiğini görün.
2. `docs/protokol.md` §2'deki işaret kontrolünü yapın (sarkacı **sola** yatırınca `th` pozitif olmalı; değilse `ANGLE_SIGN = -1`).
3. Arayüzden **KALİBRE ET** ile homing'i deneyin (elinizi acil stop'ta tutun).
4. Sarkaç aşağıda dururken **Sürtünme Ölç**: sonucu kabul edin (telafi karta gider) ve **Parametre Kaydet**.
5. Önce **Swing-up açık** kutusunu kaldırıp sarkacı elle dik tutun, **BAŞLAT** ile yalnızca LQR'ı deneyin. Sonra swing-up'ı açın.
