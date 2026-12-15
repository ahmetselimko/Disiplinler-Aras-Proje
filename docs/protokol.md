# ESP32 ↔ PC Haberleşme Protokolü (v1)

Bu belge mekatronik ve bilgisayar ekipleri arasındaki **sözleşmedir**. Firmware ve arayüz bu belgeye göre yazılır; bir taraf değişiklik yapacaksa önce bu belge güncellenir.
Referans uygulamalar: `pendulum_lab/comm/protocol.py` (PC) ve `firmware/esp32_pendulum/esp32_pendulum.ino` (ESP32).

## 1. Fiziksel katman

| Ayar | Değer |
|---|---|
| Bağlantı | USB-seri (ESP32 kartındaki CP2102/CH340) |
| Baud | **921600** (115200 de çalışır ama en fazla ~250 satır/s taşır) |
| Çerçeve | 8N1, akış kontrolü yok |
| Satır sonu | `\n` (tek bayt). `\r` gönderilmez |
| Karakter seti | UTF-8, satır başına en fazla 255 bayt |

PC portu açarken DTR/RTS'yi düşük tutar, böylece ESP32 resetlenmez.

## 2. Ortak kurallar

* **SI birimleri**: metre, radyan, saniye, volt (veya input_mode'a göre N / m/s²).
* **θ = 0 sarkacın DİK konumudur, θ = ±π aşağıda asılı.** **θ > 0 iken sarkaç SOLA (−x yönüne) yatıktır** (mekatronik raporu Bölüm 8.1.3; Matlab dosyalarıyla aynı, #50). θ, (−π, π] aralığına sarılmış gönderilir. θ̇ aynı işarettedir: sarkaç sola doğru dönerken pozitif.
* F > 0 (ve gerilim girişinde u > 0) arabayı sağa (+x) iter.
* **x = 0 rayın ortasıdır**, sağa doğru pozitif. Homing'den önce x'in anlamı yoktur.
* Durum vektörü sırası her yerde **[x, ẋ, θ, θ̇]** şeklindedir.
* Kontrol kanunu: `u = −(K0·(x − x_ref) + K1·ẋ + K2·θ + K3·θ̇)`.
* **İsteğe bağlı LQI** (varsayılan kapalı, `Ki = 0`): `u = −(K0·(x − x_ref) + K1·ẋ + K2·θ + K3·θ̇) − Ki·z`, `z[k+1] = z[k] + Ts·(x[k] − x_ref)` (önce u hesaplanır, sonra z ilerler). Anti-windup: (1) doyumdan önceki u \|u\| ≥ u_max iken integral artışı doyumu derinleştirecekse (`−Ki·Δz·u > 0`) z donar; (2) \|Ki·z\| ≤ `lqi_ulim`; (3) z, BALANCE'a **her girişte** (SWING_UP/WAIT → BALANCE) ve Ki değişince 0'lanır. BALANCE dışında integral çalışmaz. Referans: `Supervisor.lqi_input`; tasarım `control/lqr.py::design_lqi` (genişletilmiş durumla ayrık LQR). LQI'yi desteklemeyen cihaz (`lqi` alanı yok) için PC, LQI açıkken K'yı göndermez.

### Montaj sonrası işaret kontrolü (mekatronik ekibi)
1. Kartı açın; sarkaç **aşağıda ve hareketsiz** olsun (açılışta açı sıfırı bu konumdan bulunur). Açılıştaki `calib` olayı arayüz bağlanmadan önce gelip kaybolabilir; bu yüzden `ping` yanıtındaki `angle_ok` alanı da sonucu söyler (arayüz `false` ise uyarır; o zaman "Açı Sıfırla (calib)"). Telemetride `th` yaklaşık ±3.14 olmalıdır.
2. Sarkacı elle dik konuma getirin: `th` ≈ 0 olmalıdır.
3. Dik konumdan arabanın **soluna** doğru yatırın: `th` **pozitif** olmalıdır. Değilse firmware'de `ANGLE_SIGN = -1` yapın. (#50'den önceki kuralda bu adım "sağına"ydı; eski kurala göre ayarlanmış bir kartta `ANGLE_SIGN` ters çevrilmelidir.)
4. Arabayı elle sağa itin: `x` artmalıdır. Artmıyorsa `X_SIGN = -1` yapın.
5. Motor yönü (ham gerilim komutu yoktur): **KALİBRE ET**'e basın, bir eliniz Esc'de. Araba **sola** gitmelidir. Sağa giderse ya da hızlanarak kaçarsa cihaz kendisi durur (`homing_wrong_side` / `homing_runaway`): motor kablolarını ters çevirin (x yönü 4. adımda doğrulandıysa). Homing başarıyla bittikten sonra Sürtünme Ölç ile de görebilirsiniz: önce +x'e (sağa) gider. Uç sensörsüz derlemede (`END_SENSORS 0`) KALİBRE ET arabayı hareket ettirmez; motor yönünü o zaman Sürtünme Ölç'ün ilk hareketiyle kontrol edin (Esc hazırda).

## 3. ESP32 → PC mesajları

### 3.1 Telemetri (varsayılan 200 Hz)
```json
{"n":1234,"t":12.3400,"x":0.01230,"dx":-0.0410,"th":0.00310,"dth":0.1200,"u":1.250,"mode":"BALANCE"}
```
| Alan | Tür | Açıklama |
|---|---|---|
| `n` | tamsayı | Sıra numarası; her telemetride 1 artar. PC kayıp satırları bununla sayar |
| `t` | s | Açılıştan beri geçen süre (kontrol döngüsü saati) |
| `x`, `dx` | m, m/s | Araba konumu ve kestirilen hızı |
| `th`, `dth` | rad, rad/s | Sarkaç açısı ve kestirilen açısal hızı |
| `u` | V | Motora uygulanan giriş (doyum sonrası) |
| `mode` | metin | `IDLE`, `HOMING`, `WAIT`, `SWING_UP`, `BALANCE`, `FAULT`, `FRICTION` (sürtünme ölçümü), `STEP` (basamak testi, sistem tanılama) |
| `gy` | rad/s | **İsteğe bağlı** (#50 Aşama 5): yalnız `USE_MPU6050 1` ile derlenmiş ve jiroskobu çalışan firmware'de. MPU6050 açısal hızı, kalibrasyon bias'ı çıkarılmış, işareti θ ile aynı (sarkaç sola dönerken pozitif). `dth` kontrolcünün kullandığı kestirimdir: türev bölgesinde `gyro_mix` karışımı, Kalman bölgesinde Kalman |

Geriye uyumluluk: ilk taslaktaki `{"t":1.25,"theta":0.05,"x":0.12}` biçimi de kabul edilir. Eksik alanlar 0 sayılır.

### 3.2 Olaylar
| Mesaj | Ne zaman |
|---|---|
| `{"evt":"boot","fw":"ref-1.2","theta":"sol","Ts":0.002,"lqi":1}` | Açılışta. `lqi`: cihaz `set_gain`'in `Ki` alanını ve `lqi_ulim`'i anlıyor (yalnız yetenek bildirimi; LQI'nin açık olduğu anlamına gelmez). `theta`: cihazın θ işaret kuralı (`"sol"`: θ > 0 sarkaç sola yatık, #50; ping yanıtında da var). Bu alanı taşımayan ya da başka değer bildiren cihaza (θ sağa + kullanan eski firmware) ve cihaz bilgisi henüz gelmemişken PC K ve ayarları **göndermez** (yalnız swing-up açık/kapalı anahtarı gider) ve uyarır; böyle bir cihazdan alınan kayıtların başlığına `cihaz_theta_pozitif: sag` yazılır (okurken yalnız θ, θ̇ sütunları çevrilir). Cihaz bilgisi gelmeden kayıt başlatılmaz. Firmware boot satırından önce boş bir satır (`\n`) basar: ESP32'nin 115200 baud'daki ROM açılış mesajı 921600'de çöp olarak görünür ve PC çöpü `{`'den önce keser. İlk telemetri satırı ancak ilk gerçek ölçümden sonra gelir. PC sıra sayacını ve grafiği sıfırlar, Ts'yi kontrol eder, K ve ayarları **yeniden yükler** (cihaz resetlenince PC'den gelen ayarlar kaybolur) Açılışta uç sensörü zaten etkinse `limit` / `sensor_mismatch` olayları gerçek kartta `calib`'den önce, sanal ESP32'de sonra gelir (aynı olaylar; sıra önemli değildir). |
| `{"evt":"friction","ok":true,"v_pos":0.51,"v_neg":0.47,"v_c":0.49,"slope":8.6}` | Sürtünme ölçümü bittiğinde. `v_c`: kayma sürtünmesini yenen gerilim [V] (iki yönün ortalaması), `slope`: (β + b)/α [V·s/m]. Başarısızsa `{"ok":false,"reason":"…"}`, mod IDLE'a döner |
| `{"evt":"step","ok":true,"V":3.0,"dur":0.5}` | Basamak testi bittiğinde (araba iki yönde durdu, mod IDLE'a döndü). Başarısızsa `{"ok":false,"reason":"sarkaç sallandı"}` / `"araba durmadı"`. Veri telemetridedir (`mode` = `STEP`, `u` = uygulanan gerilim); çözümleme `tools/sistem_tanilama.py` |
| `{"evt":"calib","ok":true}` | Açı kalibrasyonu bittiğinde (açılışta ve `calib` komutundan sonra). `ok:false` → `start` reddedilir. `USE_MPU6050 1` ve jiroskop çalışıyorsa `"gyro_bias":0.01234` [rad/s] alanı da gelir: `calib` jiroskop sıfırını da ölçer (sarkaç aşağıda ve hareketsiz, 200 örnek, ~0.2 s). Açı kalibrasyonu başarısızsa (`ok:false`, sarkaç hareketliydi) bias güncellenmez, eskisi kalır |
| `{"evt":"gyro","ok":false}` | `USE_MPU6050 1`: MPU6050 açılışta yanıt vermedi (`WHO_AM_I`), art arda 3 kez okunamadı, resetlenmiş bulundu (100 ms'de bir okunan PWR_MGMT_1 ≠ 0x01: güç kesintisinden sonra uykuda) ya da değeri AS5600 türevinden 50 ms boyunca 3 rad/s'den fazla saptı. **Bir kez** gelir; **FAULT olmaz** (jiroskop yedek sensör, motor durmaz): karışım 0'a düşer (yalnız AS5600 türevi), telemetride `gy` alanı kalkar. Yeniden denemek için kart resetlenir |
| `{"evt":"limit","side":"L"}` / `"R"` | Uç sensörü ilk etkinleştiğinde (`END_SENSORS 1`: tek sensör) |
| `{"evt":"limit","side":"L","stage":"opt"}` / `"hard"` | `END_SENSORS 2` (#50 Aşama 4): iç kademe optik (`opt`) ya da dış kademe mikro switch (`hard`) ilk etkinleştiğinde |
| `{"evt":"sensor_mismatch","side":"L"}` / `"R"` | `END_SENSORS 2`: mikro switch basıldı ama aynı taraftaki optik görmüyor. Optik arızalı, kablosu yanlış ya da kaymış olabilir; denemeden önce kontrol edin (arayüz uyarı olarak yazar) |
| `{"evt":"homed"}` | Homing tamamlandığında |
| `{"evt":"fault","reason":"…"}` | FAULT moduna geçildiğinde, **bir kez**. Sebepler: `estop`, `rail` (yazılımsal ray sınırı), `limit` (çalışırken uç sensörü; `END_SENSORS 2`'de iç kademe optik), `hard_limit` (`END_SENSORS 2`: çalışırken dış kademe mikro switch → optik kaçırıldı ya da arızalı), `homing_overrun` (`END_SENSORS 2`: homing'de mikro switch'e gelindi → homing referansı olan optik görmedi), `sensor` (AS5600 art arda 3 kez okunamadı), `homing_timeout` (20 s), `homing_wrong_side` (homing'de sağ switch → motor/enkoder yönü ters; sağ sensör sürekli "basılı" okunuyorsa da çıkar: kopuk kablo, NO/NC karışıklığı), `homing_travel` (rayın 2 katından fazla yol → sol sensör hiç tetiklenmiyor: bayrak/switch hizasız, sensör "basılmamış"ta takılı ya da NO switch; önerilen NC/TCST2103 bağlantısında kopuk kablo "basılı" okunur, o durum `homing_switch`), `homing_switch` (homing'de sola dayandıktan sonra 5 cm sağa gidildiği hâlde sol sensör hâlâ "basılı", ya da `END_SENSORS 2`'de optikten geri çekilirken 5 cm'de optik bırakmadı: kopuk kablo ya da takılı sensör; böyle bir sıfır yanlış olurdu), `link` (hareketli modda 1 s boyunca PC'den hiç satır gelmedi: USB koptu ya da program kapandı; bkz. §4 `hb`), `homing_runaway` (homing'de \|ẋ\| > 0.3 m/s ya da gerilim 0.3 s'den uzun doyumda) |

### 3.3 Komut yanıtları
`hb` dışındaki her komut **sırayla** tam olarak bir yanıt alır; PC yanıtı bekleyen en eski komutla eşleştirir. Bozuk ya da çok uzun satıra `{"ack":"?","ok":false,...}` döner ve o satırın yerini tutar. Bilinen sınırlama: yanıtsız `hb` satırı yolda bozulursa onun `"?"` yanıtı bekleyen en eski gerçek komutu tüketir; o komut arayüzde "uygulanmadı" görünür (cihaz davranışı etkilenmez, olasılık çok düşük): `{"ack":"start","ok":true}` veya `{"ack":"start","ok":false,"msg":"önce home (kalibrasyon) yapılmalı"}`.
`ok:true` yalnızca komut gerçekten uygulanacaksa döner; cihaz o anki modda komutu kabul etmiyorsa `ok:false` ve sebep gönderir. Yanıt ek alan taşıyabilir (ör. `ping`).

## 4. PC → ESP32 komutları

| Komut | Örnek | Etki |
|---|---|---|
| `ping` | `{"cmd":"ping"}` | `{"ack":"ping","ok":true,"msg":"pong","Ts":0.002,"fw":"ref-1.2","theta":"sol","lqi":1,"homed":false,"angle_ok":true}`. `lqi`: boot'taki gibi LQI yeteneği. `USE_MPU6050 1` ile ayrıca `"gyro":true/false` (jiroskop çalışıyor mu) ve `"i2c_us":…` (açılıştan beri ölçülen en uzun AS5600 + MPU6050 okuma süresi, µs); bu iki alan da `angle_ok` gibi açılış kalibrasyonu bitene kadar gönderilmez. `angle_ok` açılış kalibrasyonu bitene kadar (~1.1 s, MPU6050 ile ~1.4 s) **gönderilmez** (alanın yokluğu "başarısız" demek değildir; sonuç `calib` olayıyla gelir). PC bağlanınca gönderir; `Ts` tasarımdakiyle aynı değilse K **gönderilmez** |
| `hb` | `{"cmd":"hb"}` | **Bağlantı bekçisi, yanıtsız.** PC bağlıyken 0.25 s'de bir gönderir (`protocol.py::HB_PERIOD_S`); arayüzde okuyucu thread'inden gider, uzun bir hesap arayüzü dondursa da kesilmez. Cihaz HOMING, SWING_UP, WAIT, BALANCE veya FRICTION modundayken **1 s** (`LINK_TIMEOUT_S`, firmware `LINK_TIMEOUT_MS`) boyunca hiç komut satırı almazsa motoru keser: FAULT `link`. IDLE/FAULT'ta denetlenmez (STEP'te denetlenir). Herhangi bir komut satırı da sayacı sıfırlar |
| `home` | `{"cmd":"home"}` | Yalnız IDLE/FAULT modunda. Yeni homing başlarken önceki kalibrasyon geçersiz sayılır (homing yarıda `stop` edilirse `start` reddedilir). Araba sola gider, sol referans sensörde sıfırı ayarlar, sonra ortaya döner. `END_SENSORS 1`'de sensör zaten etkinse sıfır hemen alınır; `END_SENSORS 2`'de sol optik zaten etkinse (araba optik ile uç arasında) araba önce sağa çekilir, optik bırakıldıktan sonra 1 cm daha gider ve kenara yeniden yaklaşır (sıfır kaymasın). Referans: `END_SENSORS 1`'de ray sonundaki sensör (x = −rail_half); `END_SENSORS 2`'de iç kademe optik, mikro switch'ten `OPT_FROM_END_M` (3 cm) içeride (x = −rail_half + 0.03). Güvenlik: bkz. 3.2 `homing_*` hataları. `END_SENSORS 2`'de mikro switch basılıyken `start`, `home`, `friction` ve `step` **her modda reddedilir** ("sol/sağ mikro switch basılı: arabayı elle uçtan uzaklaştırın"). **Sensörsüz derlenmiş firmware'de (`END_SENSORS 0`):** araba hareket ettirilmez; elle ortaya konmuş araba durağansa (\|ẋ\| ≤ 0.01 m/s, değilse ret) bulunduğu nokta x = 0 olur, IDLE'da kalınır ve `homed` olayı gelir; `limit` olayı ve `limit`/`homing_*` hataları oluşmaz. Gerçek kartta açılış kalibrasyonu bitene kadar (`calib` olayı) reddedilir. |
| `calib` | `{"cmd":"calib"}` | Yalnız IDLE modunda. Sarkaç aşağıda ve hareketsizken açı sıfırını yeniden bulur (açılıştaki kalibrasyon başarısız olduysa) |
| `friction` | `{"cmd":"friction"}` | Yalnız **IDLE**'da, homing ve açı kalibrasyonu yapılmışsa; araba ray ucundan en az 0.23 m uzakta ve duruyor, sarkaç aşağıda ve hareketsiz olmalı. Gerilim 1 V/s ile artırılır; araba hızı 4–10 cm/s iken (gerilim, hız) çiftlerine doğru oturtulur, önce +x sonra −x (yön başına ≤ 8 cm + yumuşak duruş). Sonuç `friction` olayıyla gelir. `stop` iptal eder, `estop` FAULT'a geçirir. Ayrıntı: `pendulum_lab/control/friction.py`. Gerçek kartta açılış kalibrasyonu bitene kadar (`calib` olayı) reddedilir. |
| `step` | `{"cmd":"step","V":3.0,"dur":0.5}` | **Sistem tanılama** (`docs/sistem_tanilama.md`): açık çevrim gerilim basamağı. `V` 0.5–6 V (ve ≤ `u_max`), `dur` 0.05–1 s; geçersizse `ok:false` ("V aralık dışı [0.5, 6.0] V", "V, u_max'ı aşamaz", "dur aralık dışı [0.05, 1.0] s"). Kabul kuralları `friction` ile aynı (yalnız IDLE, homing ve açı kalibrasyonu yapılmış, mikro switch basılı değil, sarkaç aşağıda ve hareketsiz, araba duruyor), yalnız araba ray ucundan en az 0.20 m uzakta olmalı. Dizi: +V `dur` saniye (ya da 12 cm yol) → 0 V (sürücü açık, zıt EMK frenler) araba 0.3 s boyunca 2 mm'den az hareket edene kadar (en çok 3 s) → −V aynı → 0 V → `step` olayı, IDLE. Ray sınırı, uç sensörleri, bağlantı bekçisi ve `estop` FRICTION'daki gibi; sarkaç aşağıdan 0.6 rad'dan fazla saparsa iptal. `stop` iptal eder. Sabitler: `pendulum_lab/control/step_test.py` |
| `start` | `{"cmd":"start"}` | Yalnız **IDLE** modunda, homing ve açı kalibrasyonu yapılmışsa. FAULT'tan doğrudan başlatılamaz (önce `stop`). Araba ray ucuna 0.10 m'den yakınsa veya 0.2 m/s'den hızlı gidiyorsa reddedilir. Swing-up açıksa SWING_UP, kapalıysa WAIT. Gerçek kartta açılış kalibrasyonu bitene kadar (`calib` olayı) reddedilir. |
| `stop` | `{"cmd":"stop"}` | IDLE moduna geçer, sürücü kapatılır (araba elle itilebilir). Homing'i de iptal eder |
| `estop` | `{"cmd":"estop"}` | FAULT moduna geçer, sürücü EN pini düşürülür. Aynı anda gelen diğer komutları **ezer**. Arayüzde **Esc** tuşu (açık bir pencere varken de çalışır) |
| `set_gain` | `{"cmd":"set_gain","K":[-9.83,-46.64,101.47,14.36]}` | LQR kazancı (örnek: `config/params.json` ile; θ sola + kuralında θ, θ̇ kazançları pozitiftir, #50). Çalışırken de değiştirilebilir. **İsteğe bağlı `"Ki"`** (LQI integral kazancı, sonlu, \|Ki\| ≤ 10⁴; `protocol.py::KI_LIMIT`): `{"cmd":"set_gain","K":[-49.7,-59.6,122.4,17.5],"Ki":-31.04}`. `Ki` yoksa (ya da `null`) cihaz Ki'yi **0** yapar (saf LQR); Ki'siz mesaj eskisiyle birebir aynıdır. Ki, K0 ile aynı işaretlidir (θ sola + kuralında negatif). Ki değişince integratör sıfırlanır. Geçersiz Ki'de K de uygulanmaz |
| `set_param` | `{"cmd":"set_param","catch_deg":15,"release_deg":30}` | Aşağıdaki tablo |

**Yalnız sanal ESP32 (firmware'de yok, gerçek kart `ok:false` döner):** `{"cmd":"kick","F":1.2,"dur":0.05,"at":"pole"}` F newton yatay kuvveti `dur` saniye uygular; `at`: `"pole"` sarkacın ağırlık merkezine (varsayılan), `"cart"` arabaya (Matlab'daki "Apply push" gibi) (F: ±20 N, dur: 0.001–2 s; Analiz sekmesindeki dürtmeyle aynı model; eski biçim `{"cmd":"kick","dth":1.0}` θ̇'ye anlık ekler ve hâlâ kabul edilir); `{"cmd":"pause","on":1}` / `"on":0` fiziği ve kontrolü dondurur / sürdürür (telemetri son değerlerle akmaya devam eder); `{"cmd":"reset","th0_deg":180}` IDLE'a döner, duraklatmayı kaldırır ve sarkacı θ₀ açısında durağan koyar. Liste: `protocol.py::SIM_ONLY_COMMANDS`.

`set_param` alanları (bir mesajda birden fazla alan olabilir). **Ya hepsi uygulanır ya hiçbiri:** tek bir alan geçersizse mesajın tamamı reddedilir. Aralıkların tek kaynağı `pendulum_lab/comm/protocol.py::SET_PARAM_LIMITS`'tir; firmware'deki `PARAM_LIMITS` tablosunun aynı olduğunu bir test denetler.

| Alan | Aralık | Anlamı |
|---|---|---|
| `catch_deg` | 1–45 | \|θ\| bu değerin altına inince LQR devreye girer |
| `release_deg` | 2–90 | \|θ\| bu değeri aşınca LQR bırakılır. Her zaman `catch_deg < release_deg` olmalı (histerezis) |
| `catch_dth` | 0.5–50 | LQR'a girişte \|θ̇\| sınırı [rad/s] (varsayılan 5) |
| `catch_x` | 0.01–1 | LQR'a girişte araba konum sınırı \|x\| [m] (varsayılan 0.4: ray ±0.4 m iken kısıtlamaz; ray daha uzunsa artırılmalı) |
| `catch_dx` | 0.01–5 | LQR'a girişte araba hız sınırı \|ẋ\| [m/s] (varsayılan 2: kısıtlamaz) |
| `swingup` | 0/1 | 0 ise sarkaç elle kaldırılana kadar beklenir (WAIT). Deneme sırasında değiştirilirse hemen uygulanır: SWING_UP ↔ WAIT (BALANCE'ı etkilemez; düşünce hangisine döneceğini belirler) |
| `k_E` | 0–10000 | Swing-up enerji kazancı |
| `a_max` | 0–50 | Swing-up ivme sınırı [m/s²] |
| `k_x`, `k_v` | 0–1000 | Swing-up araba merkezleme kazançları |
| `E_ratio` | 0.5–1.5 | Swing-up hedef enerji oranı: aşağıdan ölçülen hedef enerji / dik konum enerjisi (2mgl). 1 = tam dik konum |
| `x_ref` | ±0.3 | Dengedeyken arabanın hedef konumu [m]. Cihaz ayrıca \|x_ref\| ≤ rail_half − 0.1 şartını arar |
| `u_max` | 0–48 | Giriş doyumu [V]. Cihaz besleme geriliminden büyük değeri reddeder |
| `telemetry_hz` | 1–500 | Telemetri hızı |
| `gyro_mix` | 0–1 | MPU6050 karışımı γ (#50 Aşama 5; varsayılan 0): türev bölgesinde (\|θ\| > release ya da Kalman kapalı) θ̇ = γ·ω_gyro + (1 − γ)·θ̇_türev (mekatronik raporu Denklem 8.5). Kalman bölgesinde Kalman aynen kalır. `USE_MPU6050 0` firmware'de ya da jiroskop devre dışıyken kabul edilir ama etkisizdir |
| `lqi_ulim` | 0–24 | LQI integral katkısının sınırı \|Ki·z\| [V] (varsayılan 3; anti-windup). Yalnız `lqi` bildiren cihaza gönderilir (eski firmware bilinmeyen alanı reddeder). 0 integrali fiilen kapatır |
| `fc_volt` | 0–6 | Coulomb sürtünme telafisi, **gerilim** olarak [V] (yalnız swing-up'ta; homing telafi kullanmaz, sürtünmeyi integralle yener). Sürtünme ölçümünün sonucu (`v_c`). Cihaz kuvvete fc_volt·α ile çevirip yine α'ya bölerek uyguladığı için motor sabitlerindeki hata etkilemez. Bağlanınca PC, parametrelerdeki T_f'den hesaplayıp gönderir |

## 5. Mod makinesi

```
           home            homed
  IDLE ──────────▶ HOMING ───────▶ IDLE
   ▲  │ start (homed): swingup=1 → SWING_UP, swingup=0 → WAIT
   │  ▼
   │ SWING_UP ◀── swingup=1 / swingup=0 ──▶ WAIT          (deneme sırasında hemen uygulanır)
   │    │                                     │
   │    └──────── yakalama şartı ─────────────┴──▶ BALANCE
   │                                                │
   │    SWING_UP (swingup=1) / WAIT (swingup=0) ◀───┘ |θ| > release
   │
  stop        FAULT'a geçiş (motor kapalı):
                • estop: her modda
                • sensör hatası: IDLE dışındaki her modda
                • |x| > rail_half − 3 cm: WAIT, SWING_UP, BALANCE, FRICTION, STEP
                • uç sensörü (limit; END_SENSORS 2'de optik): WAIT, SWING_UP, BALANCE, FRICTION, STEP
                  (homing'de: homing_* hataları)
                • END_SENSORS 2, mikro switch (hard_limit): IDLE ve FAULT dışındaki her modda;
                  homing'de homing_overrun
                • 1 s PC sessizliği (link): HOMING, WAIT, SWING_UP, BALANCE, FRICTION, STEP

           friction (homed)        bitti / stop
  IDLE ───────────────────▶ FRICTION ─────────────▶ IDLE   (sonuç: friction olayı)
           step (homed)            bitti / stop
  IDLE ───────────────────▶ STEP ─────────────────▶ IDLE   (sonuç: step olayı)
```

Yakalama şartı (`Supervisor.can_catch`): |θ| < catch_deg, |θ̇| < catch_dth, |x| < catch_x ve |ẋ| < catch_dx.
FAULT modundan `stop` (→ IDLE) veya `home` ile çıkılır; `start` FAULT'ta reddedilir. `END_SENSORS 2`'de mikro switch basılıyken `home` de reddedilir: önce araba elle uçtan uzaklaştırılır. Gerçek kartta açılış kalibrasyonu (~1.1 s, MPU6050 ile ~1.4 s; `calib` olayı gelene kadar) sürerken `start`, `home` ve `friction` reddedilir ("açılış kalibrasyonu sürüyor"); sanal ESP32'de bu bekleme yoktur.

## 6. Homing'i kim başlatır?
Güç gelince ESP32 IDLE modunda bekler. Homing yalnızca PC'den gelen `home` komutuyla ("KALİBRE ET" butonu) başlar. `start` komutu homing yapılmadan reddedilir. Araba açılışta kendiliğinden hareket etmez.
Firmware varsayılanı `END_SENSORS 1` (her uçta tek sensör); `home` sol sensörü bularak otomatik kalibre eder. Mekatronik raporunun önerdiği iki kademeli düzen (içte optik, dışta mikro switch; Bölüm 8.4) `END_SENSORS 2` ile seçilir. Sensörler takılmadan denenecekse `END_SENSORS 0` ile derlenir ve `home` elle ortalamaya döner (bkz. §4 `home`). Eski ad `LIMIT_SWITCHES` hâlâ çalışır (derleme uyarısıyla).

## 7. Hız bütçesi
| Kalem | Değer |
|---|---|
| Telemetri satırı | ~95 bayt (`USE_MPU6050 1`: `,"gy":-12.3456` ile ~110 bayt) |
| 921600 baud kapasitesi | ~92 000 bayt/s → ~950 satır/s |
| Varsayılan telemetri | 200 Hz → bant genişliğinin ~%21'i (jiroskopla ~%24; 500 Hz'de ~%60) |
| PC tarafı çözümleme | satır başına ~5 µs (ayrı thread) |
| Kontrol döngüsü | 500 Hz (Ts = 2 ms), **ESP32 üzerinde**. Telemetri kontrolü hiç bekletmez |
| Ts kuralı | Tam sayı milisaniye, 1–20 ms (FreeRTOS 1 ms tik). `gains.h` başka değeri reddeder |
