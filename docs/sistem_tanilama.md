# Sistem tanılama: parametreleri ölçümden çıkarma

`config/params.json` şu an mekatronik tasarım değerlerini taşıyor (`placeholder: true`). Hassasiyet analizi (`docs/hassasiyet_raporu.md`) en kritik parametreleri **l, Kt/Ke, dişli oranı, kasnak yarıçapı ve T_f** olarak buldu. Bu belge, düzenek kurulunca bunları birkaç ölçümle bulup `params.json`'a yazmanın adımlarını anlatır.

Araçlar:

| Parça | Yer |
|---|---|
| Basamak testi komutu (cihazda) | `{"cmd":"step","V":3.0,"dur":0.5}`, mod `STEP` (`docs/protokol.md` §4) |
| Ortak test mantığı | `pendulum_lab/control/step_test.py` (firmware `StepTest` birebir aynı, test denetler) |
| Kestirim | `pendulum_lab/analysis/sysid.py` |
| Komut satırı aracı | `tools/sistem_tanilama.py` |
| Arayüz | Canlı İzleme sekmesi → **Basamak Testi** (gerilim ve süre kutularıyla) |
| Testler | `tests/test_sysid.py` (sentetik veriyle geri bulma) |

## Ne ölçülür, nasıl?

**Araba + motor.** Motora açık çevrim sabit gerilim verilir, enkoderden konum kaydedilir. Model:

`M_t·ẍ = α·V − b_t·ẋ − F_c·sgn(ẋ)`,  `M_t = M + m + J_rotor·N²/r²`,  `b_t = β + b`

Konum yanıtı yalnız `α/M_t`, `b_t/M_t`, `F_c/M_t` oranlarını belirler; bu yüzden **kütleler tartılır**. α ile F_c'yi ayırmak için **en az iki farklı gerilim** gerekir. Araç, modeli kayıttaki gerilimle simüle edip ölçülen konuma oturtur (çıkış hatası en küçük kareler) ve iki yönün sürtünmesini ayrı verir. Sonra:

* R ölçüldüyse: `Kt = Ke = α·R·r/N`, `β = α²·R`, `b = b_t − β`, `T_f = F_c·r/N`.
* R ölçülmediyse R ve b dosyadaki gibi kalır; Kt ve Ke ölçülen α ve β'yı verecek şekilde seçilir (model aynı davranır, ama Kt ≠ Ke çıkabilir). R'yi ölçmek önerilir.

Dişli oranı N ve kasnak yarıçapı r **kestirilmez**: diş sayısı ve redüktör etiketinden bilinir. Ama enkoder ölçeği (`X_PER_COUNT`) bunlara bağlıdır; yanlışsa bütün konumlar ölçeklenir. Bu yüzden 2. adımda cetvelle kontrol edilir.

**Sarkaç.** Motor kapalıyken (IDLE, sürücü kapalı) serbest salınım kaydedilir. Sönümlü sinüs oturtularak `ω_n` (küçük genliğe düzeltilmiş) ve sönüm `σ` bulunur; `ω_n² = m·g·l/J`, pivot sönümü `c = 2·σ·J`.

Önemli: bu sarkaçta `I ≈ m·l²` (çubuk + uç kütlesi), yani periyot l'ye göre en küçük değerine yakın; **frekans l'ye neredeyse duyarsızdır**. Salınım J'yi (ve dinamiği belirleyen `J/(m·l)` oranını) çok iyi verir, ama l'yi tek başına veremez. l için iki yol:

1. **Önerilen:** l'yi doğrudan ölçün (sarkacı pivot ekseni dışında, bıçak sırtı ya da ince çubuk üzerinde dengeleyin; denge noktasının pivota uzaklığı l). Sonra `J = m·g·l/ω²`, `I = J − m·l²`.
2. l ölçülemiyorsa: ikinci bir salınım kaydı, pivottan bilinen `L` uzaklığa bilinen `Δm` eklenerek. `L`, eşdeğer boydan (`J/(m·l)` ≈ 22 cm) uzak olmalı: **pivota yakın (≈ 5 cm)** ya da çubuğun ucuna. Eşdeğer boya eklenen kütle frekansı değiştirmez; araç bu durumda uyarır.

## Hazırlık (bir kez)

1. **Tartın:** araba (sarkaç sökülü, kayış/kasnak payı dahil — `params.json`'daki `M` tanımı: araba + 0.26 kg kayış + 0.025 kg kasnaklar), sarkaç (uç kütlesi takılı, kullanılacak hâliyle) → `M`, `m`. Mutfak terazisi (1 g) yeter.
2. **Enkoder ölçeği:** KALİBRE ET'ten sonra, IDLE'da arabayı elle cetvel boyunca tam 20 cm itin. Telemetrideki x değişimi 20 cm ± 1 mm olmalı. Değilse `ENC_CPR_MOTOR`, `MOTOR_GEAR` ya da kasnak diş sayısı yanlıştır; önce onu düzeltin (her şey bu ölçeğe dayanır).
3. **R:** motor kablolarını sürücüden çıkarın, multimetreyle sargı direncini ölçün; mili elle biraz çevirip birkaç okuma alın, **en küçük** değeri kullanın (fırça teması). Oda sıcaklığında ölçün.
4. **l** (önerilen yol): sarkacı söküp bıçak sırtında dengeleyin, denge noktasının pivot eksenine uzaklığını kumpasla ölçün.

## Ölçüm 1 — basamak testi (araba/motor)

1. Arayüzü bağlayın, **KALİBRE ET**; araba ortada dursun, sarkaç aşağıda hareketsiz.
2. **● Kaydı Başlat.**
3. Canlı İzleme → gerilim **2.0 V**, süre **500 ms** → **Basamak Testi**. Araba önce sağa sonra sola en çok 12 cm gider; elinizi Esc'de tutun. Olay günlüğünde `step ok=True` görünmeli. Arayüz test süresince telemetriyi 500 Hz'e alır (gerilim geçişleri kayıtta tam görünsün), `step` olayında 200 Hz'e döndürür. (Araç 200 Hz kayıtla da çalışır, uyarı verir.)
4. Araba ortaya yakın değilse KALİBRE ET ile ortalayın (ya da elle), sonra **3.5 V** ve **5.0 V** ile tekrarlayın. Hepsi aynı kayıtta olabilir.
5. **■ Kaydı Durdur.**

Güvenlik: test yalnız IDLE'da, homing ve açı kalibrasyonu yapılmışken, araba ortada (|x| ≤ rail_half − 0.20 m) ve dururken, sarkaç aşağıda hareketsizken başlar; mikro switch basılıysa reddedilir. Çalışırken yazılımsal ray sınırı, uç sensörleri, bağlantı bekçisi (1 s) ve acil stop FRICTION'daki gibi geçerlidir; sarkaç aşağıdan 0.6 rad'dan fazla saparsa test iptal edilir. Yön başına yol 12 cm ile sınırlıdır. Gerilim 6 V ve `u_max` ile sınırlı.

Kötü sonuç belirtileri: grafikte model hızı ölçülenle tutmuyor, `rmse` > 1 mm, iki yönün sürtünmesi %30'dan fazla farklı (ray hizası, kayış gerginliği), b negatif çıkıyor (R ya da M_t hatalı).

## Ölçüm 2 — serbest salınım (sarkaç)

1. Araba IDLE'da (sürücü kapalı); dişli kutusu arabayı tutar, tutmuyorsa arabayı ray üzerinde elle sabit tutun (araç arabanın 2 mm'den fazla kaydığını uyarır).
2. **● Kaydı Başlat**, sarkacı aşağıdan ~10–15° saptırıp bırakın, en az **20 s** bekleyin, **■ Kaydı Durdur**. Daha büyük genlik kullanılmaz (araç 15°'nin üstünü atar; küçük genliğe düzeltme zaten yapılır).
3. (İkinci kayıt yolu) Pivottan `L` uzağa `Δm` (ör. 30 g, L ≈ 5 cm) bantlayıp aynısını tekrarlayın; sonra kütleyi çıkarın.

## Çözümleme

```powershell
python tools/sistem_tanilama.py --basamak kayitlar/basamak.csv --M 1.28 --m 0.105 --R 9.1 --salinim kayitlar/salinim.csv --l 0.099 --yaz config/params_olculen.json
```

* Yalnız araba: `--basamak ... --M ... --R ...`; yalnız sarkaç: `--salinim ... --l ...`.
* l yerine iki kayıt: `--salinim s1.csv --ikinci s2.csv --dm 0.030 --L 0.05`.
* Birden çok basamak kaydı: `--basamak a.csv b.csv`.
* Araç bir tablo (eski → yeni, % fark), uyarılar ve iki grafik (`tanilama_araba.png`, `tanilama_sarkac.png`, ilk kaydın klasörüne ya da `--grafik`) üretir.
* `--yaz` ayrı bir dosyaya yazar; var olan dosyanın üzerine yalnız `--uzerine-yaz` ile yazar. `placeholder` yalnız her şey gerçekten ölçüldüyse `false` olur: basamak testi + `--M` + `--R` ve salınım + `--m` + (`--l` ya da `--ikinci`). Biri eksikse dosyadaki değer kalır (arayüz yer tutucu parametrelerle K'yı gerçek karta onaysız göndermez).
* Telemetri 500 Hz satır/s ister: 921600 baud gerekir (115200/230400 baud'da sığmaz, kayıt satır kaybeder).

## Sonuçları kontrol ve kullanma

1. Grafiklerde ölçülen ve model eğrileri üst üste olmalı (araba konumunda RMSE ≲ 0.5 mm, sarkaçta artık ≲ 0.2°).
2. `V_c = F_c/α`, **Sürtünme Ölç**'ün `v_c` sonucuyla ±%10 içinde olmalı (iki bağımsız yöntem).
3. Önerilen dosyayı arayüzde **Yükle** ile açın, LQR'ı yeniden hesaplayın; önce simülasyonda deneyin.
4. Uygunsa `config/params.json` yerine koyun ve `gains.h`'yi yeniden dışa aktarın; `fc_volt` için Sürtünme Ölç'ü tekrar çalıştırın.

## Doğrulama (donanımsız)

`tests/test_sysid.py`, sanal ESP32'yi params.json'dan bilerek kaydırılmış "gerçek" parametrelerle (Kt +%12, R −%5, T_f −%20, l +%5, c 0.0008) sürer; enkoder (0.072 mm) ve AS5600 (12 bit) nicemlemesi ile Gauss gürültüsü eklenir. Araç α'yı %5, b_t'yi %10, F_c'yi %15, ω_n'yi %0.5, J'yi %1, c'yi %20 içinde; iki kayıt yöntemiyle l'yi %2 içinde geri bulur (ölçülen sapmalar bunların çok altında: α ≈ %2, F_c ≈ %1, ω_n ≈ %0.03). Sanal cihazda sarkaç bağlaşımı modellenir, kestirim modeli onu ihmal eder; α ve b_t'deki ~%2'lik sapma buradan gelir.
