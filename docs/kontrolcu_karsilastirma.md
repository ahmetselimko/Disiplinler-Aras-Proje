# Denge kontrolcüsü karşılaştırması: LQR, kutup yerleştirme, kaskad PID

Sunumdaki "neden LQR?" sorusuna sayısal cevap. **Yalnız simülasyon**; parametreler mekatronik tasarım değerleri (`config/params.json`, `placeholder: true`, ölçülmedi). Yeniden üret: `python tools/kontrolcu_karsilastirma.py` (ham sonuçlar `docs/kontrolcu_karsilastirma.json`).

## Adil kıyas nasıl sağlandı

- Dört kontrolcü de aynı `Supervisor` içinde çalışır; yalnız BALANCE modundaki denge yasası farklıdır. Mod geçişi, ray FAULT'u, ±u_max = 12 V kırpması, Ts = 2 ms aynıdır.
- Aynı simülatör (`simulate_closed_loop`, RK4 alt adımlı, uç durdurucular), aynı sensör modeli (AS5600 12-bit + enkoder kuantalaması, gürültü senaryosunda aynı tohumlar) ve aynı hız kestirimi (dik bölgede Kalman, firmware gibi).
- Swing-up kapalı (WAIT → yakalama → BALANCE): yalnız denge karşılaştırılır.
- Hepsi aynı nominal doğrusal modelle (`linearize` + `c2d`) tasarlanır; parametre hatası senaryolarında kontrolcü sabit, "gerçek" tesis saptırılır. Monte Carlo örnekleri dört kontrolcüde aynıdır.
- Sonuç üç sınıf (deney süresi 10 s): **✓ oturdu** = son 1 s boyunca BALANCE ve |θ| ≤ 2° (`evaluate_result`) ve BALANCE'tan hiç çıkmadı; **~ ayakta** = BALANCE'tan hiç çıkmadı (düşmedi, FAULT yok) ama son saniyede ±2° bandında değil (sürtünme limit çevrimi); **✗ düştü** = |θ| > 30° (BALANCE'tan çıkış), FAULT veya ray. Tam tur atıp yeniden yakalanma düşme sayılır.

## Kontrolcüler ve ayar yöntemi

| Kontrolcü | Yöntem | K (u = −K·[x, ẋ, θ, θ̇]) | Kutuplar (s düzlemi) |
|---|---|---|---|
| LQR | dlqr, Q = diag(10.0, 1.0, 100.0, 1.0), R = 0.1 | [-9.83, -46.64, 101.47, 14.36] | -22.02, -8.82, -4.29, -0.46 |
| PP-ζ0.7 | LQR kutup büyüklükleri ikişer (geometrik ortalama), ζ = 0.7 | [-9.97, -32.44, 74.43, 7.82] | -9.75+9.95j, -9.75-9.95j, -0.99+1.01j, -0.99-1.01j |
| PP-ITAE | 4. derece ITAE deseni, ω0 = 2·p_açık (PID iç döngüsüyle aynı kural) | [-811.95, -190.73, 348.57, 43.51] | -5.65+16.83j, -5.65-16.83j, -8.34+5.52j, -8.34-5.52j |
| PID kaskad | ardışık döngü kapama, ω_iç = 13.33 rad/s, bant ayrımı 20× | [-3.92, -8.27, 119.49, 3.49] | -6.45+12.85j, -6.45-12.85j, -11.19, -0.47+0.48j, -0.47-0.48j |

**Kutup yerleştirme kutupları.** LQR'nin kendi kutuplarını vermek aynı K'yı üretir (anlamsız). Bunun yerine iki "elle seçim" yapıldı; **PP-ζ0.7** LQR kutuplarını büyüklüğe göre ikişer gruplayıp her grubun geometrik ortalamasında ζ = 0.7'lik çift kullanır ("ders kitabı sönümü", aynı bant genişliği; kutup çarpımı, dolayısıyla konum kazancı K[0] LQR ile aynı); **PP-ITAE** standart 4. derece ITAE desenidir; ω0 = 2·p_açık, yani PID iç döngüsüyle aynı hız kuralı. Tasarım ayrık: `place_poles(Ad, Bd, e^{p·Ts})`.

**Kaskad PID** (θ sola pozitif): θ_ref = sat(Kpx·x + Kdx·ẋ, ±10°), u = −(Kpθ·(θ − θ_ref) + Kdθ·θ̇ + Kiθ·∫(θ − θ_ref)dt); türevler LQR'nin gördüğü aynı kestirilmiş hızlardan, integral doyumda dondurulur ve BALANCE'a girişte sıfırlanır. Ayar: klasik **ardışık döngü kapama**:
1. İç (açı) döngü: ω_iç = 2·p_açık = 13.33 rad/s; kutuplar ζ = 0.7'lik çift + −ω_iç (tam doğrusal modelde, karakteristik polinom kazançlarda afin → kesin çözüm). Gerilim sürüşünde u araba hızını belirlediği için (u→θ'nın s ≈ 0'da sıfırı var) iç döngü tek başına I terimi olmadan kararlı olamaz; Kiθ burada gereklidir.
2. Dış (konum) döngü: yavaş çift ζ = 0.7, ω_dış = ω_iç / ayrım. Ayrım büyütülerek ayrık modelde kararlı ve faz payı ≥ 30° olan ilk (en hızlı dış döngülü) değer seçildi. Tüm adaylar (faz / gecikme payı): 5× → kararsız, 8× → PM 5° / 6 ms, 10× → PM 14° / 16 ms, 15× → PM 26° / 30 ms, 20× → PM 32° / 36 ms, 30× → PM 38° / 42 ms, 50× → PM 43° / 48 ms. Seçilen: 20×, ω_dış = 0.67 rad/s. **PID'nin faz payı bu kuralın sonucudur**: daha yavaş dış döngü payı büyütür, konum dönüşünü yavaşlatır.
3. Kazançlar: Kpθ = 119.5 V/rad, Kdθ = 3.49 V·s/rad, Kiθ = 814 V/(rad·s), Kpx = 0.0328 rad/m, Kdx = 0.0692 rad·s/m.

Not: Kiθ = 0 iken kaskad PD-PD, K = [−Kpθ·Kpx, −Kpθ·Kdx, Kpθ, Kdθ] statik geri beslemesine eşittir; LQR'nin K'sı da (K[0], K[1] < 0; K[2], K[3] > 0) böyle yazılabilir (Kpθ = 101.5, Kdθ = 14.4, Kpx = 0.097, Kdx = 0.460). Yani **fark yapıda değil, ayar yönteminde**: LQR dört kazancı tek bir maliyetle birlikte seçer; klasik ardışık ayar döngüleri tek tek ve bant ayrımı varsayımıyla seçer. Ancak buradaki PID'de LQR ve PP'de olmayan bir **integral** var (5. mertebe): sürtünmeye karşı üstünlüğü (konum kazancı LQR'ninkinden küçükken) yöntemden değil bu integralden gelir; LQR'nin integralli karşılığı LQI'dir (ayrı çalışma).

## Kararlılık payları (doğrusal, ayrık, girişten kırılmış döngü, ideal durum ölçümü)

| Ölçüt | LQR | PP-ζ0.7 | PP-ITAE | PID kaskad |
|---|---|---|---|---|
| Kazanç aralığı (u → α·u kararlı) | 0.48 – 58.6 | 0.69 – 296 | 0.43 – 99.5 | 0.30 – 148 |
| Faz payı [°] | 68.3 | 42.5 | 25.6 | 32.1 |
| Kesim frekansı [rad/s] | 14.0 | 9.4 | 19.7 | 14.9 |
| Gecikme payı [ms] | 84 | 78 | 22 | 36 |

## S1 — dikten küçük açı

| Ölçüt | LQR | PP-ζ0.7 | PP-ITAE | PID kaskad |
|---|---|---|---|---|
| θ0 = 5°: başarı | ✓ | ~ | ✓ | ✓ |
| θ0 = 5°: θ oturma (±2°) [s] | 0.11 | — | 0.82 | 0.33 |
| θ0 = 5°: x oturma (±2 cm) [s] | oturmadı | oturmadı | 0.77 | 0.54 |
| θ0 = 5°: max abs(x) [cm] | 14.0 | 15.1 | 5.5 | 3.8 |
| θ0 = 5°: son 3 s max abs(θ) [°] | 0.15 | 2.08 | 0.60 | 0.75 |
| θ0 = 5°: son 3 s max abs(x) [cm] | 13.2 | 15.1 | 0.4 | 1.5 |
| θ0 = 5°: RMS u [V] / ∫u²dt [V²s] | 2.38 / 57 | 3.55 / 126 | 3.42 / 117 | 1.96 / 38 |
| θ0 = 5°: doyum süresi [s] | 0.000 | 0.000 | 0.438 | 0.000 |
| θ0 = 5°: J (LQR'nin kendi maliyeti; LQR lehine taraflı) | 6.79 | 14.23 | 13.78 | 4.09 |
| θ0 = 10°: başarı | ✓ | ✓ | ✗ | ✓ |
| θ0 = 10°: θ oturma (±2°) [s] | 0.44 | 8.40 | — | 0.33 |
| θ0 = 10°: x oturma (±2 cm) [s] | oturmadı | oturmadı | oturmadı | 7.62 |
| θ0 = 10°: max abs(x) [cm] | 14.2 | 16.2 | 14.8 | 15.3 |
| θ0 = 10°: son 3 s max abs(θ) [°] | 1.28 | 2.08 | 179.99 | 0.83 |
| θ0 = 10°: son 3 s max abs(x) [cm] | 14.2 | 15.1 | 5.4 | 3.4 |
| θ0 = 10°: RMS u [V] / ∫u²dt [V²s] | 2.86 / 82 | 3.95 / 156 | 2.84 / 81 | 2.42 / 59 |
| θ0 = 10°: doyum süresi [s] | 0.080 | 0.070 | 0.552 | 0.084 |
| θ0 = 10°: J (LQR'nin kendi maliyeti; LQR lehine taraflı) | 9.84 | 17.71 | 5067.14 | 6.89 |
| θ0 = 5°, Coulomb sürtünmesiz: başarı | ✓ | ✓ | ✓ | ✓ |
| θ0 = 5°, Coulomb sürtünmesiz: θ oturma (±2°) [s] | 0.09 | 0.10 | 0.74 | 0.27 |
| θ0 = 5°, Coulomb sürtünmesiz: x oturma (±2 cm) [s] | 2.67 | 1.78 | 0.54 | 0.44 |
| θ0 = 5°, Coulomb sürtünmesiz: max abs(x) [cm] | 4.7 | 4.9 | 5.6 | 3.8 |
| θ0 = 5°, Coulomb sürtünmesiz: son 3 s max abs(θ) [°] | 0.06 | 0.05 | 0.25 | 0.05 |
| θ0 = 5°, Coulomb sürtünmesiz: son 3 s max abs(x) [cm] | 0.4 | 0.1 | 0.1 | 0.2 |
| θ0 = 5°, Coulomb sürtünmesiz: RMS u [V] / ∫u²dt [V²s] | 0.83 / 7 | 0.77 / 6 | 2.96 / 87 | 0.95 / 9 |
| θ0 = 5°, Coulomb sürtünmesiz: doyum süresi [s] | 0.000 | 0.000 | 0.404 | 0.000 |
| θ0 = 5°, Coulomb sürtünmesiz: J (LQR'nin kendi maliyeti; LQR lehine taraflı) | 0.84 | 0.75 | 10.83 | 1.15 |

## S2/S3 — dürtme (t = 1 s, 50 ms darbe, θ0 = 0)

| Ölçüt | LQR | PP-ζ0.7 | PP-ITAE | PID kaskad |
|---|---|---|---|---|
| Sarkaca 0.3 N: başarı | ✓ | ~ | ✓ | ✓ |
| Sarkaca 0.3 N: max abs(θ) [°] | 1.5 | 2.1 | 10.4 | 1.9 |
| Sarkaca 0.3 N: max abs(x) [cm] | 13.9 | 15.3 | 6.0 | 14.4 |
| Sarkaca 0.3 N: θ toparlanma [s] | 0.00 | — | 1.12 | 0.00 |
| Sarkaca 0.3 N: doyum [s] | 0.000 | 0.000 | 0.562 | 0.000 |
| Sarkaca 0.3 N: düşmeden karşılanan en büyük darbe [N] | 0.75 | 0.70 | 0.30 | 0.62 |
| Arabaya 20 N: başarı | ✓ | ✓ | ✓ | ✓ |
| Arabaya 20 N: max abs(θ) [°] | 1.9 | 2.4 | 2.0 | 2.0 |
| Arabaya 20 N: max abs(x) [cm] | 14.2 | 15.0 | 0.9 | 1.4 |
| Arabaya 20 N: θ toparlanma [s] | 0.00 | 6.34 | 0.00 | 0.00 |
| Arabaya 20 N: doyum [s] | 0.000 | 0.000 | 0.000 | 0.000 |
| Arabaya 20 N: düşmeden karşılanan en büyük darbe [N] | 77.34 | 71.09 | 49.22 | 75.78 |

## S4 — parametre hatası (kontrolcü nominal, tesis saptırılmış; θ0 = 5°)

Tek tek ±%20 (✓ oturdu / ~ ayakta, limit çevrim / ✗ düştü):

| Ölçüt | LQR | PP-ζ0.7 | PP-ITAE | PID kaskad |
|---|---|---|---|---|
| `m` -20% (Sarkaç kütlesi) | ✓ | ~ | ✗ | ✓ |
| `m` +20% (Sarkaç kütlesi) | ✓ | ~ | ✓ | ✓ |
| `l` -20% (Pivot–ağırlık merkezi) | ✓ | ~ | ✗ | ✓ |
| `l` +20% (Pivot–ağırlık merkezi) | ✓ | ~ | ✓ | ✓ |
| `b` -20% (Araba viskoz sürtünmesi) | ✓ | ~ | ✓ | ✓ |
| `b` +20% (Araba viskoz sürtünmesi) | ✓ | ~ | ✓ | ✓ |
| `c` -20% (Pivot sürtünmesi) | ✓ | ~ | ✓ | ✓ |
| `c` +20% (Pivot sürtünmesi) | ✓ | ~ | ✓ | ✓ |
| `motor.T_f` -20% (Motor Coulomb sürtünmesi) | ✓ | ✓ | ✓ | ✓ |
| `motor.T_f` +20% (Motor Coulomb sürtünmesi) | ✓ | ~ | ✓ | ✓ |

Monte Carlo: 40 örnek, m, l, b, c, motor.T_f birlikte bağımsız tekdüze ±%20, θ0 = 5° + t = 1 s'de sarkaca 0.3 N dürtme (örnekler her kontrolcüde aynı):

| Ölçüt | LQR | PP-ζ0.7 | PP-ITAE | PID kaskad |
|---|---|---|---|---|
| Oturma (✓) oranı | 100 % | 100 % | 52 % | 100 % |
| Ayakta kalma (✓ veya ~) oranı | 100 % | 100 % | 52 % | 100 % |
| Ort. J (yalnız oturan koşular) | 8.15 | 15.37 | 14.85 | 6.79 |
| Ort. θ toparlanma (başarılılar) [s] | 0.00 | 3.93 | 0.65 | 0.02 |
| En kötü max abs(x) [cm] | 16.9 | 17.9 | 33.0 | 17.4 |
| Ort. RMS u [V] | 2.67 | 3.70 | 3.65 | 2.45 |
| Ort. doyum [s] | 0.000 | 0.000 | 0.678 | 0.000 |

## S5 — sensör gürültüsü (θ0 = 5°, her düzeyde 10 tohum)

Hücre: oturma oranı / ayakta kalma oranı / RMS u [V] / son 3 s ort. max abs(θ) [°] / son 3 s ort. max abs(x) [cm]

| Ölçüt | LQR | PP-ζ0.7 | PP-ITAE | PID kaskad |
|---|---|---|---|---|
| 0°/0mm | 100 % / 100 % / 2.38 / 0.15 / 13.2 | 0 % / 100 % / 3.55 / 2.08 / 15.1 | 100 % / 100 % / 3.42 / 0.60 / 0.4 | 100 % / 100 % / 1.96 / 0.75 / 1.5 |
| 0.1°/0.5mm | 100 % / 100 % / 3.09 / 1.19 / 12.9 | 0 % / 100 % / 3.76 / 2.10 / 15.1 | 40 % / 40 % / 5.89 / 108.35 / 7.5 | 100 % / 100 % / 2.02 / 0.76 / 1.6 |
| 0.3°/1mm | 100 % / 100 % / 4.97 / 0.66 / 10.0 | 90 % / 100 % / 4.58 / 2.09 / 15.1 | 0 % / 0 % / 3.99 / 179.96 / 19.3 | 100 % / 100 % / 2.29 / 0.74 / 1.6 |
| 1°/2mm | 70 % / 100 % / 8.92 / 2.00 / 19.2 | 0 % / 0 % / 7.07 / 166.53 / 35.4 | 0 % / 0 % / 3.80 / 179.95 / 21.0 | 100 % / 100 % / 4.16 / 0.70 / 1.9 |

## Şekiller

![θ0 = 5°, nominal tesis (Coulomb sürtünmesi dahil)](media/kontrolcu/kontrolcu_5derece.png)

![θ0 = 5°, Coulomb sürtünmesiz tesis (T_f = 0)](media/kontrolcu/kontrolcu_5derece_surtunmesiz.png)

![Sarkaca 0.3 N × 50 ms dürtme (t = 1 s)](media/kontrolcu/kontrolcu_sarkac_durtme.png)

![Dayanıklılık özeti](media/kontrolcu/kontrolcu_ozet.png)

![Gürültü → RMS gerilim](media/kontrolcu/kontrolcu_gurultu.png)

![Kutup haritası](media/kontrolcu/kontrolcu_kutuplar.png)

## Değerlendirme

Sayılar yukarıdaki tablolardan (aynı JSON); tasarım parametreleriyle, ölçülmemiş T_f ile.

**Kısa cevap ("neden LQR?").** LQR, en büyük kararlılık paylarını tek bir Q/R ayarıyla ve tasarımcı kutup seçmeden veriyor: faz payı 68° (PP-ζ 42°, PID 32°, ITAE 26°), gecikme payı 84 ms (PP-ζ 78, PID 36, ITAE 22). Düşmeden karşılanan sarkaç darbesinde de önde (0.75 N; PP-ζ 0.70, PID 0.62, ITAE 0.30 N × 50 ms). Bu fark iyi ayarlanmış kutup yerleştirmeye (PP-ζ) göre **küçük**, ITAE desenine ve klasik ayarlı PID'ye göre büyüktür. Kazanç aralığında LQR en iyi değil (0.48–59; PP-ζ 0.69–296, PID 0.30–148): üst sınırı en düşük olan LQR'dir, ama 59 kat yine de çok geniştir. LQR'nin asıl artısı yöntemdir: kutupları elle aramadan, iyi payları sistematik olarak veriyor. Elle seçimin riski de görülüyor: aynı hız kuralıyla seçilen ITAE gürültüde ve parametre hatasında düşüyor (MC %52, 0.1° gürültüde %40).

**LQR'nin zayıf kaldığı yerler.**
- *Coulomb sürtünmesi → arabada limit çevrim.* İntegral etkisi olmayan LQR ve PP-ζ arabayı ~±13–15 cm salındırıyor; x ±2 cm'ye hiç oturmuyor. PP-ζ'de bu salınım θ'yı da ±2.1°'ye taşıyor ("~"). Nominal 5° koşusunda PID x'i ~1.5 cm'de, ITAE ~0.4 cm'de tutuyor, ama farklı yollarla. PID'nin konum kazancı LQR'ninkinden küçük (3.9 / 9.8); sürtünmeyi açı **integrali** bastırıyor. İntegralsiz ITAE ise çok büyük konum kazancıyla bastırıyor (K[0] = −812). Bu sertliğin bedeli kırılganlık: 10°'de düşüyor, MC'de %52, 0.1° gürültüde %40. Sürtünmesiz tesiste fark kayboluyor: hepsi oturuyor, LQR x'i 2.7 s'de oturtuyor. Çözüm: LQI (ayrı çalışma) ya da ölçülmüş sürtünme telafisi.
- *Ölçüm gürültüsü.* LQR'nin gerilimi gürültüyle hızla büyüyor: 1°/2 mm'de RMS u 8.9 V, ±2° oturma %70 (hiç düşmedi). PID aynı gürültüde 4.2 V ile %100 oturuyor. LQR'nin hız kazançları PID'ninkinden çok büyük (ẋ: 46.6 / 8.3, θ̇: 14.4 / 3.5). Hangisinin baskın olduğu ayrıca ölçülmedi. Q/R'de hız ağırlıklarını düşürmek ya da hız kestirimini iyileştirmek bunu değiştirir.
- *J*. LQR kendi maliyetinde (5°, sürtünmeli) PID'nin gerisinde (6.8 / 4.1). Sürtünmesizde de PP-ζ'nin (0.75 / 0.84) gerisinde. J sürtünme, kestirim ve kuantalama içerdiğinden LQR'nin doğrusal optimumu burada geçerli değil.

**Sonuç.** "LQR her ölçütte en iyi" demek yanlış olur. Doğru cümle: LQR, en büyük faz/gecikme payını tek düğmeyle ve sistematik olarak veriyor. Kaybı ise integral etkisinin olmaması ve gürültüye duyarlılığı. Sunum için öneri: LQR + integral (LQI) ya da sürtünme telafisi. Sürtünme ölçülünce kıyas yeniden koşulmalı.

## Sınırlar

- Yalnız simülasyon; parametreler ölçülmemiş tasarım değerleri. Gerçek sürtünme (T_f), boşluk, kayış esnekliği ölçüldüğünde sıralama değişebilir.
- Kararlılık payları ideal durum ölçümlü doğrusal modelden; Kalman, kuantalama ve doyum dahil değil (onları simülasyon senaryoları kapsar).
- PID tek bir klasik ayar yöntemiyle ayarlandı; başka bir PID ayarı (ör. sayısal optimizasyon) LQR'ye yaklaşabilir — PD-PD yapısı LQR'nin K'sını zaten içerir. Kutup yerleştirmede de LQR'ye yakın kutup seçen biri LQR'ye yakın sonuç alır; LQR'nin farkı bu seçimi sistematik ve tek ayar düğmesiyle (Q, R) yapmasıdır.
- ✓/~ ayrımı ±2° eşiğine duyarlıdır (limit çevrim genliği eşiğe yakınsa sınıf değişir); bu yüzden son 3 s θ ve x genlikleri sayısal olarak da verildi. Oturma yalnız θ'ya bakar; x ayrı satırdadır.
- Faz payı 4000 noktalı logaritmik frekans ızgarasında interpolasyonsuz bulunur (ızgara hatası doğrulanmadı; birkaç derece içinde olması beklenir).
- m veya l değişince I sabit tutuldu (tek parametre sapması, hassasiyet aracıyla aynı yaklaşım).
