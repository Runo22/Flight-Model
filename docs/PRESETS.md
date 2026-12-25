# Hazır modeller (presets)

İki tür preset var:

* **Referans sınıfı presetler**: belirli bir uçağın yayımlanmış performansına göre ayarlandı
  ve ölçülerek doğrulandı. Oyunda "gerçekçiye yakın" davranması gereken araçlar için.
* **Genel sınıf presetler** (`fast_jet`, `airliner_jet`, `regional_turboprop`,
  `light_propeller`, `multirotor`): sınıfı temsil eden makul değerler, belirli bir uçağa göre
  ayarlanmadı.

| Preset | Referans | Sınıf |
|---|---|---|
| `single_engine_fighter()` | F-16C Block 50 | Tek motorlu, afterburner'lı savaş uçağı |
| `twin_engine_fighter()` | F-15C | Çift motorlu, afterburner'lı savaş uçağı |
| `turboprop_trainer()` | TUSAŞ Hürkuş | Yüksek performanslı turboprop eğitim / hafif taarruz |
| `jet_trainer()` | TUSAŞ Hürjet | Çift kişilik, afterburner'lı, ses üstü jet eğitim / hafif muharebe |
| `jet_uav()` | Bayraktar Kızılelma | Jet motorlu insansız savaş uçağı (ses altı) |
| `propeller_uav()` | TUSAŞ Anka-S | Tek motorlu, pervaneli MALE İHA |
| `twin_propeller_uav()` | TUSAŞ Aksungur | Çift motorlu, pervaneli, yüksek faydalı yüklü MALE İHA |
| `attack_helicopter()` | TUSAŞ T129 ATAK | Hafif / orta taarruz helikopteri |
| `heavy_attack_helicopter()` | AH-64D Apache | Ağır taarruz helikopteri |
| `transport_helicopter()` | CH-47F Chinook | Ağır nakliye helikopteri (tandem rotor), azami ağırlıkta |
| `carrier_ship()` | TCG Anadolu (L-400) | Helikopter / İHA gemisi (LHD), 27.400 t |

## Nasıl ayarlandı

1. **Veri:** kütle, kanat alanı / rotor çapı, motor itkisi / gücü ve yayımlanmış performans
   (azami hız, tırmanma, tavan, stall, kalkış/iniş mesafesi) toplandı. Kaynaklar aşağıda.
2. **Uydurma:** bilinmeyen fiziksel katsayılar (sürükleme poları, itki/güç kaybının irtifa
   ve Mach ile değişimi, helikopterde profil gücü, parazit sürükleme alanı, şanzıman sınırı)
   aynı formüllerle birden çok yayımlanmış değere aynı anda uyduruldu. Gerçekçi olmayan
   değerlere kaçmaması için katsayılar gerçek uçaklarda görülen aralıklarla sınırlandı
   (ör. F-16 için CD0 ~0.017, indüklenen sürükleme k 0.14-0.20).
3. **Ölçüm:** presetler gerçek agent'lar üzerinden uçurularak ölçüldü
   (`tests/performance.hpp`); aşağıdaki tablolar `fm_performance_report` çıktısıdır.
4. **Test:** `tests/test_presets.cpp` önemli değerleri tolerans içinde kontrol eder; ayrıca
   her preset kalkış, rota, iniş (helikopterlerde noktaya gidip iniş ve kol uçuşu) yapar.

Tabloyu yeniden üretmek için:

```sh
./build/tests/fm_performance_report                    # hepsi
./build/tests/fm_performance_report turboprop_trainer  # tek preset
```

### Uçuş zarfı ile yapay zekâ pilotu sınırları

Fizik (kütle, sürükleme, itki, güç) uçağın **yapabildiğini** belirler: azami hız, tırmanma,
tavan. Ayrı parametreler yapay zekâ pilotunun **normalde ne kadarını kullandığını**
belirler. Örneğin savaş uçakları 9 g'ye dayanır ama AI 7 g ve 70° yatışla sınırlıdır.
F-16 50.000 ft/dk tırmanabilir ama irtifa değiştirirken 25° ve 120 m/s ile tırmanır.
Bu sınırlar (`load_factor_max`, `bank_max`, `climb_angle_max`, `climb_rate_max`,
`descent_*`) oyunun ihtiyacına göre değiştirilebilir. Ölçülen performans değişmez,
yalnızca AI'nin davranışı değişir. Sıradan seyrüseferde (rota, hedefe gitme, yön değiştirme)
uçaklar sınırlarına yatmaz: `nav_bank` kullanılır (savaş uçakları 45°, yani ~1,4 g; İHA'lar
25°). `bank_max` kol uçuşu, overhead break ve ancak sert dönüşle ulaşılabilen noktalar
içindir. Roll da öyle: seyrüseferde `nav_roll_rate` (varsayılan `nav_bank`'a 3 s'de), kol
uçuşu ve overhead break'te `roll_rate_max`. Burun (pitch) hareketleri `pitch_rate_max` ile
sınırlıdır; seyrüseferde AI stall'a 1,2 pay bırakır (yük faktörü en çok stall'ınkinin
1/1,2'si), manevralarda bırakmaz.

## Sabit kanat

### `single_engine_fighter()` — F-16C Block 50 sınıfı, 12.000 kg

Veri: kanat alanı 300 ft² (27,87 m²), hava-hava yüklü kütle 26.463 lb, F110-GE-129
(afterburner'la ~29.000 lbf), 40.000 ft'te Mach 2,05, servis tavanı 50.000+ ft, tırmanma
~50.000 ft/dk, hız sınırı 800 KCAS. CLmax 1,6 = F-16'nın 25° hücum açısı sınırı.

| | Measured | Reference |
|---|---|---|
| Top speed at 40,000 ft | 1125 kt TAS (M1.96) | M2.05 |
| Top speed at sea level (with limits) | 800 kt | 800 KCAS (limit) |
| Best climb at sea level | 48,403 ft/min at 600 kt | 50,000 ft/min |
| Service ceiling (100 ft/min) | 58,728 ft | 50,000+ ft |
| Stall speed, clean / landing flaps | 128 / 117 kt |  |
| Takeoff: ground roll, lift-off, over 50 ft | 352 m, 162 kt, 680 m |  |
| Landing: approach, touchdown, roll, from 50 ft | 168 kt, 160 kt (12.6 deg AoA), 1103 m, 1527 m |  |
| Landing at 9778 kg (30% fuel): approach, touchdown, roll | 152 kt, 144 kt (12.6 deg AoA), 921 m | ~150-160 kt at 11 deg AoA, touchdown at 13 deg, ~3,000 ft roll |
| AI turn at cruise speed, 10,000 ft | 2.4 deg/s at 45 deg bank |  |
| Endurance on 3175 kg of fuel, 30,000 ft | 3 h 30 min at 467 kt, 1054 kg/h full |  |

Tepe hız, gerçekçi sürükleme değerleriyle %4 düşük kaldı. Sürüklemeyi gerçek dışı küçültmek
yerine bu bırakıldı. Kalkış afterburner'la yapılır. İniş hücum açısıyla uçulur
(`touchdown_aoa` 13°): ~11° AoA ile yaklaşma, en çok 13° ile teker koyma (kuyruk payı). Hız
ağırlıktan çıkar: dolu depoyla 168 kt, %30 yakıtla 152 kt.

### `twin_engine_fighter()` — F-15C sınıfı, 20.200 kg

Veri: kanat alanı 608 ft² (56,5 m²), yüklü kütle 44.500 lb, 2× F100-PW-220 (her biri
afterburner'la 23.770 lbf), yüksek irtifada Mach 2,5+, alçakta Mach 1,2, tavan
60.000-65.000 ft, tırmanma > 50.000 ft/dk. KAAN boyutunda çift motorlu bir uçak için de iyi
bir başlangıç.

| | Measured | Reference |
|---|---|---|
| Top speed at 40,000 ft | 1352 kt TAS (M2.36) | M2.5+ |
| Top speed at sea level (with limits) | 800 kt | M1.2 (800 KCAS) |
| Best climb at sea level | 53,252 ft/min at 598 kt | > 50,000 ft/min |
| Service ceiling (100 ft/min) | 66,802 ft | 60,000-65,000 ft |
| Stall speed, clean / landing flaps | 122 / 113 kt |  |
| Takeoff: ground roll, lift-off, over 50 ft | 316 m, 153 kt, 623 m |  |
| Landing: approach, touchdown, roll, from 50 ft | 164 kt, 157 kt (11.5 deg AoA), 1024 m, 1453 m |  |
| Landing at 15,930 kg (30% fuel): approach, touchdown, roll | 145 kt, 139 kt (11.5 deg AoA), 831 m | ~1,070 m landing (unverified) |
| AI turn at cruise speed, 10,000 ft | 2.3 deg/s at 45 deg bank |  |
| Endurance on 6100 kg of fuel, 30,000 ft | 4 h 02 min at 486 kt, 1718 kg/h full |  |

Tepe hız %6 düşük; sebep F-16'daki ile aynı. İniş hücum açısıyla, en çok 12° ile teker
koyarak (`touchdown_aoa`).

### `turboprop_trainer()` — TUSAŞ Hürkuş sınıfı, 3.300 kg

Veri: kanat alanı 16,32 m² (EASA tip sertifikası), azami kalkış ağırlığı 3.300 kg,
PT6A-68T 1.600 shp, azami hız 310 KCAS, azami seyir 288 KTAS, deniz seviyesinde tırmanma
4.370 ft/dk, tavan 34.700 ft (çoğu kaynak) / 39.270 ft (TUSAŞ broşürü), iniş düzeninde
stall 77 KCAS, 50 ft engeli aşarak kalkış 489 m, 50 ft'ten iniş 593 m, +7 / -3,5 g.

| | Measured | Reference |
|---|---|---|
| Top speed at 30,000 ft | 290 kt TAS (M0.49) | 288 KTAS max cruise |
| Top speed at sea level (with limits) | 310 kt | 310 KCAS |
| Best climb at sea level | 4440 ft/min at 127 kt | 4,370 ft/min |
| Service ceiling (100 ft/min) | 35,852 ft | 34,700-39,270 ft |
| Stall speed, clean / landing flaps | 92 / 78 kt | 77 KCAS landing config |
| Takeoff: ground roll, lift-off, over 50 ft | 319 m, 94 kt, 542 m | 489 m over 50 ft |
| Landing: approach, touchdown, roll, from 50 ft | 98 kt, 91 kt (8.2 deg AoA), 319 m, 683 m |  |
| Landing at 2919 kg (30% fuel): approach, touchdown, roll | 92 kt, 86 kt (8.3 deg AoA), 284 m |  |
| Short-field landing (4 deg approach): from 50 ft | 618 m | 593 m from 50 ft |
| AI turn at cruise speed, 10,000 ft | 4.4 deg/s at 45 deg bank |  |
| Endurance on 544 kg of fuel, 15,000 ft | 4 h 16 min at 188 kt, 139 kg/h full | 4 h 15 min at 15,000 ft (798 nm) |

Azami seyir hızı (288 KTAS) uydurmada kullanılmadı. Model 30.000 ft'te 289 kt verdi;
bu, ayardan bağımsız bir doğrulama.

Yayımlanan 593 m'lik iniş mesafesi kısa saha tekniğiyle ölçülür: 3°'den dik yaklaşma,
azami fren (Cessna 172 POH'unda 50 ft'ten teker koymaya kadar 760 ft, yani ortalama ~3,8°).
Model 4°'lik yaklaşmayla 623 m (+%5), normal 3° ILS yaklaşmasıyla 690 m verir.

### `jet_trainer()` — TUSAŞ Hürjet sınıfı, 8.200 kg (tahmin)

Veri: F404-GE-102 (afterburner'la 78,7 kN, kuru 53,1 kN), azami hız Mach 1,4, servis
tavanı 45.000 ft, tırmanma 39.000 ft/dk, +8 / -3 g, 15.000 ft'te Mach 0,9'da 5,5 g sürekli
dönüş, menzil 2.222 km (1.200 nm), faydalı yük 2.721 kg, kanat açıklığı ~9,8 m.
**Varsayımlar** (TUSAŞ ağırlıkları yayımlamadı): kütle 8.200 kg (temiz, dolu iç yakıt;
aynı motoru kullanan KAI T-50'den), kanat alanı 24,5 m², iç yakıt 1.850 kg (menzile
uyduruldu), hız sınırı 600 KCAS.

`fast_jet`'ten farkı: `fast_jet` 12 t, 110 kN, tek kişilik genel bir savaş uçağıdır. Hürjet
daha hafif ve daha az itkilidir (itki/ağırlık ~1), Mach 1,4'te kalır, kanopisi büyüktür.

| | Measured | Reference |
|---|---|---|
| Top speed at 36,000 ft | 810 kt TAS (M1.41) | M1.4 |
| Top speed at sea level (with limits) | 600 kt |  |
| Best climb at sea level | 40,034 ft/min at 591 kt | 39,000 ft/min |
| Service ceiling (100 ft/min) | 56,518 ft | 45,000 ft (operating limit) |
| Stall speed, clean / landing flaps | 116 / 106 kt |  |
| Takeoff: ground roll, lift-off, over 50 ft | 312 m, 145 kt, 603 m |  |
| Landing: approach, touchdown, roll, from 50 ft | 148 kt, 141 kt (12.5 deg AoA), 849 m, 1263 m |  |
| Landing at 6905 kg (30% fuel): approach, touchdown, roll | 136 kt, 130 kt (12.5 deg AoA), 728 m | T-50: Vref 130 kt, lands in 2,320 ft (707 m) |
| AI turn at cruise speed, 10,000 ft | 2.4 deg/s at 45 deg bank |  |
| Sustained turn at 15,000 ft, M0.9 | 5.50 g | 5.5 g |
| Endurance on 1850 kg of fuel, 30,000 ft | 2 h 33 min at 467 kt, 787 kg/h full | 2,222 km range (2 h 34 min at 240 m/s) |

Mach 1,4, tırmanma ve sürekli dönüş birlikte uyduruldu (`wave_drag`, `induced_drag_k`,
itkinin irtifa ve Mach'la değişimi). 45.000 ft yayımlanmış bir işletme sınırıdır
(kabin basınçlandırması); afterburner'la aerodinamik tavan, F-16'da olduğu gibi daha
yüksektir. Sürekli dönüş `sustained_load_factor()` ile ölçülür: tam itkide dönüşteki
fazla gücün sıfıra düştüğü yük faktörü. İniş F-16 / T-50 gibi hücum açısıyla
(`touchdown_aoa` 13°); %30 yakıtla 136 kt yaklaşma, T-50'nin Vref'i 130 kt.

### `jet_uav()` — Bayraktar Kızılelma sınıfı, 6.000 kg

Veri: azami kalkış ağırlığı 6.000 kg (2022; daha yeni kaynaklar 8.500 kg), faydalı yük
1.500 kg, kanat açıklığı 10 m, azami hız Mach 0,9 (900 km/sa), seyir Mach 0,6, tavan
12.000 m (2022) / 14.000 m. **Varsayımlar** (kamuya açık veri yok): kanat alanı 30 m²,
motor TF6000 sınıfı 26,7 kN itki, afterburner yok. Bu preset diğerlerinden daha
belirsizdir.

| | Measured | Reference |
|---|---|---|
| Top speed at 30,000 ft | 527 kt TAS (M0.89) | M0.9 |
| Top speed at sea level (with limits) | 467 kt |  |
| Best climb at sea level | 9526 ft/min at 353 kt |  |
| Service ceiling (100 ft/min) | 41,523 ft | 12,000-14,000 m |
| Stall speed, clean / landing flaps | 100 / 91 kt |  |
| Takeoff: ground roll, lift-off, over 50 ft | 560 m, 128 kt, 828 m |  |
| Landing: approach, touchdown, roll, from 50 ft | 119 kt, 111 kt (13.0 deg AoA), 650 m, 1044 m |  |
| Landing at 4705 kg (30% fuel): approach, touchdown, roll | 106 kt, 98 kt (13.2 deg AoA), 516 m |  |
| AI turn at cruise speed, 10,000 ft | 1.8 deg/s at 30 deg bank |  |
| Endurance on 1850 kg of fuel, 30,000 ft | 5 h 10 min at 354 kt, 398 kg/h full | ~5 h |

### `propeller_uav()` — TUSAŞ Anka-S sınıfı, 1.700 kg

Veri: azami kalkış ağırlığı 1.700 kg, kanat açıklığı 17,5 m, 1× TEI PD170 turbo dizel
(170 hp), azami hız 217 km/sa (117 kt), servis tavanı 30.000 ft, görev irtifası
18.000-23.000 ft, seyir hızı kaynaklara göre 75-110 kt. **Varsayım:** kanat alanı 16 m²
(açıklık oranı ~19, Predator sınıfı gibi).

**Motor:** PD170 iki kademeli turbo-şarjlıdır. 170 hp'yi 20.000 ft'e kadar korur, 30.000 ft'te
130 hp, 40.000 ft'te 90 hp verir. Bunun için motora `critical_altitude` eklendi: güç bu
irtifaya kadar sabit kalır, üstünde `density_exponent` ile düşer. 6.096 m ve 0,75 ile TEI
tablosu birebir çıkar (170 / 130 / 90 hp).

Yayımlanan 117 kt deniz seviyesinde tutturuldu ve AI'nin hız sınırı (EAS) olarak kullanıldı.
Turbo motor gücünü koruduğu için gerçek hava hızı irtifayla artar: 20.000 ft'te ~145 kt
(turbo-şarjlı pistonlu uçaklarda olduğu gibi). Varsayılan seyir 90 kt; daha hızlı uçması
için komutta hız verilebilir ya da `cruise_speed` artırılabilir (deniz seviyesinde 110 kt
gücün çoğunu kullanır, tırmanmaya az güç kalır).

| | Measured | Reference |
|---|---|---|
| Top speed at 20,000 ft | 145 kt TAS (M0.24) |  |
| Top speed at sea level (with limits) | 117 kt | 117 kt (217 km/h) |
| Best climb at sea level | 686 ft/min at 79 kt |  |
| Service ceiling (100 ft/min) | 30,085 ft | 30,000 ft |
| Stall speed, clean / landing flaps | 63 / 57 kt |  |
| Takeoff: ground roll, lift-off, over 50 ft | 449 m, 66 kt, 703 m |  |
| Landing: approach, touchdown, roll, from 50 ft | 74 kt, 70 kt (7.2 deg AoA), 283 m, 637 m |  |
| Landing at 1430 kg (30% fuel): approach, touchdown, roll | 68 kt, 64 kt (7.3 deg AoA), 239 m |  |
| AI turn at cruise speed, 10,000 ft | 5.5 deg/s at 25 deg bank |  |
| Endurance on 385 kg of fuel, 20,000 ft | 29 h 44 min at 113 kt, 16 kg/h full | 30 h |

### `twin_propeller_uav()` — TUSAŞ Aksungur sınıfı, 3.300 kg

Veri:

* Azami kalkış ağırlığı 3.300 kg, faydalı yük 750 kg.
* Kanat açıklığı 24,2 m, 2× TEI PD170.
* Seyir 180 km/sa (97 kt, üretici), azami hız 250 km/sa (135 kt; bazı kaynaklarda seyir
  olarak geçiyor).
* 750 kg faydalı yükle 25.000 ft'e kadar, 150 kg ile 35.000 ft'e kadar görev; azami
  irtifa 40.000 ft.

**Varsayım:** kanat alanı 29 m² (açıklık oranı ~20). Preset azami kalkış ağırlığındadır.
Tavan ağırlıkla değişir: rapor 2.700 kg'daki (150 kg faydalı yük) tavanı da ölçer. 25.000 ft
bir görev irtifasıdır, servis tavanı değil. Model 3.300 kg'da 33.700 ft'e tırmanabilir.

| | Measured | Reference |
|---|---|---|
| Top speed at 20,000 ft | 164 kt TAS (M0.27) |  |
| Top speed at sea level (with limits) | 135 kt | 135 kt (250 km/h) |
| Best climb at sea level | 795 ft/min at 82 kt |  |
| Service ceiling (100 ft/min) | 33,834 ft | 25,000 ft operating altitude with 750 kg payload |
| Service ceiling at 2700 kg | 38,736 ft | 35,000 ft with 150 kg payload; 40,000 ft maximum |
| Stall speed, clean / landing flaps | 66 / 59 kt |  |
| Takeoff: ground roll, lift-off, over 50 ft | 454 m, 69 kt, 696 m |  |
| Landing: approach, touchdown, roll, from 50 ft | 77 kt, 73 kt (7.0 deg AoA), 314 m, 672 m |  |
| Landing at 2817 kg (30% fuel): approach, touchdown, roll | 71 kt, 68 kt (7.0 deg AoA), 269 m |  |
| AI turn at cruise speed, 10,000 ft | 5.2 deg/s at 25 deg bank |  |
| Endurance on 690 kg of fuel, 20,000 ft | 31 h 32 min at 117 kt, 26 kg/h full | 12 h with 750 kg payload (TAI, a lighter fuel load) |
| Endurance at 2700 kg, 20,000 ft | 44 h 32 min at 106 kt, 19 kg/h full | 40 h (EO payload), 49 h demonstrated |

İki İHA da kalkış, rota ve piste iniş testinden geçer. Tırmanmaları zayıftır (~700-800 ft/dk).
Arazi tabanının altına düşen bir uçak artık hızını en iyi tırmanma açısı hızına düşürüp
enerjiyi tırmanmaya verir. Bu düzeltme bütün sabit kanatlılar için geçerli; böylece %6'lık
yamaçlar da aşılır.

## İniş

**Ölçüm:** `landing()` stabil bir ILS yaklaşması uçar: FAF irtifasında düz uçuş, süzülme
yolunu (3°) alttan yakalama, deniz seviyesi, rüzgârsız. Tablolarda dolu depoyla ve %30
yakıtla (görevden dönüş) iki iniş var; yayımlanan yaklaşma hızları genelde iniş
ağırlığındadır.

**Yaklaşma hızı:** `approach_speed_factor` × iniş düzeninde stall hızı. Jetler hücum açısıyla
iner: `touchdown_aoa` verilirse yaklaşma en az o açıdaki hızın 1,07 katıdır (~2° AoA altı).
Flare'de hız o açının hızına kadar düşer, sonra itkiyle tutulur; teker koyma açısı sınırı
geçmez (kuyruk sürtmez). F-16, Hürjet ve `fast_jet` 13°, F-15 12° kullanır.

**Yerde koşu:** teker koyunca kaldırma frenler için atılır. Spoiler'ı olan uçaklarda (F-16,
F-15, Hürjet, `fast_jet`, `airliner_jet`) yer spoiler'ları açılır ve flapların kaldırmasını
bozar. Olmayanlarda flaplar toplanır (hafif uçakların kısa saha tekniği gibi). Flaplı kanat
yerdeki burun açısında da kaldırma üretir; atılmazsa tekerlere binen ağırlık, dolayısıyla
fren azalır (Hürkuş'un Fowler flapıyla koşu 372 m yerine 316 m). Fren tekerlere binen
ağırlığın en çok 0,4'ü kadardır; ters itki modellenmez.

**Kısa saha:** yayımlanan "50 ft'ten iniş" mesafeleri dik yaklaşma ve azami frenle ölçülür.
Rapor bunu `landing(p, yakıt, süzülme_açısı)` ile 4°'de ayrıca ölçer (Hürkuş, hafif pervaneli).

**Yüksekten gelen yaklaşma:** düz yaklaşmada uçak, FAF irtifasına 2,5°'lik normal bir
alçalmayla yetişemeyecek kadar yüksekse, giriş noktası üzerinde 1,5 dönüş yarıçapında tur
atarak FAF irtifasının 20 m yakınına iner, sonra son yaklaşmaya girer. Giriş noktası FAF'tan
yavaşlama mesafesi kadar (konumlanma hızından yaklaşma hızına, ~1 m/s² ile) daha dışarıdadır;
flap ve takım da FAF'a o mesafe kala iner. Böylece uçak FAF'ta yaklaşma hızında ve süzülme
yolundadır, yolu yukarıdan kovalayıp karar yüksekliğinde pas geçmez. Ölçümde süzülme yolunun
300 m üstünden ya da 3.000 m'den başlayan yaklaşmalar, ILS başlangıcıyla aynı inişi verir.
Kısa finalde yaklaşma yine bozulursa (ör. rüzgâr kesmesi) uçak pas geçer ve yeniden dener.

Tüm sabit kanatlılar, %30 yakıtla:

| Preset | Kütle | Yaklaşma | Teker koyma (AoA) | Yerde koşu | Karşılaştırma |
|---|---|---|---|---|---|
| F-16 sınıfı | 9.778 kg | 152 kt | 144 kt (12,6°) | 921 m | ~150-160 kt 11° AoA ile, teker koyma 13°, ~3.000 ft koşu |
| F-15 sınıfı | 15.930 kg | 145 kt | 139 kt (11,5°) | 830 m | ~1.070 m iniş (doğrulanmadı) |
| Hürjet sınıfı | 6.905 kg | 136 kt | 129 kt (12,5°) | 727 m | T-50: Vref 130 kt, 2.320 ft (707 m) |
| Hürkuş sınıfı | 2.919 kg | 92 kt | 85 kt (8,5°) | 281 m | 3.300 kg'da 98 kt ≈ 1,3 × 77 kt |
| Kızılelma sınıfı | 4.705 kg | 106 kt | 97 kt (13,4°) | 509 m | — |
| Anka-S sınıfı | 1.430 kg | 68 kt | 64 kt (7,4°) | 237 m | — |
| Aksungur sınıfı | 2.817 kg | 71 kt | 67 kt (7,1°) | 268 m | — |
| `fast_jet` | 9.900 kg | 149 kt | 143 kt (12,5°) | 898 m | — |
| `airliner_jet` | 52.400 kg | 127 kt | 119 kt (9,1°) | 716 m | A320: Vref 130-140 kt (64,5 t; model 65 t'da 142 kt) |
| `regional_turboprop` | 17.500 kg | 107 kt | 100 kt (8,1°) | 508 m | ATR 72-600: Vref 113 kt (22,35 t; model 21 t'da 117 kt) |
| `light_propeller` | 1.023 kg | 59 kt | 54 kt (8,7°) | 171 m | C172S: 61 KIAS, 175 m koşu (tam ağırlıkta model 183 m) |

`airliner_jet` ve `regional_turboprop` iniş flap kaldırmaları sınıflarına göre düşüktü
(15-20 kt hızlı yaklaşma): iniş CLmax'ları A320 (~2,75) ve ATR 72 (~2,6) seviyesine çekildi.

## Helikopterler

Helikopterler `RotorcraftParams`'ın helikopter kipiyle çalışır (`engine_power` ve
`rotor_disc_area` dolu). Bu kipte:

* Performans güçten hesaplanır: indüklenen güç (momentum teorisi, yer etkisi dahil), profil
  gücü ve parazit güç; motor ve şanzıman sınırına karşı.
* Azami hız, hıza göre tırmanma (en iyi tırmanma 60-75 kt civarında) ve askıda kalma ve
  servis tavanları buradan çıkar ve irtifayla değişir.
* Hızlı uçuşta burun, sürüklemeye göre aşağı eğilir.
* Seyirde yön değişimi hızı koruyan yatışlı dönüştür; rota köşeleri yay çizerek alınır.
* Yana ve geri uçuş hızı sınırlıdır.
* AI tırmanmak için gerekirse yavaşlar, tıpkı bir pilot gibi.

### `attack_helicopter()` — TUSAŞ T129 ATAK sınıfı, 5.000 kg

Veri: azami kalkış ağırlığı 5.000 kg, 2× LHTEC CTS800-4A (her biri 1.014 kW), rotor çapı
11,9 m, azami hız 150 kt (278-281 km/sa), seyir 145 kt, tırmanma 14 m/s, servis tavanı
6.096 m, OGE askı tavanı ~3.048 m (kaynağı zayıf).

| | Measured | Reference |
|---|---|---|
| Top speed, sea level / 3,000 m | 152 / 153 kt | 150 kt |
| Best climb | 2746 ft/min at 61 kt | 2,750 ft/min (14 m/s) |
| Vertical climb (out of ground effect) | 2116 ft/min |  |
| Hover ceiling out of ground effect | 2971 m | ~3,050 m |
| Service ceiling | 6012 m | 6,096 m |
| Pitch at cruise speed / top speed | -7.9 / -9.2 deg |  |
| 0 to 100 kt | 17 s, 20 deg nose down |  |
| Stop from cruise speed | 52 s, 1506 m |  |
| Turn at cruise speed | 5.5 deg/s, 34 deg bank, radius 753 m |  |

### `heavy_attack_helicopter()` — AH-64D Apache sınıfı, 8.000 kg

Veri: brüt kütle 17.650 lb (8.000 kg), 2× T700-GE-701C (her biri 1.890 shp), rotor çapı
14,63 m, azami hız 158 kt (Vne 197 kt), seyir 143 kt, tırmanma 2.500 ft/dk, dikey tırmanma
1.775 ft/dk, servis tavanı 21.000 ft. OGE askı tavanı (~3.100 m) yayımlanmış bir değer
değil, tahmindir.

| | Measured | Reference |
|---|---|---|
| Top speed, sea level / 3,000 m | 159 / 165 kt | 158 kt |
| Best climb | 2528 ft/min at 67 kt | 2,500 ft/min |
| Vertical climb (out of ground effect) | 1760 ft/min | 1,775 ft/min |
| Hover ceiling out of ground effect | 3076 m | ~3,100 m (estimate) |
| Service ceiling | 6451 m | 6,400 m |
| Pitch at cruise speed / top speed | -7.5 / -9.3 deg |  |
| 0 to 100 kt | 18 s, 18 deg nose down |  |
| Stop from cruise speed | 58 s, 1685 m |  |
| Turn at cruise speed | 5.4 deg/s, 35 deg bank, radius 787 m |  |

### `transport_helicopter()` — CH-47F Chinook sınıfı, 22.680 kg (azami brüt)

Veri: azami brüt ağırlık 50.000 lb, 2× T55-GA-714A (her biri 4.777 shp), iki adet 18,29 m
rotor (tandem, kuyruk rotoru yok), azami hız 170 kt, seyir 155-160 kt, tırmanma
1.522 ft/dk, tavan 20.000 ft. Preset azami ağırlıktadır ("büyük ve hızlı olması gerekmeyen"
helikopter). Deniz seviyesinde OGE ancak askıda kalır, yer etkisiyle rahat kalkar.
Daha hafif bir yük için `mass` düşürülürse (ör. 18.000 kg) model ~160 kt ve
~2.700 ft/dk verir.

| | Measured | Reference |
|---|---|---|
| Top speed, sea level / 3,000 m | 155 / 162 kt | 155-160 kt cruise, 170 kt Vne |
| Best climb | 1702 ft/min at 74 kt | 1,522 ft/min |
| Vertical climb (out of ground effect) | 90 ft/min |  |
| Hover ceiling out of ground effect | 1723 m |  |
| Service ceiling | 5432 m | 6,100 m (lighter) |
| Pitch at cruise speed / top speed | -4.8 / -5.8 deg |  |
| 0 to 100 kt | 28 s, 12 deg nose down |  |
| Stop from cruise speed | 86 s, 2521 m |  |
| Turn at cruise speed | 3.6 deg/s, 25 deg bank, radius 1134 m |  |

## Gemi

`ShipAgent`, büyük su üstü gemisi modelidir (uçak / helikopter / İHA gemisi, eskort). Hep su
yüzeyinde kalır: `position.z = water_level`, komutlarda yalnızca x/y kullanılır.

* **İtki ve direnç:** karesel tekne direnci, tam güçte `max_speed` tutulacak şekilde
  ayarlanır. İtki = min(bollard pull, η·P/U), dizel-elektrik gecikmesiyle.
* **Dümen:** birinci derece (Nomoto) tepki, T = T′·L/U. Dönüş çemberi `turning_diameter`.
  Dönüşte hız kaybı, dışa yatma (heel) ve pruvanın içe bakması (drift açısı) var.
* **Yerinde dönüş:** pod ve baş itici ile `pivot_rate`.
* **Otopilot:** görüş hattı (LOS) yol takibi ve Nomoto'ya göre ayarlı yön PD'si.
  Salınım yapmadan rotaya oturur.
* **Durma ve istasyon tutma:** `go_to(..., Land/Loiter)` ve `hover()` ile çalışır. Nokta
  arkadaysa geri gelir, yandaysa pivot yapar, uzaktaysa dönüp seyir hızıyla gider.
* **Karaya oturma:** HOT (arazi yüksekliği) `water_level + 0.5` m'yi geçerse gemi karaya
  oturur (`TerrainContact`), taşınana kadar orada kalır.
* **Gemiye özel:** `agent.ship()->steer(turn_rate)` belirli bir dönüş hızıyla döner
  (±∞ = tam dümen). Dalga için `roll_amplitude`, `roll_period`, `pitch_amplitude` ve
  `pitch_period` ayarlanabilir (preset'te sakin deniz).

**HOT datumu:** oyunun HOT sorgusu denizde deniz yüzeyini döndürüyorsa (çoğu oyunda 0)
`water_level = 0` doğrudur. İrtifalar elipsoit yüksekliğiyse ve deniz yüzeyi ör. 36 m'de
görünüyorsa `water_level = 36` yapın.

### `carrier_ship()` — TCG Anadolu (L-400) sınıfı LHD, 27.400 t, 231 m

Veri:

* 27.400 t tam yük deplasman, 231 m boy.
* CODAD tipi elektrikli tahrik: 5× MAN 16V32/40 dizel jeneratör (her biri ~8 MW).
* 2× Siemens eSiPOD azimut pod (her biri 11 MW, 360° döner).
* 2× 1,5 MW baş itici.
* Azami hız ~21 kt (kaynaklarda 20,5-21,5 kt). Menzil 16 kt'da 9.000 deniz mili; preset
  seyir hızı bu yüzden 16 kt.

Manevra verisi (dönüş çemberi, durma mesafesi) yayımlanmamış. IMO manevra standartlarına
ve podlu, dolgun formlu gemilerin tipik değerlerine göre tahmin edildi. Bollard pull
~9 t/MW, durma için pod'lar tam tornistan döner (`astern_thrust_factor = 0.8`).

Uçuş güvertesi 202 m'dir, ada sancak taraftadır. Helikopter ve drone inişi için
`deck_spots`'ta iskele tarafında 6 spot vardır, güverte su hattından 20 m yukarıdadır.
Spotların yerleşimi ve güverte yüksekliği tahmindir.

| | Measured | Reference |
|---|---|---|
| Top speed | 21.0 kt | 21 kt |
| 0 to cruise speed / to 90% of top speed | 159 / 216 s |  |
| Crash stop from top speed (full astern) | 180 s, 976 m (4.2 L) | IMO: track reach <= 15 L |
| Advance (full rudder at top speed) | 570 m (2.5 L) | IMO: <= 4.5 L |
| Tactical diameter | 638 m (2.8 L) | IMO: <= 5 L; full-bodied ships 2.4-4 L |
| Steady turning circle | 600 m |  |
| Speed in the steady turn | 15.8 kt (25% lost) |  |
| Heel / drift angle in the turn | 1.7 deg outward / 10 deg |  |

Rota takibi (`tests/test_ship.cpp`):

* 8 km'lik kare rotada köşelerde dışarı taşma 40 m.
* 1.500 m'lik daire üzerinde sapma < 1 m.
* Eskort, lider 90° döndükten sonra ~15 dakikada slotunun 50 m yakınına, ~20 dakikada
  metre altına oturur.
* `go_to` ile durma: noktaya ~10 m.

Ayarlarken:

| Ölçülen | Asıl etkileyen |
|---|---|
| Azami hız | `max_speed` (direnç buna göre ayarlanır), `propulsion_power` |
| İvmelenme | `bollard_pull`, `propulsion_time_constant`, `displacement` |
| Durma | `astern_thrust_factor`, `bollard_pull`; planlı durma `brake_deceleration` |
| Dönüş çemberi / ilk tepki | `turning_diameter` / `steering_time_constant` (advance) |
| Dönüşte hız kaybı, yatma, drift | `turn_speed_loss`, `heel_max`, `drift_angle_max` |
| Yerinde dönüş | `pivot_rate` (baş itici yoksa küçük) |
| Rota takibinin sıkılığı | `path_lookahead` (çok küçük = zikzak) |

## Yakıt ve kütle

Sabit kanatlılarda `fuel_capacity > 0` ise yakıt modellenir:

* `mass` dolu depolu kütledir; yakıt yandıkça uçak hafifler (tavan ve tırmanma artar).
* Yakıt bitince motor durur. Uçak en iyi süzülme hızına geçip süzülür. `set_fuel()` ile
  ikmal edilirse motor yeniden çalışır.
* Park hâlinde ya da inişten sonra durduğunda yakıt yanmaz.
* Çıktılar: `fuel` (kg, modellenmiyorsa NaN), `fuel_flow` (kg/s), `mass` (kg).
* Başlangıç yakıtı `InitialConditions::fuel` ile verilir (NaN = dolu); `snapshot()` onu
  taşır.

Tüketim modeli:

* **Jet:** `fuel_consumption` = TSFC (kg/s / N), itkiyle orantılı.
* **Afterburner:** `dry_thrust_fraction` üstündeki itkide, tam afterburner tüketimine
  (`afterburner_consumption`) doğru doğrusal artar.
* **Pervaneli:** `fuel_consumption` = BSFC (kg/s / W), şaft gücüyle orantılı.

| Preset | Yakıt | Tüketim | Kaynak / yöntem |
|---|---|---|---|
| F-16C sınıfı | 3.175 kg (7.000 lb, iç) | TSFC 0,76 / AB 1,95 lb/lbf/sa | İç yakıt yayımlanmış; TSFC tipik F110 değerleri |
| F-15C sınıfı | 6.100 kg (13.455 lb, iç) | TSFC 0,73 / AB 2,1 lb/lbf/sa | İç yakıt yayımlanmış; TSFC tipik F100 değerleri |
| Hürkuş sınıfı | 544 kg (680 l kullanılabilir) | BSFC 0,72 lb/shp/sa | Yakıt EASA tip sertifikasından; BSFC 15.000 ft'te 4 sa 15 dk'ya uyduruldu |
| Hürjet sınıfı | 1.850 kg | TSFC 0,81 / AB 1,74 lb/lbf/sa | TSFC tipik F404 değerleri; yakıt tahmin, Mach 0,8 / 30.000 ft'te 2.222 km menzile uyduruldu |
| Kızılelma sınıfı | 1.850 kg | TSFC 0,7 lb/lbf/sa | İkisi de tahmin; yakıt ~5 saate uyduruldu |
| Anka-S sınıfı | 385 kg | BSFC 207 g/kWh | BSFC TEI veri sayfasından; yakıt 30 saate uyduruldu (Block-A: 400 l ile 18 sa) |
| Aksungur sınıfı | 690 kg | BSFC 207 g/kWh | Aynı motor; yakıt 150 kg faydalı yükte 40-49 saate uyduruldu |
| Genel presetler | sınıf tipik | sınıf tipik | Yolcu jeti FL350'de ~8 sa, hafif pervaneli ~6 sa |

Aksungur için TAI'nin "750 kg faydalı yükle 12 saat" değeri, azami kalkış ağırlığı sınırı
yüzünden azaltılmış yakıtla ve dış yük direnciyle uçulan bir görevdir. Modelde bu,
`set_fuel` ya da `InitialConditions::fuel` ile daha az yakıtla başlanarak temsil edilir.

## Motor ve rotor devri

`engine_rpm` (%) ve `rotor_rpm` (dev/dk) animasyon ve ses içindir; uçuş performansını etkilemez. Anma
devri `EngineParams::propeller_rpm` ya da `RotorcraftParams::rotor_rpm` ile verilir (0 = bilinmiyor,
`rotor_rpm` 0 kalır).

| Preset | Anma devri | Kaynak |
|---|---|---|
| `tactical_airlifter()` | 842 | EASA P.012: sürekli 842, kalkışta 860 |
| `medium_airlifter()` | 1020,7 | EASA P.087 |
| `propeller_uav()`, `twin_propeller_uav()`, `carrier_uav()` | 2300 | TEI PD170 veri sayfası (azami güçte) |
| `light_uav()` | 2387 | 5800 dev/dk motor, 2,43 dişli (dişli oranı tahmin) |
| `attack_helicopter()`, `heavy_attack_helicopter()` | 355, 289 | Kanat ucu hızı ve rotor çapından |
| `transport_helicopter()` | 225 | Yaklaşık |
| `regional_turboprop()`, `turboprop_trainer()`, `heavy_uav()` | 1200, 2000, 2000 | Yaklaşık |
| `light_propeller()` | 2700 | Doğrudan tahrikli pistonlu motorun tipik sınırı |
| `multirotor()` | 9000 (tam itkide) | Tahmin |

Nasıl hesaplanır:

* **Jet:** itki fan devrinin ~2,5. kuvvetiyle artar (fan ~2, çekirdek ~3,5). Rölanti ~%30, afterburner'da
  %100. Eğilim doğrudur; belirli bir motorun göstergesiyle birebir tutmaz.
* **Sabit devirli pervane:** uçuşta hep anma devri; yerde rölantide ~%60 (T-6A'nın yer rölantisi %60-61).
* **Sabit hatveli pervane** (`constant_speed_propeller = false`): güç ve hava hızıyla değişir.
* **Helikopter:** rotor uçuşta hep %100; kalkış, `rotor_start_time` (5 s) dolup rotor hızlanana kadar
  bekler. **Multirotor:** itkinin kareköküyle.
* **Gemi:** ikisi de 0. Çok motorlu uçaklarda tek değer vardır, bütün motorlar aynı döner.

## Kendi uçağını ayarlamak

1. En yakın preset'ten başla (ör. `auto p = fm::presets::twin_engine_fighter();`).
2. Bilinen verileri doğrudan gir: `mass`, `wing_area`, `engine.max_thrust` /
   `engine.max_power`, helikopterde `engine_power`, `rotor_disc_area` (π r²).
3. Raporu kendi preset'in için çalıştır (`tests/performance_report.cpp`'ye bir satır ekle)
   ve aşağıdaki tabloya göre düzelt.

| Ölçülen | Sabit kanatta asıl etkileyen | Helikopterde asıl etkileyen |
|---|---|---|
| Azami hız (alçak) | `cd0`, itki / güç; operasyonel sınır `max_speed` (EAS) | `flat_plate_area`, `transmission_limit` |
| Azami hız (yüksek) | `engine.density_exponent`, `engine.critical_altitude` (turbo / flat-rated), `engine.mach_lapse`, `wave_drag`, `mach_critical`; sınır `mach_max` | `power_lapse_exponent` |
| Tırmanma | itki / güç fazlası; AI sınırı `climb_rate_max`, `climb_angle_max` | `profile_power`, `induced_power_factor`, güç |
| Tavan | `engine.density_exponent`, `engine.critical_altitude`, `induced_drag_k`, `mass` | `power_lapse_exponent`, `profile_power` |
| Stall / yaklaşma hızı | `cl_max`, `flaps_dcl_max`, `approach_speed_factor`; jetlerde `touchdown_aoa` (teker koyma AoA'sı, yaklaşma ~2° altı) | — |
| Kalkış | `rotate_speed`, `rotation_pitch` (ilk tırmanışta AI burnu en çok bunun 5° üstünde, en az 10° tutar), `cl_alpha`, `cl0` + `flaps_dcl0`, `flaps_transit_time` (havada flap hareketi; 0 = `gear_transit_time`) | yer etkisi, güç fazlası |
| İniş mesafesi | `touchdown_distance`, `brake_deceleration` (tekerlek sürtünmesi en çok 0,4 × tekerlere binen ağırlık), `speedbrake_dcd0` (> 0: koşuda yer spoiler'ları, yoksa flaplar toplanır), `approach_speed_factor` | — |
| İniş takımı | `retractable_gear`, `gear_transit_time` (indirme/toplama süresi), `gear_dcd0` (seçildiği an tam; toplanırken pozisyonla azalır), `gear_up_height` | — |
| Taksi | `taxi_speed` (düz taksi yolu), `taxi_turn_radius` (burun tekeri; köşe hızı √(1.5·r)) | — |
| Komutsuz hız | `cruise_speed` + `cruise_altitude` (altında aynı CAS; negatif = her irtifada aynı TAS), yörüngede `loiter_speed` (0 = dayanım hızı) | `cruise_speed` |
| Overhead pattern | `pattern_height` (jetler 450 m, diğerleri 300 m), break yatışı `bank_max` (en çok 60°), pattern hızları iniş hızından | — |
| Seyirde burun açısı | `cl0`, `cl_alpha` | `flat_plate_area` |
| Dönüş | AI: rota dönüşlerinde `nav_bank` (0 = en çok 30°) ve `nav_roll_rate` (0 = `nav_bank`'a 3 s'de), manevrada `bank_max` ve `roll_rate_max`, `load_factor_max` | `bank_max` (`max_tilt` en az 5° fazla olmalı) |
| Burun tepkisi | `pitch_rate_max` (0 = 4 × `rotation_rate`, en az 10°/s), `gamma_time_constant` (hücum açısı bunun dörtte biri sürede, sönümlü izler) | `attitude_time_constant` |
| Sürekli dönüş (g) | `induced_drag_k`, transonikte `wave_drag` / `mach_critical`, itki | — |
| İvmelenme | itki | `max_acceleration` (yalnız hız değişimi), `velocity_time_constant` |

## Kaynaklar

* Hürkuş: [GlobalSecurity](https://www.globalsecurity.org/military/world/europe/hurkus-specs.htm),
  [TUSAŞ](https://www.tusas.com/en/product/hurkus-en),
  [EASA tip sertifikası](https://easa.europa.eu/cs/downloads/21107/en),
  [Wikipedia](https://www.wikipedia.com/wiki/TAI_Hurkus)
* Hürjet: [Army Recognition](https://www.armyrecognition.com/military-products/air/other/trainer-aircraft/tai-hurjet),
  [Defence Turkey](https://defenceturkey.com/news/hurjet-new-generation-ajts-cdr-phase-completed),
  [Caliber.az](https://caliber.az/en/post/224203),
  [NTV](https://www.ntv.com.tr/teknoloji/hurjet-nedir-istehurjetin-ozellikleri,k8hb8Tfjx0ixMlwUJCP_gg),
  [Küre Ansiklopedi](https://test.kureansiklopedi.com/en/detay/tusas-hurjet-9af42),
  [War Thunder forumu (açık kaynak derlemesi)](https://forum.warthunder.com/t/hurjet-pre-production-prototype/322623/1)
* F-16C: [GlobalSecurity](https://www.globalsecurity.org/military/systems/aircraft/f-16-specs.htm),
  [USAF fact sheet](https://www.shaw.af.mil/About-Us/Fact-Sheets/Display/Article/663884/f-16c-fighting-falcon/)
* F-15C: [MILAVIA](https://milavia.net/aircraft/f-15/f-15_specs.htm),
  [MiGFlug](https://migflug.com/aircraft/f-15-eagle/)
* Kızılelma: [Wikipedia](https://wikipedia.com/wiki/Bayraktar_MIUS),
  [GlobalMilitary](https://www.globalmilitary.net/compare/aircraft/bayraktar-kizilelma-vs-flyeye/),
  [Airforce Technology](https://www.airforce-technology.com/?p=250868)
* Anka-S: [Army Recognition](https://www.armyrecognition.com/archives/archives-aerospace-defense/aerospace-defense-2023/indonesia-reportedly-purchased-12-turkish-tai-anka-uavs),
  [MiGFlug](https://migflug.com/?p=33576),
  [GlobalMilitary](https://www.globalmilitary.net/aircraft/tai-anka/),
  [Military Factory](https://www.militaryfactory.com/aircraft/detail.php?aircraft_id=1007),
  [haber.aero](https://ns1.haber.aero/?p=75148)
* Aksungur: [TUSAŞ broşürü](https://tusas.com/content/files/uploads/2269/TUSAS_2020_Genel_Flyer_Aksungur_EN.pdf),
  [TUSAŞ](https://www.tusas.com/en/products/uav/high-payload-capacity-uas/aksungur),
  [Wikipedia](https://en.wikipedia.org/wiki/TAI_Aksungur),
  [GlobalSecurity](https://www.globalsecurity.org/military/world/europe/aksungur-specs.htm),
  [Naval Technology](https://www.naval-technology.com/projects/aksungur-medium-altitude-long-endurance-male-uav-turkey/)
* TEI PD170: [TEI](https://www.tei.com.tr/en/products/tei-pd170),
  [TEI veri sayfası](https://www.tei.com.tr/uploads/docs/1599124264_teipd170turbodieselaviationengine.pdf),
  [Unmanned Systems Technology](https://www.unmannedsystemstechnology.com/company/tei-tusas-engine-industries/tei-pd170/)
* Pervane devirleri: [EASA P.012 (FH385/FH386)](https://www.easa.europa.eu/hr/downloads/7885/en),
  [EASA P.087 (R391)](https://www.easa.europa.eu/nl/downloads/7845/en),
  [TEI PD170 veri sayfası 2023](https://turdef.com/storage/files/articles/3854/v1699991136/TEI_PD_170_Engine_ebe4a889a1.pdf),
  [Rotax 912 ULS](https://www.flyrotax.com/products/912-uls-s),
  [T-6A işletme sınırları](https://www.sheppard.af.mil/Portals/65/T-6A%20Boldface%20Ops%20Limits%2C%201%20Jun%202023%20%28Filled%29.pdf);
  itki ve fan devri: [PPRuNe tartışması](https://pprune.org/tech-log/226035-cmf56-7b-engine-power-rating.html)
* T129 ATAK: [Army Technology](https://www.army-technology.com/projects/t129-attack-helicopter/),
  [GlobalMilitary](https://www.globalmilitary.net/aircraft/t129/)
* AH-64D: [helis.com](https://www.helis.com/database/model/AH-64D-Apache/),
  [Aeropedia](https://aeropedia.com.au/?p=23448)
* CH-47F: [MiGFlug](https://migflug.com/aircraft/ch-47-chinook/),
  [helis.com](https://www.helis.com/database/model/CH-47F-Chinook/)
* TCG Anadolu: [Wikipedia](https://en.wikipedia.org/wiki/TCG_Anadolu),
  [GlobalSecurity](https://www.globalsecurity.org/military/world/europe/tcg-lhd-specs.htm),
  [Baird Maritime](https://www.bairdmaritime.com/?p=277911),
  [Defence Turkey](https://defenceturkey.com/news/tcg-anadolu-multi-purpose-amphibious-assault-ship-planned-to-be-delivered-at-the-end-of-2022);
  kardeş gemi Juan Carlos I: [Wikipedia](https://en.wikipedia.org/wiki/Spanish_ship_Juan_Carlos_I),
  [GlobalSecurity](https://www.globalsecurity.org/military/world/europe/bpe-specs.htm)
* Manevra standartları: [IMO A.751(18)](https://wwwcdn.imo.org/localresources/en/KnowledgeCentre/IndexofIMOResolutions/AssemblyDocuments/A.751(18).pdf),
  [Wärtsilä: manoeuvring parameters](https://www.wartsila.com/encyclopedia/term/manoeuvring-parameters),
  [MaritimePage: turning circle](https://maritimepage.com/turning-circle-of-ship-parts-and-characteristics/)

Kaynaklar bazı değerlerde birbirini tutmuyor; tabloda kullanılan değer ve aralık yazıldı.
