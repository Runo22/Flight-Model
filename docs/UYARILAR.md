# Uyarılar

Kütüphaneyi oyuna ve arayüze bağlarken gözden kaçabilecek noktalar. Kullanımın kendisi:
[`KILAVUZ.md`](KILAVUZ.md).

## Arayüz (`Control`)

* **Dünyanın kendi iş parçacığında cevabı `get()` ile bekleme.** Komut bir sonraki karede
  işlenir; o kareyi ilerletecek iş parçacığı beklerse program kilitlenir. Qt'de bir `QTimer`
  içinde `answer.wait_for(std::chrono::seconds(0))` ile yokla.
* **Eklenti DLL'i kaldırılmadan önce bütün `Control` nesnelerini ve bekleyen cevapları
  (`std::future`) bırak.** Kodları o DLL'dedir.
* **Durum listesi yalnızca bir `Control` varken süre harcar.** Ölçülen ek süre kare başına
  20 uçakta ~0,05 ms, 200 uçakta ~1 ms, 1000 uçakta ~1,9 ms (geliştirme makinesinde).

## Qt (`fm::qt`)

* **`setControl()` ve `clearControl()` her iş parçacığından çağrılır, geri kalan her şey yalnızca
  arayüzünkinden.** `fm::ecs::control(world)` ise dünyanın iş parçacığında alınır.
* **Tarayıcı başka bir DLL'deyse `addEntityMenuHook()`'u oradan çağır,** uçuş eklentisinden değil;
  yoksa eklenti kalkınca sağ tık çöker. Bkz. [`KILAVUZ.md`](KILAVUZ.md#ayrı-dlller).
* **DLL kaldırılmadan önce sıra:** `browser->removeMenuHook(hook)`, menüyü ve paneli sil,
  `link->clearControl()`. Menünün ve panelin kodu eklentideyse onların bir geri çağrısı içinden
  kaldırma; işi kuyruğa at.
* **Qt 5, projeninkiyle aynı.** Proje onu `find_package(Qt5 ...)` ile flight-model'den önce bulmalı;
  yoksa CMake kurulu olan başka bir Qt 5'i seçebilir. Qt 6 hiçbir zaman seçilmez.
* **Qt'nin `slots` anahtar kelimesi bir makrodur.** Uçuş modelinin başlıkları Qt'ninkilerden sonra
  da eklenebilir. Ama `FlightTakeoff::slots` alanını Qt kullanan bir `.cpp` içinde yazacaksan orada
  `QT_NO_KEYWORDS` tanımla ya da `#undef slots` yap.
* **Seçili uçak silinince seçim boşalır**, yanındaki uçağa geçmez; emir yanlış uçağa gitmez.
* **Panel yalnızca görünürken yenilenir**, `FlightLink` ise bağlı olduğu sürece durumu okur.
  Hiç gerekmiyorsa `clearControl()`.

## Sayılar

* **Ondalık ayırıcı noktadır.** `40.3` geçerlidir, `40,3` reddedilir. Türkçe yerel ayarda
  `QString::number(x, 'f', 6)` nokta yazar, `QLocale().toString(x)` virgül yazar. `fm::qt`
  formunda virgül de yazılabilir.

## Metin komutları (`command`)

* **Adında komut kelimesi geçen varlıklar tırnak ister:** `"Hold Alpha" land`. Diğer adlarda
  boşluk olsa da tırnak gerekmez. `spawn` ile verilen yeni ad boşluk içeriyorsa tırnak gerekir.
* **Kısa ad, yeni bir uçak gelince birden çok uçağa uyabilir.** O zaman komut reddedilir ve
  uyanlar listelenir. Kalıcı betiklerde tam ad ya da çağrı adı (`h1 = hurjet 12`) kullan.
* **Betik ilk hatada durur, önceki satırlar geçerli kalır.** Tek satırlık bir komutta ise bir
  parça yanlışsa hiçbir şey yapılmaz.
* **`spawn` ve `run` bir sistemin içinden çalışmaz** (Flecs yeni varlığı sistem bitince ekler).
  Oradan `Control::command()` kullan. Emirler sistem içinden de verilebilir.
* **`autopilot` tip verilmezse tipi addan okur.** "Anka 3" adlı üçüncü Anka, Anka-3 sanılır.
  Emin olmak için tipi yaz: `anka 3 autopilot anka`.

## Otopilot

* Oyun, duran bir uçağın `Transform`'una her kare farklı değer yazmamalı; her değişiklik uçağı
  oyuna geri verir.
* Park hâli ile uçuş, arazi yüksekliğinden ayırt edilir: bu uçaklara da `TerrainHeight` yaz ya
  da pistleri kaydet.

## Pistler ve arazi

* **`add_turkish_runways()` pistleri gerçek arazi yüksekliği ister.** `TerrainHeight` o pistin
  yakınında gerçek rakımı vermeli (İzmir 111 m, Esenboğa 953 m).
* **Kaydettiğin pistin rakımı arazininkiyle tutmalı.** 10 m fark sorun olmaz; pist araziden 22 m
  yukarıdayken uçak havada flare yapar ve iniş `TerrainContact` sayılır. Demo pistleri
  rakımlarını oyunun arazisinden alır.
* **`add_turkish_runways()` kendiliğinden çağrılmaz.** `bind_world()` yalnızca üç demo
  havaalanını kaydeder.
* **Demo havaalanları (`examples/resim/scenarios.hpp`) yaklaşıktır.** Örneğin Güvercinlik pisti demoda
  110°, gerçekte ~64°'dir. Demoları bozmamak için değiştirilmediler; gerçek pistler
  `add_turkish_runways()` içindedir.

## Flecs 4.2

* **Oyun, bu kütüphane ve rpe aynı Flecs sürümünü kullanmalı: 4.2.0.** Tek başına derlemede
  varsayılan odur; oyunun içinde oyunun Flecs'i kullanılır. 4.1 ile de derlenir.
* **Sistem içinde değişiklik iterator'ın varlığıyla yapılır** (`each()`'in verdiği `e`,
  `it.entity(i)`). 4.2'de `it.world()` gerçek dünyadır: `it.world().lookup("jet")` ile bulunan
  varlığa `attach_geo()` çağırmak debug Flecs'te assert verir, release'de sessizce bozar. Saklanan
  bir varlığı `e.stage(it)` ile bağla. Emir vermek (`order()`, `then()`) her handle ile güvenlidir.
* **`world.is_deferred()` 4.2'de yok.** Yerine `fm::ecs::changes_wait(world)`: bir sistemin
  içindeyken `true` döner.
