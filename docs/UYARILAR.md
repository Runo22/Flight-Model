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

## Sayılar

* **Ondalık ayırıcı noktadır.** `40.3` geçerlidir, `40,3` reddedilir. Türkçe yerel ayarda
  `QString::number(x, 'f', 6)` nokta yazar, `QLocale().toString(x)` virgül yazar.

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

* **İstanbul, İzmir ve Adana pistleri gerçek arazi yüksekliği ister.** Demoların sentetik
  arazisi her yerde ~900 m'dir, İzmir pisti ise 111 m'dedir. Gerçek HOT verisiyle
  `DemoSetup::synthetic_terrain = false` yap ve yüksekliği `TerrainHeight`'a yaz.
* **`add_turkish_runways()` kendiliğinden çağrılmaz.** `bind_world()` yalnızca üç demo
  havaalanını kaydeder.
* **Demo havaalanları (`ankara::kAirfields`) yaklaşıktır.** Örneğin Güvercinlik pisti demoda
  110°, gerçekte ~64°'dir. Demoları bozmamak için değiştirilmediler; gerçek pistler
  `add_turkish_runways()` içindedir.
