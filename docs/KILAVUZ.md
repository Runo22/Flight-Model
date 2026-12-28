# Kılavuz: entegrasyon, emirler, otopilot, arayüz, metin komutları

Kütüphaneyi enlem/boylamlı bir Flecs oyununa bağlamanın ve uçaklara iş vermenin yolu. Her bölüm
bir başlık dosyasına karşılık gelir; ayrıntılı kurallar o dosyanın başındadır (İngilizce).

| İhtiyaç | Kullan | Bölüm |
|---|---|---|
| Modülü oyuna bağlamak, uçağa uçuş yapay zekâsı vermek | `fm/ecs/flight_module.hpp` | [1](#1-entegrasyon) |
| Uçağa ne yapacağını söylemek: kalk, git, bekle, in, kola gir | `fm/ecs/orders.hpp` | [2](#2-emirler) |
| Oyunun hareket ettirdiği uçağı, oyun bırakınca uçurmak | `fm/ecs/autopilot.hpp` | [3](#3-otopilot) |
| Arayüzden durum okumak ve komut vermek | `fm/ecs/control.hpp`, `fm/ecs/catalogue.hpp` | [4](#4-kontrol-katmanı-arayüzler-için) |
| Bunların hazır Qt paneli ve sağ tık menüsü | `fm/qt/flight_panel.hpp`, `fm/qt/flight_menu.hpp` | [4](#hazır-qt-paneli-ve-sağ-tık-menüsü-fmqt) |
| Konsoldan ya da dosyadan metinle komut vermek | `fm/ecs/commands.hpp`, `fm/ecs/entities.hpp` | [5](#5-metin-komutları) |
| Kendi manevran: rota, taksi yolu, overhead break | `fm::ecs::agent(e)` | [`NAVIGATION.md`](NAVIGATION.md) |

Gözden kaçabilecek noktalar [`UYARILAR.md`](UYARILAR.md) içinde toplandı.

## 1. Entegrasyon

### Derleme

Projeyi oyunun Flecs hedefinden sonra ekle:

```cmake
add_subdirectory(external/flight-model)
target_link_libraries(oyun PRIVATE fm::flecs)
```

Flecs 4.1 ya da üstü gerekir. `flecs_library`, `flecs::flecs` ve `flecs::flecs_static` adlı
hedefler ile `flecs_includer.h` adlı sarmalayıcı başlık ayar istemeden bulunur. Diğer ayarlar
README'deki "Building" bölümünde.

### Bağlanma

```cpp
#include "fm/ecs/flight_module.hpp"

// game::Transform { double latitude_deg, longitude_deg, alt_m, roll_deg, pitch_deg, yaw_deg; ... }
const flecs::entity module = fm::ecs::connect<game::Transform>(world, 39.93, 32.80);
if (!module)
{
    return; // Flecs kopyası oyununkiyle aynı değil ya da merkez geçersiz; dünya değişmedi
}
```

`connect()` tek çağrıda modülü yükler, projeksiyon merkezini koyar (oyun alanının ortası;
dünyanın merkezi varsa o kalır) ve oyunun `Transform`'unu iki yönlü bağlar:

* Uçuş modeli her kare `Transform`'u yazar.
* Oyun `Transform`'u değiştirirse bu bir ışınlamadır; uçak yeni yerden devam eder.

Üye adları farklı ama sırası aynı (altı `double`: enlem, boylam, irtifa, roll, pitch, yaw) olan
bir bileşen de kabul edilir. C++ tipi elde yoksa bileşenin varlığı verilir:
`connect(world, 39.93, 32.80, world.lookup("game::Transform"))`.

### Arazi yüksekliği

Uçağın altındaki arazinin yüksekliğini (HOT) her kare `TerrainHeight`'a yaz. Kalkış, iniş ve
araziden kaçınma bunu kullanır. Sistemi modülün kapsamında oluştur; böylece `unload()` onu da
siler:

```cpp
const flecs::entity previous = world.set_scope(fm::ecs::module_entity(world));
world.system<const game::Transform, fm::ecs::TerrainHeight>("ArazidenOku")
    .kind(flecs::PreUpdate)
    .each([](const game::Transform& t, fm::ecs::TerrainHeight& height) {
        height.value = game::terrain_height(t.latitude_deg, t.longitude_deg); // m
    });
world.set_scope(previous);
```

Sistem yalnızca bu bileşeni olan varlıklarda çalışır: her uçağa bir kere
`e.add<fm::ecs::TerrainHeight>()` ver.

### Uçak eklemek

```cpp
#include "fm/presets.hpp"

// Pistte park hâlinde: konum (irtifa = zemin), gerçek kuzeye göre yön, hız, yerde mi
fm::ecs::attach_geo(jet, fm::presets::jet_trainer(), { 40.0672, 32.5559, 857.0 }, 34.0, 0.0, true);

// Havada. Tip adla da bulunur: "tb2", "F-16", "Hürjet" ...
if (const auto params = fm::presets::find("tb2"))
{
    fm::ecs::attach_geo(uav, *params, { 40.10, 32.60, 3000.0 }, 90.0, 40.0, false);
}
```

Uçağı oyun hareket ettiriyorsa ve yalnızca bırakınca uçması gerekiyorsa `attach_geo` yerine
[otopilotu](#3-otopilot) kullan. Hazır tipler: [`PRESETS.md`](PRESETS.md).

### Pervane ve rotor animasyonu

`FlightPose` iki devir taşır; motor kapalıyken ikisi de 0'dır.

| Alan | Ne | Nerede işe yarar |
|---|---|---|
| `rotor_rpm` | Pervanenin ya da ana rotorun devri, dev/dk; jette 0 | Dönen parçayı çevirmek |
| `engine_rpm` | Anma devrinin yüzdesi; jette fan (afterburner'da da 100) | Jet fanı, motor sesi |

```cpp
// Modülün kapsamında, yukarıdaki arazi sistemi gibi. game::Propeller oyunun kendi bileşeni.
world.system<const fm::ecs::FlightPose, game::Propeller>("PervaneyiDondur")
    .kind(flecs::PostUpdate)
    .without<fm::ecs::Paused>()
    .each([](flecs::iter& it, std::size_t, const fm::ecs::FlightPose& pose, game::Propeller& p) {
        p.angle_deg = std::fmod(p.angle_deg + pose.rotor_rpm * 6.0 * it.delta_time(), 360.0);
    });
```

* **Hızlı pervaneyi çevirmek yerine bulanık disk göster.** 60 karede 1200 dev/dk her karede 120°
  eder: altı palli pervane duruyor gibi görünür. Geçişi `rotor_rpm` ile yap (ör. 300'ün üstünde disk).
* **Helikopter, rotoru tam hıza çıkana kadar yerde bekler** (`RotorcraftParams::rotor_start_time`,
  varsayılan 5 s; 0 = hemen kalkar). İnişten hemen sonra kalkarsa rotor hâlâ döndüğü için bekleme
  kısalır. Beklerken `mode` `Takeoff`, `phase` `Parked` olur.
* **Sabit kanat motorunu beklemez:** devir 5 saniyede dolar, uçak o sırada hareket edebilir.
* **Uçağı oyun uçururken `FlightPose` yoktur** (otopilot beklemedeyken de). O sırada devri oyun verir.
* `set_paused(world, true)` ile durdurulan dünyada devir olduğu gibi kalır; animasyonu da durdur.

Devirlerin nereden geldiği ve kendi uçağın için ayarı: [`PRESETS.md`](PRESETS.md#motor-ve-rotor-devri).

### Bir karede olanlar

`world.progress()` çağrısını oyun yapar. Modülün sistemleri şu sırayla çalışır:

| Faz | Sistem | İş |
|---|---|---|
| `PreUpdate` | `GeoTransformIn` | Oyunun değiştirdiği `Transform`'u alır |
| `OnUpdate` | `ControlSystem` | Arayüzden gelen komutları işler |
| | `AutopilotSystem` | Oyunun bıraktığı uçakları alır, geri verir |
| | `OrderSystem` | Emirleri yürütür |
| | `FlightSequenceSystem`, `FollowSystem`, `TrafficSystem` | Sıralı kalkış/iniş, kol, çarpışma önleme |
| | `FlightSystem` | Uçakları ilerletir (çok iş parçacıklı) |
| `PostUpdate` | `StatusSystem`, `GeoTransformOut` | Durum listesi; `Transform`'u yazar |

Duraklatma: `set_paused(world, true)` hepsini, `pause(e)` tek uçağı dondurur.

### Eklentiyi kaldırmak

```cpp
// Önce bütün Control nesnelerini ve bekleyen cevapları bırak, sonra:
fm::ecs::unload(world);
// Artık FreeLibrary / dlclose çağrılabilir.
```

Varlıklar ve oyunun kendi bileşenleri kalır; uçakların uçuş durumu ve emirleri gider. Eklentinin
oyunla aynı Flecs kitaplığını kullanması şarttır (README, "Plugin DLLs").

resim eklentisinde `connect<resim::core::Transform>(...)` çağrısından sonra `bind_world(world)`
demoları ve üç Ankara havaalanını ekler; bkz. [`DEMOS.md`](DEMOS.md).

## 2. Emirler

Emir, uçağa sonucu söyler; aradaki adımları modül tamamlar: piste taksi, uçuştan önce kalkış,
seyir irtifası, geç alçalma, yaklaşma.

### Pistler

Kalkış ve iniş adıyla kayıtlı pistleri kullanır:

```cpp
#include "fm/ecs/orders.hpp"

// Pist başı (irtifa = pistin rakımı), gerçek yön, uzunluk
fm::ecs::add_runway(world, "Akinci", { 40.0672, 32.5559, 857.0 }, 34.0, 3000.0);
fm::ecs::add_turkish_runways(world); // Ankara, İstanbul, İzmir ve Adana'nın gerçek pistleri, iki yönlü
```

`add_turkish_runways()` pistleri "Ankara Esenboga 03C", "Istanbul 35R", "Izmir Adnan Menderes
34R" gibi adlarla ekler. Emirde havaalanı ya da şehir yeter: `Land{"Izmir"}`. Büyük/küçük harf,
boşluk, tire ve Türkçe harfler fark etmez.

### Emir vermek

```cpp
using namespace fm::ecs;

order(jet, Takeoff {}, GoTo { { 40.30, 32.70, 5000.0 } }, Land { "Akinci" }); // öncekilerin yerine
then(jet, Takeoff {}, Loiter {});                                             // sona eklenir

order(uav, Loiter { { 40.10, 32.60, 3000.0 }, 2000.0, 600.0 }, Land { "Akinci" }); // 2 km yarıçap, 10 dakika
order(uav, Follow { truck });                                                      // araç, gemi, uçak
form_up(jet, { wing1, wing2 }, FormationShape::Vic, 50.0);                         // aralık 50 m

cancel_orders(jet); // yaptığına devam eder
```

| Emir | Ne yapar | Boş bırakılınca |
|---|---|---|
| `Takeoff { pist }` | Gerekirse taksi yapar, kalkar | Durduğu havaalanının pisti; kayıtlı pist yoksa burnunun yönü |
| `GoTo { nokta, hız, ... }` | Noktaya uçar: hemen tırmanır, geç alçalır | İrtifa şimdiki (kalkıştan sonra mesafeye uygun), hız seyir hızı |
| `Land { pist }` | Piste gider, iner ve durur | En yakın pist; helikopter olduğu yere iner |
| `Loiter { nokta, yarıçap, saniye, ... }` | Noktanın çevresinde tur atar; helikopter ve gemi yarıçapsız durur | Bulunduğu yer, araca uygun yarıçap |
| `Hold { yön, irtifa, hız, saniye, ... }` | Düz uçar | Şimdiki yön ve irtifa |
| `Wait { saniye }` | Yaptığına o kadar devam eder | |
| `Follow { lider, mesafe, yükseklik, saniye }` | Liderin arkasında gider; çok yavaş ya da yerdeki liderin üstünde tur atar | Araca uygun mesafe |
| `Formation { lider, dizilim, sıra, aralık, saniye }` | Kolda uçar | V dizilimi, ilk boş yer |

Hızın türünü `speed_ref` (TAS, CAS, Mach, knot), irtifanın türünü `altitude_ref` (deniz
seviyesi, araziden, şimdiki) belirler.

### Bilinmesi gerekenler

* **Süreli emirler** (`Loiter`, `Hold`, `Follow`, `Formation`) süreyi yerine varınca saymaya
  başlar. Süre verilmezse arkalarından emir gelene kadar sürer; gelen emir uçak yerine varır
  varmaz başlar. 10 dakika tur için iki yol vardır: `Loiter`'a 600 s vermek ya da
  `Loiter{p}, Wait{600}, Land{}`.
* Yalnızca gereken yapılır: yerdeki uçağa `GoTo` verilirse önce kalkar, havadaki uçağa
  `Takeoff` hemen biter.
* Emirler bitince havadaki uçak olduğu yerde bekler (uçak tur atar, helikopter asılı kalır).
* Emirler sistemlerin içinden ve uçak uçuş yapay zekâsı almadan önce de verilebilir; bekler.
* Yerine getirilemeyen emir (bilinmeyen pist, kendini izleyen kol) sonrakileri de düşürür.
* Emirlerle doğrudan komutları (`agent(e)->go_to()`) aynı uçakta karıştırma; önce
  `cancel_orders(e)` çağır.

### Ne oldu? Olay günlüğü

```cpp
for (const fm::ecs::OrderEvent& event : fm::ecs::order_events(world, last))
{
    last = event.number;
    // 12.4 jet Failed Land Atlantis: no runway called 'Atlantis'
    std::printf("%.1f %s %s %s: %s\n", event.time, event.name.c_str(), to_string(event.type), event.order.c_str(), event.text.c_str());
}
```

Başlayan her emir `Finished`, `Failed` ya da `Cancelled` ile biter. Sırası gelmeden düşürülen
emrin olayı yoktur. Son 1000 olay tutulur. Kalan emirler: `orders(e)`.

## 3. Otopilot

Oyunun kendi hareket ettirdiği uçaklar için. Oyunun `Transform`'u 2 saniye değişmezse uçuş modeli
uçağı o konum, yön ve hızda devralır ve emirlerini uçar. Oyun konumu ya da yönü yeniden yazdığı
anda uçak oyuna geri döner.

```cpp
#include "fm/ecs/autopilot.hpp"

fm::ecs::enable_autopilot(e, fm::presets::jet_trainer());      // ya da (e, tip, bekleme süresi)
fm::ecs::order(e, fm::ecs::GoTo { { 40.30, 32.70, 5000.0 } }); // isteğe bağlı, her an verilebilir

if (fm::ecs::autopilot_state(e) == fm::ecs::AutopilotState::Engaged)
{
    // uçuş modeli uçuruyor; Standby: oyunda ya da park hâlinde, Off: kapalı
}
fm::ecs::disable_autopilot(e);
```

| Devralınan | Emri varsa | Emri yoksa |
|---|---|---|
| Havadaki uçak | Emirlerini uçar | Olduğu yerde bekler |
| Park hâlindeki uçak | Emirlerini uçar | Dokunulmaz |
| Hareket eden gemi | Emirlerini uygular | Durur |

* Oyun uçağı geri alınca kalan emirler saklanır; yarım kalan emir sonraki devralmada baştan başlar.
* Oyunda olduğu sürece uçağın uçuş yapay zekâsı yoktur: `agent(e)` `nullptr` döner.
* Park ile uçuş, arazi yüksekliğinden ayrılır: bu uçaklara da `TerrainHeight` yaz ya da pistleri
  kaydet.
* Oyun duran uçağın `Transform`'una her kare kendi değerini yazıyorsa uçağı her seferinde geri
  almış olur.

## 4. Kontrol katmanı (arayüzler için)

`fm::ecs::Control` bir panelin ya da sağ tık menüsünün ihtiyacını karşılar. Hiçbir arayüz
kitaplığına bağlı değildir. Oyunun iş parçacığında bir kere alınır, sonra her iş parçacığından
kullanılır; kopyalaması ucuzdur.

```cpp
#include "fm/ecs/control.hpp"

const fm::ecs::Control ui = fm::ecs::control(world); // connect() sonrasında, dünyanın iş parçacığında
```

### Durum okumak

```cpp
const auto status = ui.status(); // son karenin kopyası, değişmez
for (const fm::ecs::AircraftStatus& a : status->aircraft)
{
    // a.name, a.callsign, a.type, a.mode, a.phase, a.autopilot, a.position, a.height,
    // a.heading, a.airspeed, a.fuel ...
    const std::string now = a.orders.empty() ? "-" : a.orders.front(); // "GoTo 40.3 32.7 5000"
}
const fm::ecs::AircraftStatus* selected = status->find(id); // nullptr: listede yok
```

Listede uçuş yapay zekâsı, otopilotu ya da emri olan her varlık vardır. Bilinmeyen sayı NaN'dır.
Uçağı oyun uçuruyorsa (`flight_ai == false`) `mode` ve `phase` anlamsızdır.

### Komut vermek

Komutlar bir sonraki karede işlenir ve cevap verir. Değerler metindir; sayılar noktayla yazılır.

```cpp
std::future<fm::ecs::CommandResult> answer = ui.order(id, {
    { "GoTo", { { "latitude", "40.30" }, { "longitude", "32.70" }, { "altitude", "5000" } } },
    { "Land", { { "runway", "Izmir" } } },
});

// Arayüzün zamanlayıcısında; beklemeden bak:
if (answer.valid() && answer.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
{
    const fm::ecs::CommandResult result = answer.get();
    show(result.ok, result.text); // "OK" ya da neyin yanlış olduğu
}
```

Bir parça yanlışsa hiçbir emir verilmez, uçak eski emirlerine devam eder.

### Arayüz öğesi → çağrı

| Arayüzde | Çağrı |
|---|---|
| Uçak listesi, durum paneli | `ui.status()` |
| "Emir ver" menüsü | `order_catalogue()`: ad, açıklama, parametreler |
| Emir formu | `ParameterInfo`: tür, birim, zorunlu mu, varsayılan, seçenekler, sınırlar |
| Pist seçme kutusu | `ui.runways()` |
| Lider seçme kutusu | `ui.status()`; değer olarak uçağın adı ya da `#numara` |
| Uygula / Sıraya ekle | `ui.order(id, formlar)` / `ui.then(id, formlar)` |
| Emirleri iptal et | `ui.cancel_orders(id)` |
| Seçilenleri kola sok | `ui.form_up(lider, kol_uçakları, dizilim, aralık)` |
| Otopilot anahtarı ve tip kutusu | `ui.enable_autopilot(id, "hurjet")`, `ui.disable_autopilot(id)`, `vehicle_types()` |
| Duraklat | `ui.pause(id, true)`, `ui.pause_all(true)` |
| Olay günlüğü | `ui.events(son_numara)` |
| Komut satırı | `ui.command("...")`, bkz. [5. bölüm](#5-metin-komutları) |
| Başka her şey | `ui.run([](flecs::world& w) { ...; return CommandResult { true, "OK" }; })` |

Emir formu katalogdan kurulur; yeni bir emir eklendiğinde arayüz değişmez:

```cpp
for (const fm::ecs::ParameterInfo& p : fm::ecs::order_info("Loiter")->parameters)
{
    switch (p.kind)
    {
    case fm::ecs::ParameterKind::Number:  // p.min, p.max, p.unit
    case fm::ecs::ParameterKind::Integer: // tam sayı
    case fm::ecs::ParameterKind::Flag:    // "true" / "false"
    case fm::ecs::ParameterKind::Choice:  // p.choices
    case fm::ecs::ParameterKind::Runway:  // ui.runways()
    case fm::ecs::ParameterKind::Entity:  // ui.status()
        add_field(p.name, p.default_value, p.help, p.required);
    }
}
```

Boş bırakılan değer varsayılan sayılır; formdaki boş alanları ayıklamak gerekmez.

### Hangi iş parçacığında ne çağrılır

| Her iş parçacığında | Yalnızca dünyanın iş parçacığında |
|---|---|
| `Control`'ün bütün üyeleri | `control(world)` |
| `order_catalogue()`, `order_info()`, `vehicle_types()` | `order()`, `then()`, `command()` ve dünya ya da varlık alan diğer işlevler |

Arayüz dünyanın iş parçacığında çalışıyorsa da `Control` kullanılabilir; yalnızca cevabı `get()`
ya da `wait()` ile bekleme, program kilitlenir.

### Hazır Qt paneli ve sağ tık menüsü (`fm::qt`)

Yukarıdaki tablonun tamamı Qt widget'ı olarak hazırdır (`adapters/qt`, Qt 5; 5.15 ile sınandı). Hepsi
`Control` ile çalışır; dünya başka bir iş parçacığında olabilir. Örnek program:
`examples/qt/flight_panel.cpp` (`fm_qt_panel`).

```cmake
find_package(Qt5 REQUIRED COMPONENTS Widgets)   # projenin kendi Qt'si, flight-model'den önce
add_subdirectory(external/flight-model)
target_link_libraries(eklenti PRIVATE fm::qt)   # fm::flecs'i de getirir
```

| Sınıf | Ne |
|---|---|
| `FlightLink` | Dünyayla bağlantı: durumu 100 ms'de bir okur, komut gönderir, cevabı `answered()` sinyaliyle verir |
| `FlightPanel` | Uçak listesi, emir formu, otopilot, duraklatma, olay günlüğü, komut satırı; pencereye ya da dock'a konur |
| `FlightMenu` | Bir varlığın sağ tık menüsüne "Flight" alt menüsü: kalk, in, git, bekle, takip, kol, otopilot, duraklat |
| `OrderEditor` | Yalnız emir formu; kendi pencerende kullanmak için |

```cpp
#include "fm/ecs/control.hpp"
#include "fm/qt/flight_link.hpp"
#include "fm/qt/flight_menu.hpp"
#include "fm/qt/flight_panel.hpp"

// Arayüzün iş parçacığında:
auto* link = new fm::qt::FlightLink(window);
auto* panel = new fm::qt::FlightPanel(link);
dock->setWidget(panel);

// Dünyanın iş parçacığında, connect() sonrasında:
link->setControl(fm::ecs::control(world));
```

rpe'nin varlık listesine bağlamak (rpe'de değişiklik gerekmez). Kancayı, tarayıcıyı oluşturan
modülün **kendi `.cpp`'si** eklemeli; bkz. [Ayrı DLL'ler](#ayrı-dlller):

```cpp
auto* menu = new fm::qt::FlightMenu(link, window);
const int hook = browser->addEntityMenuHook([menu](qulonglong id, QMenu& m) { menu->addTo(id, m); });

// Seçim iki tarafta aynı kalsın:
connect(browser, &rpe::EntityComponentBrowser::entityIdSelected, panel, &fm::qt::FlightPanel::selectEntity);
connect(panel, &fm::qt::FlightPanel::entitySelected,
        browser, QOverload<qulonglong>::of(&rpe::EntityComponentBrowser::selectEntity));
```

Başka bir listede ya da haritada aynı menü `menu->addTo(id, popup)` ile açılır; birden çok uçak için
`addTo({ lider, kol1, kol2 }, popup)` "Form up behind ..." seçeneğini de ekler. Haritaya tıklanan nokta
`panel->setPoint(enlem, boylam)` ile emir formuna yazılır.

* Uçuş yapay zekâsı da otopilotu da olmayan varlıkta menü önce "Autopilot"u gösterir. `Transform`'u olmayan varlıkta "Flight" çıkmaz.
* Menüden verilen komut reddedilirse nedeni bir ileti kutusunda görünür. Kendin göstermek için
  `menu->setShowProblems(false)` ve `FlightLink::answered` sinyali.
* Yeni bir emir kataloga eklenince formda ve "Order with values" menüsünde kendiliğinden çıkar.

#### Ayrı DLL'ler

Uçuş modülü, onu gösteren arayüz ve rpe'nin tarayıcısı ayrı DLL'lerde olabilir:

| DLL | Bağlar | İşi |
|---|---|---|
| Runtime | `fm::flecs` | `connect()`, `fm::ecs::control(world)`; Qt gerekmez |
| Uçuşun editörü | `fm::qt` | `FlightLink`, `FlightPanel`, `FlightMenu`; panel sıradan bir `QWidget`'tır, her dock'a konur |
| rpe'nin tarayıcısı | `rpe::gui` | Tarayıcı, ve başkalarının menüsü için bir işlev |

* Hepsi aynı Flecs ve aynı C++ çalışma zamanı (`/MD`) ile derlenir; `fm` sürümleri aynı olur.
* `Control` kopyalanarak verilir. Verilen emirlerin kodu runtime'ındır: editör, emri yoldayken de
  kaldırılabilir. (`Control::run()` ile verilen kendi işlevin hariç; cevabı gelene kadar DLL'in
  kalmalı.)
* **Runtime kaldırılmadan önce editör bırakmalı:** `link->clearControl()`, her iş parçacığından
  çağrılır. Runtime yeniden yüklenince `link->setControl(...)` ile devam eder; panel kapanmaz.
* **`browser->addEntityMenuHook()`'u tarayıcının DLL'i dışından çağırma.** rpe'nin widget'ları statik
  kitaplıktır; çağrı, çağıran DLL'in kodunu tarayıcıda bırakır ve `removeMenuHook()` onu geri almaz.
  O DLL kalkınca sağ tık çöker. Tarayıcının sahibi olan sınıfa iki işlev koy ve onları çağır:

```cpp
// Tarayıcının DLL'inde, .cpp içinde (başlıkta inline değil):
int EditorPlugin::add_entity_menu(std::function<void(qulonglong, QMenu&)> hook)
{
    return browser_->addEntityMenuHook(std::move(hook));
}
void EditorPlugin::remove_entity_menu(int handle)
{
    browser_->removeMenuHook(handle);
}
```

#### Kapatırken

Uçuş modülünün DLL'i kaldırılmadan önce:

```cpp
browser->removeMenuHook(hook); // menünün kodu da o DLL'de
delete menu;
delete panel;
link->clearControl();          // her iş parçacığından; dönünce modülden hiçbir şey tutulmaz
delete link;
```

## 5. Metin komutları

Aynı emirler metin olarak: konsol, sohbet satırı ya da senaryo dosyası için.

```cpp
#include "fm/ecs/commands.hpp"

const std::string text = fm::ecs::command(world, "hurjet 12 takeoff; goto 40.3 32.7 5000; land izmir");
if (text.starts_with("[ERR]"))
{
    show(false, text); // neyin yanlış olduğunu söyler; hiçbir emir verilmedi
}
ui.command("viper* land akinci"); // başka bir iş parçacığından
```

Bir komut önce kime, sonra ne yapılacağını söyler. Emirlerin arasına `;` konur. Cevap `OK` ile
başlar ve anlaşılan emirleri yazar; bu metin yeniden komut olarak kullanılabilir.

```console
> hurjet 12 takeoff; goto 40.3 32.7 5000; land izmir
OK Hurjet_Block2_0012_Ankara: Takeoff; GoTo 40.3 32.7 5000; Land izmir
> h1 = hurjet 12
OK h1 = Hurjet_Block2_0012_Ankara
> h1 loiter 40.1 32.6 3000 radius=2000
OK Hurjet_Block2_0012_Ankara: Loiter 40.1 32.6 3000 radius=2000
> h1 then wait 600; land
OK Hurjet_Block2_0012_Ankara: then Wait 600; Land
> kaan formup viper* echelon_right spacing=60
OK Viper-1, Viper-2: Formation "Kaan Lead" shape=echelon_right spacing=60
> viper land
[ERR] 'viper' fits several: #612 Viper-1, #613 Viper-2
> h1 goto 40,3 32,7
[ERR] GoTo: latitude: '40,3' is not a number
```

### Kime

| Yazılan | Kim |
|---|---|
| `Hurjet_Block2_0012_Ankara` | Tam ad. Büyük/küçük harf, boşluk, tire, alt çizgi, Türkçe harf fark etmez |
| `hurjet 12` | Adın sırayla geçen parçaları, yalnızca birine uyuyorsa. Sayılar bütün sayılır: `viper 1`, Viper-12 değildir |
| `#612` | Numarası (`list` gösterir) |
| `h1` | Çağrı adı: `h1 = hurjet 12`, `kol = viper 1, viper 2`, silmek için `h1 = none` |
| `viper*`, `*ankara` | Kalıba uyan herkes |
| `viper 1, h1` | Birkaçı |
| `all` | Bütün uçaklar |
| (boş) | `select` ile seçilenler |

Birden çok uçağa uyan ad reddedilir ve adaylar listelenir. Adında komut kelimesi geçen varlık
tırnak ister: `"Hold Alpha" land`. C++'ta aynı aramayı `find_entity()` ve `find_entities()` yapar.

### Ne

| Komut | İş |
|---|---|
| `takeoff`, `goto`, `land`, `loiter`, `hold`, `wait`, `follow`, `formation` | [2. bölümdeki](#emir-vermek) emirler |
| `<uçak> then <emirler>` | Sona ekler |
| `<uçak> cancel` | Emirlerini siler |
| `<uçak>` ya da `<uçak> status` | Ne yaptığını ve bütün emirlerini yazar |
| `<lider> formup <uçaklar> [dizilim] [spacing=]` | Kola sokar |
| `<uçak> autopilot [tip] [delay=]`, `autopilot off` | Otopilot; tip verilmezse addan okunur |
| `<uçak> pause`, `<uçak> resume` | Dondurur, sürdürür |
| `spawn <tip> <ad> <pist> [along=] [right=]` | Pistte park hâlinde yeni uçak (pist boyunca ve sağa doğru m) |
| `spawn <tip> <ad> <enlem> <boylam> [irtifa] [heading=] [speed=]` | Noktada yeni uçak; irtifa verilmezse yerde |
| `select <uçaklar>`, `select none` | Adsız komutların kime gideceği |
| `list`, `types`, `runways` `[parça]` | Uçaklar, tipler, pistler |
| `help [komut]` | Yardım: `help loiter` bütün değerleri açıklar |

Değerler `help`'teki sırayla ya da `ad=değer` olarak verilir; adın başı yeter (`alt=3000`). Enlem
ve boylamın yerine pist, havaalanı ya da varlık adı yazılabilir: `goto esenboga 4000`.

### Betik

Birden çok satır bir betiktir. `;` ile biten satır alttakiyle sürer, `//` açıklamadır.

```cpp
const std::string result = fm::ecs::command(world, R"(
    // İki Hürjet kalkar ve kola girer
    spawn hurjet "Hurjet Lider" akinci along=100
    spawn hurjet Kol akinci right=-40
    hurjet lider takeoff;
        goto 40.30 32.55 4000;
        loiter
    hurjet lider formup kol trail
)");
```

Betik ilk hatada durur (`[ERR] line 4: ...`); önceki satırların yaptığı kalır.

### Kendi komutların

```cpp
// "run gece" komutu; help çıktısında da görünür
fm::ecs::add_command(world, { "run", "run <senaryo>", "Senaryo başlatır.",
                                [](flecs::world& w, const std::string& name) {
                                    return start_scenario(w, name) ? "OK " + name : "[ERR] " + name + " yok";
                                } });

// spawn, uçağı oyunun kendi yoluyla oluştursun (prefab, model ...)
fm::ecs::set_spawner(world, [](flecs::world& w, const fm::ecs::SpawnRequest& r, std::string& error) {
    const auto params = fm::presets::find(r.type);
    if (!params)
    {
        error = r.type + " diye bir tip yok";
        return flecs::entity();
    }
    const flecs::entity e = w.entity(r.name.c_str()).set<game::Transform>({ r.at.latitude, r.at.longitude, r.at.altitude, 0.0, 0.0, r.heading });
    e.add<fm::ecs::TerrainHeight>();
    fm::ecs::attach_geo(e, *params, r.at, r.heading, r.speed, r.on_ground);
    return e;
});
```

resim eklentisinde `bind_world()` bunları yapar: `run`, `stop`, `scenarios` ve oyunun
platformlarıyla `spawn` hazır gelir.

## 6. Sorun giderme

| Belirti | Olası neden |
|---|---|
| `connect()` boş varlık döndürüyor | Eklenti kendi Flecs kopyasına bağlı ya da merkez geçersiz |
| Uçak emir aldı ama kıpırdamıyor | Uçuş yapay zekâsı yok (`attach_geo` ya da otopilot gerekir), uçak ya da dünya duraklatılmış |
| Otopilot devralmıyor | Oyun `Transform`'u her kare yazıyor, ya da uçak park hâlinde ve emri yok |
| Havadaki uçak park hâlinde sayılıyor (ya da tersi) | `TerrainHeight` yazılmıyor ve yakında kayıtlı pist yok |
| İniş yanlış yükseklikte | `TerrainHeight` o pistin gerçek rakımını vermiyor |
| Arayüzde cevap gelmiyor | Oyun `progress()` çağırmıyor, ya da cevap dünyanın iş parçacığında bekleniyor |
| Qt panelinde "The flight model is not loaded" | `link->setControl(...)` çağrılmadı ya da dünya kapandı |
| rpe menüsünde "Flight" yok | Varlığın `Transform`'u yok, ya da `addEntityMenuHook` başka bir tarayıcıya yapıldı |
| `fm::qt` hedefi yok | CMake Qt 5 Widgets bulamadı (Qt 6 kullanılmaz): `find_package(Qt5 ...)` flight-model'den önce olmalı |
| `... is not a number` | Sayı virgülle yazılmış: `40.3` olmalı |
| `... fits several` | Ad birden çok uçağa uyuyor: daha uzun yaz, `#numara` ya da çağrı adı kullan |
| Emirler kendiliğinden bitti | Olay günlüğüne bak: `Failed` satırının `text` alanı nedeni söyler |
