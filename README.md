# Flight Model

Generic, game-oriented flight AI for aircraft, drones and ships, with a thin
[Flecs](https://github.com/SanderMertens/flecs) 4.x integration.

Attach an agent to an entity, give it a command (or none) and read back position,
velocity, heading/pitch/roll, speeds (TAS, CAS, Mach), g, accelerations, angle of attack
and sideslip every frame. Speeds can be commanded as TAS, CAS or Mach. No pilot inputs are required: each
agent contains its own autopilot.

## Quick start

A game with a latitude / longitude transform connects in one call, then tells its aircraft what to
do:

```cpp
#include "fm/ecs/commands.hpp"
#include "fm/ecs/orders.hpp"
#include "fm/presets.hpp"

// game::Transform { latitude_deg, longitude_deg, alt_m, roll_deg, pitch_deg, yaw_deg, ... }
fm::ecs::connect<game::Transform>(world, 39.93, 32.80);
fm::ecs::add_turkish_runways(world);

fm::ecs::attach_geo(jet, fm::presets::jet_trainer(), {40.20, 32.60, 3000.0}, 90.0, 150.0, false);
fm::ecs::order(jet, fm::ecs::GoTo{{40.30, 32.70, 5000.0}}, fm::ecs::Land{"Izmir"});
fm::ecs::command(world, "jet loiter 40.1 32.6 3000 radius=2000; land esenboga"); // as text, instead of these orders
```

| To | use | |
|---|---|---|
| tell an aircraft what to do | `fm/ecs/orders.hpp` | [Orders](#orders) |
| fly the game's own aircraft when the game lets go of them | `fm/ecs/autopilot.hpp` | [Autopilot](#autopilot) |
| build a panel or a menu, on any thread | `fm/ecs/control.hpp`, `catalogue.hpp` | [Control layer](#control-layer-for-user-interfaces) |
| have that panel and menu ready made, in Qt | `fm/qt/flight_panel.hpp`, `flight_menu.hpp` | [Qt widgets](#qt-widgets) |
| give orders as text | `fm/ecs/commands.hpp`, `entities.hpp` | [Text commands](#text-commands) |
| fly routes and patterns of your own | `fm::ecs::agent(e)` | [Behaviours](#behaviours), [`docs/NAVIGATION.md`](docs/NAVIGATION.md) |

**Türkçe:** entegrasyondan metin komutlarına kadar hepsi [`docs/KILAVUZ.md`](docs/KILAVUZ.md),
dikkat edilecekler [`docs/UYARILAR.md`](docs/UYARILAR.md) içinde.

## Vehicles

| Vehicle class | Model | Presets |
|---|---|---|
| Fixed-wing | Point-mass (3-DOF) flight dynamics with lift/drag polar, jet (afterburner, ram effect) or propeller thrust, thrust lapse with altitude (turbocharged / flat-rated engines keep their rating up to a critical altitude), ISA atmosphere, load-factor/stall/bank limits; attitude derived from angle of attack and bank | `single_engine_fighter` (F-16C class), `twin_engine_fighter` (F-15C class), `turboprop_trainer` (Hürkuş class), `jet_trainer` (Hürjet class), `jet_uav` (Kızılelma class), `propeller_uav` (Anka-S class), `twin_propeller_uav` (Aksungur class); more (Kaan, TB2, TB3, Akıncı, A400M, C-130, KC-135R, Global 6000 classes) and generic ones in `fm/presets.hpp`; by name: `presets::find("tb2")` |
| Helicopter | Thrust-vector dynamics with power-limited performance (momentum theory, ground effect, profile and parasite power, engine and transmission limits), banked turns, sideways/rearward limits | `attack_helicopter` (T129 ATAK class), `heavy_attack_helicopter` (AH-64D class), `transport_helicopter` (CH-47F class) |
| Multirotor | Thrust-vector dynamics: tilts to accelerate, quadratic drag sets top speed | `multirotor` |
| Ship | Propulsion (power and bollard-pull limited) against hull resistance, first-order (Nomoto) steering with a turning circle, speed loss, drift angle and outward heel in turns, pivoting at rest, optional swell; line-of-sight autopilot, station keeping, running aground | `carrier_ship` (TCG Anadolu class LHD, helicopter / UAV carrier) |

The reference-class presets are fitted to published performance and verified by flying them
through the agents: top speed, climb, ceilings, stall, takeoff and landing distances,
helicopter hover ceilings, ship turning circle and stopping distance. Measured values against the references, sources and a tuning
guide: [`docs/PRESETS.md`](docs/PRESETS.md).

## Behaviours

| Command | Fixed-wing | Multirotor |
|---|---|---|
| no command / `cruise()` | straight and level on the current ground track | straight and level, or hover when stationary |
| `hold(course, altitude, speed)` | new track/altitude/speed; speeds as TAS, CAS (m/s or knots: `SpeedRef::CalibratedKnots`) or Mach | same |
| `go_to(point)` | fly to a point (then continue straight, loiter, ...) | fly to a point and stop |
| `follow_route(route)` | fly-by/fly-over waypoints, linear altitude profile, loops | same, plus waypoint hold times |
| `loiter(center, radius)` | orbit | orbit, or hover when radius is 0 |
| `takeoff(plan)` | runway takeoff: taxi out (`plan.taxi`, e.g. from a hangar), line up on the runway or `plan.heading`, roll, rotation, lift-off, flap retraction, climb-out | vertical takeoff |
| `takeoff_flight` / `land_flight` (Flecs) | a leader and its wingmen: staggered line-up, takeoffs at intervals or in pairs, rejoin; echelon, overhead break, touchdowns at intervals on alternating sides of the runway | — |
| `taxi(path, final_heading)` | taxi on the ground and park, e.g. to the apron after landing: pure pursuit, slows for corners, stops on the point facing `final_heading` | — (`false`) |
| `land(runway, options)` | approach to the runway: positioning on the extended centerline, 3 deg glide path, flaps/gear, flare, touchdown, braking; go-around and a new attempt when unstable. `LandingOptions`: overhead pattern (initial, 180 deg break, downwind, base turn, short final) and where the landing roll ends | fly to the runway point and land vertically (`land()` lands where it is) |
| route `on_end = Land` | lands on `route.runway` | lands at the last waypoint |
| `join_formation(slot)` + `set_leader_state()` | formation flight / follow another entity; the leader limits its bank and speed so its widest follower can keep up (`set_formation_lead`, automatic with `fm::ecs::follow`) | same |
| `set_traffic(nearby)` | TCAS-like collision avoidance: climbs or descends away from a predicted conflict (automatic in Flecs) | — (not yet) |
| `land_on(spot)` + `set_leader_state()` | — (not yet) | land on a moving ship deck, ride on it, `takeoff()` from it (`fm::ecs::land_on`) |

Ships take the same commands on the sea surface (altitudes are ignored): `go_to` / routes
ending in `Land` or `Loiter`, and `hover()`, stop and keep station; `loiter` circles;
`agent.ship()->steer(rate)` turns at a fixed rate or full rudder; `takeoff`/`land` return
false. Ships with a flight deck list their landing spots in `ShipParams::deck_spots`. See [`docs/NAVIGATION.md`](docs/NAVIGATION.md).

Altitudes can be absolute or **above terrain** (terrain following). Terrain is only
needed directly below the vehicle (a height-of-terrain query at the entity position); the
slope ahead is estimated from the recent samples to keep a minimum clearance.

## Layout

```
include/fm/, src/          Flecs-independent core (C++20, builds as C++23 too)
  math, atmosphere          vectors, quaternions, aviation angles, ISA
  vehicle_params, presets   parameter sets per vehicle class
  terrain                   terrain monitor (clearance from point samples)
  guidance, route_tracker   L1 path following, waypoint sequencing
  formation                 slots, layouts, leader tracking
  fixed_wing, rotorcraft,   the agents: dynamics + autopilot + navigation modes
  ship
  relocation                rules for continuing after the host moved a vehicle
  flight_agent              single entry point (std::variant over the models)
  frames                    ENU <-> engine world frames (Unity, Unreal, Godot, NED)
  geo                       WGS-84 latitude/longitude/altitude <-> local frame
adapters/flecs/             Flecs module (the only code that includes flecs.h)
  flight_module             loading, attaching, transforms, formations
  orders, runways           what an aircraft should do; the runways of Turkish airports
  autopilot                 takes over aircraft that the game stops moving
  catalogue, control        orders as data, status and commands for user interfaces
  entities, commands        entities by parts of their names, text commands
adapters/qt/                Qt widgets on top of control: a panel and context menu entries
tests/                      core, Flecs and Qt tests (no external test framework)
examples/                   headless CSV scenarios, Flecs integration, navigation snippets
examples/qt/                the Qt widgets with a small game
examples/resim/             live Ankara demos of the resim plugin (needs the game's headers)
docs/KILAVUZ.md             guide: integration, orders, autopilot, interfaces, text commands (Turkish)
docs/ROADMAP.md             roadmap (Turkish)
docs/EXTENDING.md           adding a new vehicle type (Turkish)
docs/NAVIGATION.md          go to / loiter / routes / takeoff and landing examples (Turkish)
docs/PRESETS.md             presets: references, measured performance, tuning (Turkish)
docs/DEMOS.md               live flight demos around Ankara (Turkish)
docs/UYARILAR.md            what to watch out for when embedding it (Turkish)
```

Every agent runs the same pipeline each step:

```
mode (cruise / route / takeoff / formation ...)
  -> guidance (L1 lateral acceleration, altitude and speed targets, terrain floor)
  -> autopilot (bank, flight path angle, throttle; energy-based speed/altitude split)
  -> dynamics (point mass / thrust vector, fixed sub-steps)
  -> FlightState (position, velocity, attitude, speeds, phase)
```

## Building

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Options:

| Option | Default | |
|---|---|---|
| `FM_BUILD_FLECS_MODULE` | `ON` | build `fm::flecs` |
| `FM_FLECS_TARGET` | empty | Flecs target to link; must be the Flecs the host uses. Empty = `flecs_library` when your project has a target of that name, else `flecs::flecs` / `flecs::flecs_static` |
| `FM_FETCH_FLECS` | top-level only | fetch Flecs (`FM_FLECS_TAG`, default `v4.2.0`) when no Flecs target exists; never when added with `add_subdirectory` |
| `FM_FLECS_SHARED` | `OFF` | build fetched Flecs as a shared library |
| `FM_FLECS_HEADER` | empty | header that brings in Flecs when the project has its own wrapper; empty = `<flecs_includer.h>` when it is on the include path, else `<flecs.h>` |
| `FM_BUILD_QT` | `ON` | offer `fm::qt` when Qt 5 Widgets is there: the project's `Qt5::Widgets`, else an installed Qt 5 (5.12 or later; never Qt 6). Inside another project it is only built when something links it |
| `FM_BUILD_TESTS`, `FM_BUILD_EXAMPLES` | top-level only | |

As a subdirectory of a game that already has Flecs, add it after the game's Flecs target:

```cmake
add_subdirectory(external/flight-model)
target_link_libraries(game PRIVATE fm::flecs)   # or fm::core without Flecs
```

A Flecs target called `flecs_library`, `flecs::flecs` or `flecs::flecs_static` and a wrapper
header called `flecs_includer.h` are found without any setting (`tests/integration` is such a
game). The wrapper must be in an include directory of the Flecs target for the module's own
sources to see it. Other names:

```cmake
set(FM_FLECS_TARGET my_flecs CACHE STRING "" FORCE)
set(FM_FLECS_HEADER "<my_flecs.h>" CACHE STRING "" FORCE)
```

Use the sources from here (submodule, `add_subdirectory`) rather than a copy: then an update is
a `git pull`, not a merge. Projects that do not build with CMake add the sources; a wrapper
header not called `flecs_includer.h` is named by defining `FM_FLECS_HEADER`. Customisations go next to the module instead of into it: bridge
systems in the module scope (see [Plugin DLLs](#plugin-dlls-load--unload-at-runtime)), commands
through `fm::ecs::agent(e)`. The repository's `.clang-format` keeps format-on-save in this
style when the sources sit inside a project that has its own.

## Using it with Flecs

```cpp
#include "fm/ecs/flight_module.hpp"
#include "fm/presets.hpp"

world.import<fm::ecs::FlightModule>();
fm::ecs::set_frame(world, fm::WorldFrame::unity());   // or unreal(), godot(), enu(), ned(), custom

// Aircraft parked on a runway point (world coordinates); heading is ENU (clockwise from North).
const double heading = fm::ecs::heading_from_world_forward(world, runway_direction);
fm::ecs::attach_at(plane, fm::presets::airliner_jet(), runway_point, heading, 0.0, /*on_ground*/ true);

fm::Route route;                                       // ENU meters: x east, y north, z altitude
route.waypoints.push_back({.position = {20000, 5000, 3000}});
route.waypoints.push_back({.position = {40000, 0, 300}, .altitude_ref = fm::AltitudeRef::AboveTerrain});
fm::ecs::agent(plane)->follow_route(route);            // a parked aircraft takes off first

// Formation: wingman keeps a slot relative to the lead (any entity with a FlightController
// or an fm::ecs::TrackedPose can be followed).
fm::ecs::follow(wingman, plane, fm::formation::echelon_right(0, 60.0));
```

More command examples (go to a point, loiter, hover, routes with fly-over / speeds /
terrain following / patrol loops / waypoint holds, runway takeoff and landing, commands as
game components): [`docs/NAVIGATION.md`](docs/NAVIGATION.md), all taken from the
self-checking [`examples/navigation.cpp`](examples/navigation.cpp).

Per frame:

* **Inputs (optional)**: `fm::ecs::TerrainHeight` (ground height under the entity, world
  units along the world up axis) or `fm::ecs::HeightAboveGround`, and `fm::ecs::Wind`.
* **Output**: `fm::ecs::FlightPose` (world position, rotation quaternion for the asset,
  velocity, heading/pitch/roll in degrees, speeds, landing gear position, engine and rotor rpm, mode, phase) and, in geodetic worlds,
  `fm::ecs::GeoPose`. Copy it into your own transform in a later phase.
* **Moving an entity**: writing a new position or heading into `FlightPose` / `GeoPose`
  (or into your transform, see `bind_geo_transform`) teleports it; the agent continues
  from there (see [Moving entities](#moving-entities-teleport-respawn)).
* Systems run in `OnUpdate`: commands, autopilot, orders, flight sequences, followers and traffic
  (single threaded), then `FlightSystem` (multi-thread safe). `flight_module.hpp` lists them.

### Pausing

The flight systems can be paused while the rest of the world keeps running, e.g. from an
observer on the game's own pause state:

```cpp
fm::ecs::set_paused(world, true);   // all agents; fm::ecs::is_paused(world)
fm::ecs::pause(entity);             // one agent (fm::ecs::Paused tag); resume(entity)
fm::ecs::set_max_step(world, 0.25); // longest simulated time per frame (hitches)
```

A paused agent keeps its full state and continues where it stopped; the paused time is
not simulated. Paused leaders report zero velocity to their followers.

### Moving entities (teleport, respawn)

The game does not call anything to move an entity: it changes its transform, and the
module notices. Before each step `FlightSystem` compares `FlightPose` (position, heading,
rotation) and `GeoPose` (latitude, longitude, altitude, yaw) with what it wrote in the
previous frame; a difference means the game moved the entity, and the agent continues
from the new pose (`FlightAgent::relocate`, also usable without Flecs):

* **Corrections** (up to 50 m, 20 m vertically, 10 deg) only move the vehicle; its task
  continues unchanged.
* **Jumps** restart the current task from the new place: the route leg starts at the new
  position (no flying back), straight-and-level flight continues on the new heading and
  altitude, positions held "here" move along (orbits and hovers given a point stay),
  a landing approach starts over, followers rejoin. Speed is kept; a drone's velocity
  turns with its new heading.
* **Ground**: a grounded vehicle given a new altitude more than 5 m above the ground starts
  flying there (fixed-wing at cruise speed at least); otherwise it stays on the ground at
  the new place, e.g. continuing a takeoff roll along its new heading. An airborne
  vehicle placed below the ground is lifted just above it.
* **Absurd poses** (NaN, latitude beyond 90, more than 100 km up, a point the geodetic
  projection cannot represent) are refused and overwritten with the agent's pose.
* Roll and pitch written by the game are ignored: the model computes the attitude.

With a geodetic transform component, `bind_geo_transform` creates the bridge both ways:

```cpp
// game::Transform { double latitude_deg, longitude_deg, alt_m, roll_deg, pitch_deg, yaw_deg; }
fm::ecs::bind_geo_transform<game::Transform>(world);
```

* PreUpdate: a `Transform` the game changed is copied into `GeoPose`.
* PostUpdate: `GeoPose` is copied into `Transform`, except when the game changed the
  `Transform` during this frame (for example in a system after `FlightSystem`): that
  change is taken over at the next PreUpdate instead of being overwritten.

The systems are created in the module scope, so `unload()` removes them. A component with other
member names works too when it starts with six doubles in this order (more members may follow):
through `connect` below, or `bind_geo_transform(world, component_entity)`. With other
transform layouts write the two bridges yourself: copy your transform into
`FlightPose`/`GeoPose` in PreUpdate when it changed, and back in PostUpdate.

### Geodetic worlds (latitude / longitude / altitude)

When the game's transform is geodetic, set a projection origin near the middle of the play
area. Agents then fly in a local frame whose z is the geodetic altitude, so level flight
keeps its altitude over the curved Earth and terrain heights are used as they are.

```cpp
// Loads the module, sets the origin and binds the game's transform (both directions).
fm::ecs::connect<game::Transform>(world, 41.1, 29.1);
// The same without the C++ type:
//   fm::ecs::connect(world, 41.1, 29.1, world.lookup("game::Transform"));
// Step by step: load(world), set_geo_origin(world, 41.1, 29.1), bind_geo_transform<T>(world).

// Parked on a runway, true heading 090 (yaw in degrees); altitude = ground height.
fm::ecs::attach_geo(plane, fm::presets::regional_turboprop(), {41.02, 28.95, ground}, 90.0, 0.0, true);

// Commands take local positions: convert latitude/longitude with to_local().
fm::ecs::agent(plane)->go_to(fm::ecs::to_local(world, {41.30, 29.30, 2500.0}));
// True courses (deg) become local headings with local_heading().
fm::ecs::agent(plane)->hold(fm::ecs::local_heading(world, 180.0, here), 2500.0, 140.0);
```

* Input: `TerrainHeight` in meters (the height-of-terrain under the entity).
* Output: `fm::ecs::GeoPose { latitude, longitude, altitude, roll, pitch, yaw }` (degrees,
  meters, yaw = true heading).
* Followable non-flying entities provide `fm::ecs::TrackedGeoPose`.
* A game transform with `latitude_deg, longitude_deg, alt_m, roll_deg, pitch_deg, yaw_deg`
  (the `fm::ecs::GeoTransform` concept; yaw = true heading) is bound with
  `fm::ecs::bind_geo_transform<T>(world)` (both directions, teleports included).
* Accuracy: exact round trip; horizontal scale error 0.01% at 100 km and 0.1% at 300 km
  from the origin.

[`examples/flecs_integration.cpp`](examples/flecs_integration.cpp) shows a complete game
setup with a `Transform { latitude_deg, longitude_deg, alt_m, roll_deg, pitch_deg, yaw_deg }`
component, a height-of-terrain
system, bridge systems, a runway takeoff, a jet formation (one wingman is teleported by the
game and rejoins) and a drone following a truck.

### Orders

`fm/ecs/orders.hpp`: tell an entity what to do; the module adds what is missing (taxiing back to
the runway start, the takeoff before a flight, cruise altitude, a late descent, the approach).

```cpp
#include "fm/ecs/orders.hpp"
using namespace fm::ecs;
add_runway(world, "Akinci", {40.0672, 32.5559, 857.0}, 34.0, 3000.0); // threshold, true heading, length

order(jet, Takeoff{}, GoTo{{40.30, 32.70, 5000.0}}, Land{"Akinci"}); // instead of what it had
then(jet, Takeoff{});                                                // appended

order(uav, Loiter{{40.10, 32.60, 3000.0}, 2000.0, 600.0}, Land{"Akinci"}); // 10 minutes, radius 2 km
order(uav, Follow{truck});                       // any entity with the game's transform
form_up(jet, {wing1, wing2}, FormationShape::Vic); // parked wingmen take off after their leader
```

`add_turkish_runways(world)` registers the real runways of the airports of Ankara, Istanbul, Izmir and
Adana, both directions of each ("Ankara Esenboga 03C", "Istanbul 35R", "Izmir Adnan Menderes 34R" ...).
An airport or city is enough as a name: `Land{"Izmir"}`. The aircraft need the real height of the
ground (`TerrainHeight`) there.

`Hold` flies straight on, `Wait` goes on with what the aircraft is doing. Fixed-wing aircraft orbit
over a leader that is too slow for them, or that lands.

Orders can be given from any system and before the entity has its flight AI. Out of orders, an
aircraft in the air waits where it is. The header lists the rules.

### Autopilot

`fm/ecs/autopilot.hpp`: for aircraft the game moves itself. When the game's transform has not
changed for 2 seconds, the flight model takes over at that position, yaw and speed and carries out
the entity's orders (without any it waits there). As soon as the game writes another position or
yaw, the game has the aircraft back; orders that are left begin again at the next takeover.

```cpp
#include "fm/ecs/autopilot.hpp"
fm::ecs::enable_autopilot(e, fm::presets::jet_trainer());       // after connect(); or (e, params, delay)
if (fm::ecs::autopilot_state(e) == fm::ecs::AutopilotState::Engaged) { ... } // Off, Standby, Engaged
fm::ecs::disable_autopilot(e);
```

* Parked aircraft (and ships that lie still) are left alone until they get an order. To tell
  parked from flying, write `TerrainHeight` for these aircraft too, or register the runways.
* While the game flies the aircraft it has no flight AI: `agent(e)` is `nullptr`.
* The game must not write its own transform every frame to an aircraft that stands still: that
  takes it back each time.

### Control layer for user interfaces

`fm/ecs/control.hpp`: what a panel or a context menu needs, from its own thread. No UI toolkit is
used.

```cpp
#include "fm/ecs/control.hpp"
fm::ecs::Control ui = fm::ecs::control(world); // on the world's thread, after connect(); cheap to copy

// Any thread, e.g. in a timer of the interface:
const auto status = ui.status();               // a copy, new after every frame
for (const auto& a : status->aircraft) { ... } // name, type, mode, phase, autopilot, orders left, position, speeds
for (const auto& e : ui.events(last)) { ...; last = e.number; } // Started, Finished, Failed, Cancelled

std::future<fm::ecs::CommandResult> answer = ui.order(id, {
    { "GoTo", { { "latitude", "40.30" }, { "longitude", "32.70" }, { "altitude", "5000" } } },
    { "Land", { { "runway", "Izmir" } } } });
if (answer.wait_for(std::chrono::seconds(0)) == std::future_status::ready) { show(answer.get().text); }
```

* Commands (`order`, `then`, `cancel_orders`, `form_up`, `enable_autopilot`, `disable_autopilot`,
  `pause`, `pause_all`, or any function with `run`) are carried out in the world's next frame and
  answered with "OK" or what is wrong. Do not block on an answer on the world's own thread.
* `fm/ecs/catalogue.hpp` describes what menus and forms offer: `order_catalogue()` lists the orders
  with their parameters (kind, unit, default, range, required), `vehicle_types()` the aircraft
  types, `ui.runways()` the runways.
* In a plugin, drop every `Control` and answer before the DLL is unloaded. The interface may be in a
  DLL of its own, without the flight module: what it asks for is carried out by the module's code.

### Qt widgets

`fm::qt` (Qt 5, made with 5.15) is the control layer as widgets: a panel with the aircraft, an
order form, the autopilot, the event log and a console, and entries for the context menu of an
entity.

```cpp
auto* link = new fm::qt::FlightLink(window);      // the interface's thread
dock->setWidget(new fm::qt::FlightPanel(link));
auto* menu = new fm::qt::FlightMenu(link, window);
menu->addTo(entity_id, popup);                    // a submenu "Flight" in any QMenu

link->setControl(fm::ecs::control(world));        // the world's thread, after connect()
link->clearControl();                             // any thread, before the module's DLL is unloaded
```

`addTo` fits a menu hook such as rpe's `addEntityMenuHook`. The forms are built from the catalogue.
The order of things in a plugin and the details: [`docs/KILAVUZ.md`](docs/KILAVUZ.md) (Turkish) and
the headers in `adapters/qt/include/fm/qt`.

### Text commands

`fm/ecs/commands.hpp`: the same orders as text, for a console, a chat line or a scenario file.

```cpp
#include "fm/ecs/commands.hpp"
std::string answer = fm::ecs::command(world, "hurjet 12 takeoff; goto 40.3 32.7 5000; land izmir");
// "OK Hurjet_Block2_0012_Ankara: Takeoff; GoTo 40.3 32.7 5000; Land izmir", or "[ERR] ..."
ui.command("viper* land akinci");              // the same from another thread, see Control
```

```
list viper                                     aircraft with their numbers and orders
h1 = hurjet 12                                 a call sign; "wings = wing 1, wing 2" for several
h1 loiter izmir 3000 radius=2000               values in the order of the catalogue, or by name
h1 then wait 600; land                         after the orders it has
select h1                                      whom commands without a name are for
kaan lead formup viper* echelon_right spacing=60
h1 autopilot; takeoff                          an aircraft of the game, its type from its name
spawn f16 "Viper 5" akinci along=60            a new aircraft at a runway, or at a point in the air
help goto                                      also: types, runways, status, cancel, pause, resume
```

* Names can be long: any parts of it that fit only one aircraft are enough. Numbers count as a
  whole ("viper 1" is not Viper-12, "12" is `0012`). When several fit, the answer names them.
  `#612`, `viper*`, `all` and lists with commas work too. In C++: `find_entity()`,
  `find_entities()` and `set_callsign()` in `fm/ecs/entities.hpp`.
* Nothing is ordered when a part of the command is wrong. Several lines are a script, carried out
  up to the first error.
* `add_command()` adds commands of the host, `set_spawner()` its own way to create aircraft.

### Flecs upgrades

The core never includes Flecs. The adapter uses a small, plain Flecs API surface and
requires Flecs **4.1 or later** (`try_get()` / `try_get_mut()`); it does not check the
Flecs version at runtime. The adapter and its tests have been built against Flecs
**4.1.2, 4.1.6 and 4.2.0**. To try another version:

```sh
cmake -S . -B build -DFM_FLECS_TAG=v4.x.y
```

### Plugin DLLs (load / unload at runtime)

When the module lives in a plugin that the game loads and unloads:

1. **One Flecs runtime.** The plugin must link the Flecs library the host uses
   (`flecs.dll` / `libflecs.so`), built from exactly the same version (Flecs has no ABI
   guarantee even between patch releases) and on Windows with the same C runtime (`/MD`).
   A static copy of Flecs inside the plugin has its own, uninitialized OS API and its own
   component-id counter: the first allocation crashes (`ecs_os_strdup` on Windows) and
   component ids get mixed up.

   When this project is added with `add_subdirectory`, it never downloads Flecs: it links the
   Flecs target your project already has (`flecs_library`, `flecs::flecs`,
   `flecs::flecs_static`, or the one named in `FM_FLECS_TARGET`), so add it after that target:

   ```cmake
   # flecs_library: the game's Flecs (flecs.dll + flecs.lib), e.g. an IMPORTED target
   add_subdirectory(flight-model)
   target_link_libraries(my_plugin PRIVATE fm::flecs)
   ```

   Without any of them the configuration stops with an error. If you have no target yet,
   create one:

   ```cmake
   add_library(flecs_library SHARED IMPORTED)
   set_target_properties(flecs_library PROPERTIES
     IMPORTED_LOCATION "${GAME_SDK}/bin/flecs.dll"
     IMPORTED_IMPLIB   "${GAME_SDK}/lib/flecs.lib"
     INTERFACE_INCLUDE_DIRECTORIES "${GAME_SDK}/include")
   ```

   Do not define `flecs_STATIC` in the plugin. `fm::ecs::connect()` refuses (empty entity) when
   `ecs_os_api` is uninitialized, i.e. the plugin has its own Flecs copy; `fm::ecs::load()`
   does not check it. Neither checks the Flecs version: match it on the host side.
2. **Load** with `fm::ecs::connect<Transform>(world, latitude, longitude)` (or
   `fm::ecs::load(world)` without a geodetic transform) instead of `world.import<>()`, and create the
   plugin's own systems in the module scope (`world.set_scope(fm::ecs::module_entity(world))`).
3. **Unload** with `fm::ecs::unload(world)` before `FreeLibrary` / `dlclose`. It deletes the
   systems, removes the components from all entities while their destructors are still
   loaded and deletes the module entity. Entities stay alive and keep your components; the
   agents' state is gone, so re-adopt aircraft from your transform after a reload.
4. Inside systems `attach*()` is safe; give commands through its `setup` callback, because
   the components only appear at the end of the frame. Pass the module's functions entities
   from the system's iterator (`it.entity(i)`, the `each()` entity). Since Flecs 4.2 only
   those are bound to the system's stage and queue their changes; a handle you kept (in a
   component, a capture) is bound to the real world and applies changes at once, which a
   debug Flecs stops with an assert. Rebind it with `e.stage(it)` (4.2) or `e.mut(it)` (4.1).
5. Host code should not keep queries or cached ids of the module's components across an
   unload.

[`examples/plugin`](examples/plugin) contains a host that loads, unloads and reloads the
plugin while the world keeps running, the plugin itself, and a test plugin linked against
its own static Flecs that must be rejected (`fm_plugin_reload`, `fm_plugin_wrong_flecs`;
built when Flecs is shared, e.g. `-DFM_FLECS_SHARED=ON`). On Windows, put `flecs.dll` next
to the host executable.

## Coordinate frames

The core uses ENU meters (x East, y North, z Up), heading clockwise from North, pitch nose
up positive, roll right wing down positive. `fm::WorldFrame` maps this to the engine:
world directions of East/North/Up, origin, units per meter and the asset's local
forward/right/up axes. `WorldFrame::valid()` checks that the model axes match the world
handedness.

## Switching models

* **Aircraft type**: a different parameter set (`presets::*` or your own
  `FixedWingParams` / `RotorcraftParams` / `ShipParams`), no code change. `fm_performance_report` measures
  any parameter set (see [`docs/PRESETS.md`](docs/PRESETS.md)).
* **Model at runtime** (e.g. level of detail): `FlightAgent::snapshot()` returns initial
  conditions reproducing the current state; build the new agent from it and re-issue the
  command.
* **New vehicle types** (balloon, glider, VTOL, ground vehicle ...): a params struct, an agent
  class implementing the `fm::FlightModel` concept and one line in `fm::AgentVariant`; the
  Flecs module needs no change. Step-by-step guide with a complete worked example:
  [`docs/EXTENDING.md`](docs/EXTENDING.md) (Turkish).

## Examples

```sh
./build/examples/fm_scenarios takeoff_route > takeoff.csv   # also: formation, drone_survey,
                                                            # sortie, flight
./build/examples/fm_flecs_integration
./build/examples/fm_navigation                            # docs/NAVIGATION.md, self-checking
./build/examples/fm_qt_panel                              # the Qt widgets, when Qt is installed
```

[`examples/resim/`](examples/resim) holds the live demos of the resim plugin, shown at normal
speed in the game: a formation that forms up and splits (two land, one orbits), a runway
circuit with taxiing, a waypoint tour, a four-ship flypast over Anitkabir, converging traffic,
a low-level helicopter flight, landings from high above the field, a UAV station relief and
more. Each scenario gives its first commands and registers logic that runs
every frame for the later ones; the simple ones are scripts of text commands. They need the
game's headers; the `fm_resim_*` tests fly
them against a stand-in of those (`tests/resim/stub`). See
[`docs/DEMOS.md`](docs/DEMOS.md) (Turkish).

## Limitations

See [`docs/ROADMAP.md`](docs/ROADMAP.md). Notably: no sideslip (coordinated
flight, the aircraft crabs into crosswind until touchdown), wind is ignored on the ground,
ISA atmosphere up to 32 km.
