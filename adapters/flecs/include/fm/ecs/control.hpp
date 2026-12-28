// Control: everything a user interface needs, from its own thread. A list of the aircraft and what
// they are doing, sending orders with an answer, the event log.
//
//   fm::ecs::Control ui = fm::ecs::control(world);      // on the world's thread, after connect()
//
//   // any thread, e.g. in a timer of the interface:
//   const auto status = ui.status();                    // a copy, new after every frame
//   for (const AircraftStatus& a : status->aircraft) { ... a.name, a.type, a.orders ... }
//   for (const OrderEvent& e : ui.events(last_seen)) { ... last_seen = e.number; }
//
//   std::future<CommandResult> answer = ui.order(id, { { "Takeoff", {} }, { "Land", { { "runway", "Izmir" } } } });
//   if (answer.wait_for(0s) == std::future_status::ready) { show(answer.get().text); }
//
// Rules:
//  - Commands are carried out on the world's thread in its next frame, before the flight model's
//    other systems and in the order they were sent. While the game does not call progress() they
//    wait.
//  - So do not wait for an answer (get(), wait()) on the world's thread: look whether it is
//    ready. An answer nobody asks for may be dropped.
//  - Entities are given by their id (AircraftStatus::id, or flecs::entity::id()).
//  - What menus and forms offer: order_catalogue() and vehicle_types() in fm/ecs/catalogue.hpp,
//    runways() here.
//  - After unload(), or when the world is gone, the status is empty, connected() is false and
//    commands are answered with an error; the ones not carried out yet too. control() gives a new
//    one after the next load(). In a plugin: drop every Control and answer before the DLL goes.
//  - Taking the status costs time only while there is a Control.
#pragma once

#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "fm/ecs/autopilot.hpp"
#include "fm/ecs/catalogue.hpp"
#include "fm/ecs/orders.hpp"

namespace fm::ecs
{

    // --- Status ----------------------------------------------------------------------------

    struct AircraftStatus
    {
        flecs::entity_t id = 0;
        std::string name;     // "#id" when the entity has none
        std::string callsign; // see set_callsign(); empty = none
        std::string type;     // "jet_trainer" (VehicleParams name); empty: no flight AI and no autopilot
        VehicleKind kind = VehicleKind::FixedWing;
        AutopilotState autopilot = AutopilotState::Off;
        // Whether it has a flight AI now. If not, the game moves it and mode and phase mean nothing.
        bool flight_ai = false;
        bool paused = false; // pause(e); all of them: ControlStatus::paused
        FlightMode mode = FlightMode::Cruise;
        FlightPhase phase = FlightPhase::Parked;
        bool on_ground = false;
        // The orders left as to_string() writes them, the first one being carried out.
        std::vector<std::string> orders;

        // NaN = not known.
        GeoPoint position { kUnknown, kUnknown, kUnknown }; // deg, m above sea level
        double height = kUnknown;                           // m above the ground
        double heading = kUnknown;                          // deg, true
        double airspeed = kUnknown;                         // m/s, true airspeed
        double ground_speed = kUnknown;                     // m/s
        double vertical_speed = kUnknown;                   // m/s
        double fuel = kUnknown;                             // kg left
    };

    struct ControlStatus
    {
        double time = 0.0;   // s, the world's time
        bool paused = false; // set_paused()
        // Every entity with a flight AI, the autopilot or orders, by id.
        std::vector<AircraftStatus> aircraft;

        const AircraftStatus* find(flecs::entity_t id) const;
    };

    // --- Commands --------------------------------------------------------------------------

    struct CommandResult
    {
        bool ok = false;
        std::string text; // "OK ...", or what is wrong
    };

    // Carries out forms as order(), or then() with `append`. Nothing is ordered when one of them is
    // unusable. On the world's thread or in a system; from another one: Control::order().
    CommandResult order_forms(flecs::entity e, const std::vector<OrderForm>& forms, bool append = false);
    // As form_up(), with an answer.
    CommandResult order_formation(flecs::entity leader, const std::vector<flecs::entity>& wingmen, FormationShape shape = FormationShape::Vic, double spacing = 0.0);

    // A handle to a world, cheap to copy. All members can be called on any thread.
    class Control
    {
    public:
        struct Data;

        Control() = default; // not connected
        explicit Control(std::shared_ptr<Data> data);

        bool connected() const;

        // The state after the last frame; never nullptr, never changes.
        std::shared_ptr<const ControlStatus> status() const;
        // As order_events() and runways().
        std::vector<OrderEvent> events(std::uint64_t after = 0) const;
        std::vector<NamedRunway> runways() const;

        // Instead of the orders it has, or appended to them.
        std::future<CommandResult> order(flecs::entity_t e, std::vector<OrderForm> orders) const;
        std::future<CommandResult> then(flecs::entity_t e, std::vector<OrderForm> orders) const;
        std::future<CommandResult> cancel_orders(flecs::entity_t e) const;
        std::future<CommandResult> form_up(flecs::entity_t leader, std::vector<flecs::entity_t> wingmen, FormationShape shape = FormationShape::Vic, double spacing = 0.0) const;
        // `type`: as in presets::find(), see vehicle_types().
        std::future<CommandResult> enable_autopilot(flecs::entity_t e, std::string type, double delay = 2.0) const;
        std::future<CommandResult> disable_autopilot(flecs::entity_t e) const;
        std::future<CommandResult> pause(flecs::entity_t e, bool paused) const;
        std::future<CommandResult> pause_all(bool paused) const;
        // A text command or script, see fm/ecs/commands.hpp.
        std::future<CommandResult> command(std::string text) const;
        // The name of any entity as text, empty when there is no such entity; ok: whether it can fly
        // or drive.
        std::future<CommandResult> identify(flecs::entity_t e) const;
        // Anything else: `command` runs on the world's thread, not in deferred mode (what it changes
        // is there at once). It must not throw or unload the module. Given in another DLL than the
        // flight module's, that one has to stay until it is answered.
        std::future<CommandResult> run(std::function<CommandResult(flecs::world&)> command) const;

    private:
        std::shared_ptr<Data> data_;
    };

    // The control of `world`; not connected() when the module is not loaded. On the world's thread.
    Control control(const flecs::world& world);

    // --- Module internals --------------------------------------------------------------------

    // World singleton: what the Controls of the world share. Disconnects them when it goes.
    struct ControlHub
    {
        struct Owner;
        std::shared_ptr<Owner> owner;
    };

    namespace detail
    {
        // Called by the module: the singleton, ControlSystem (OnUpdate, single threaded, before the
        // other flight systems) and StatusSystem (PostUpdate, single threaded).
        void register_control(flecs::world& world);
        // The state right now.
        std::shared_ptr<const ControlStatus> take_status(const flecs::world& world);
    } // namespace detail

} // namespace fm::ecs
