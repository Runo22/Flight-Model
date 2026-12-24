// Orders: what an aircraft should do, one thing after the other. The module works out the rest
// (taxiing, taking off before a flight, cruise altitude, descent, approach).
//
//   fm::ecs::connect<game::Transform>(world, 39.93, 32.80);
//   fm::ecs::add_runway(world, "Akinci", {40.0672, 32.5559, 857.0}, 34.0, 3000.0);
//   fm::ecs::add_runway(world, "Esenboga", {40.1141, 32.9828, 953.0}, 34.0, 3750.0);
//
//   using namespace fm::ecs;
//   order(jet, Takeoff{}, GoTo{{40.30, 32.70, 5000.0}}, Land{"Esenboga"});
//   then(jet, Takeoff{"Esenboga"});     // appended
//   order(jet, GoTo{{39.80, 32.50, 4000.0}}); // instead of everything before
//   order(uav, Loiter{{40.10, 32.60, 3000.0}, 2000.0}, Land{"Akinci"}); // see "Lasting orders"
//   order(uav, Follow{truck});
//   form_up(lead, {wing1, wing2}, FormationShape::Vic);
//
// Lasting orders (Loiter, Hold, Follow, Formation) go on for `seconds`, counted from when the
// aircraft is there. Without a duration they go on until another order comes after them; that one
// starts as soon as the aircraft is there. So Loiter{p}, Wait{600}, Land{} orbits for 10 minutes.
//
// Rules:
//  - Only what is needed is flown: a flight ordered on the ground takes off first, Takeoff in
//    the air and Land on the airfield the aircraft stands on are done at once.
//  - Out of orders, an aircraft in the air waits where it is (fixed-wing: orbit, helicopter:
//    hover, ship: keeps station).
//  - Orders work at any time after load(), also inside systems (deferred mode) and before the
//    entity has its flight AI: they wait for attach*(). They are carried out from the next frame
//    on, in order, while the entity is not paused.
//  - An order that cannot be carried out (unknown runway, crashed aircraft, following in a
//    circle) drops the orders after it, prints why and leaves it in the event log.
//  - Orders and direct commands (agent(e)->go_to() ...) for the same entity do not mix: call
//    cancel_orders() before commanding the agent yourself.
// Positions are geodetic (degrees, meters above sea level), so the world needs an origin.
//
// The orders as data for menus and forms: fm/ecs/catalogue.hpp. From another thread:
// fm/ecs/control.hpp.
#pragma once

#include <concepts>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "fm/ecs/flight_module.hpp"

namespace fm::ecs
{

    // --- Runways ---------------------------------------------------------------------------

    struct NamedRunway
    {
        std::string name;
        GeoPoint threshold {}; // start of the runway; altitude = its elevation
        double heading = 0.0;  // deg, true: the direction of takeoffs and landings
        double length = 0.0;   // m, 0 = unknown
    };

    // Registers a runway under a name (upper / lower case, spaces, dashes and Turkish letters do
    // not matter); an earlier one of that name is replaced. The other direction of the same
    // runway is a runway of its own. Returns false (and prints why) for an unusable one.
    bool add_runway(const flecs::world& world, std::string_view name, const GeoPoint& threshold, double true_heading_deg, double length = 0.0);
    // Orders find runways by the same rules: the name as above, else whole words of it without the
    // runway number: "Izmir", "Adnan Menderes" and "Izmir Adnan Menderes" are all the first runway
    // registered whose name begins or goes on like that, e.g. "Izmir Adnan Menderes 34R".
    std::optional<NamedRunway> find_runway(const flecs::world& world, std::string_view name);
    // All of them, in the order they were registered.
    std::vector<NamedRunway> runways(const flecs::world& world);
    // Registers the real runways, in both directions, of the airports of Ankara (Esenboga, Akinci,
    // Etimesgut, Guvercinlik), Istanbul (the airport itself, Sabiha Gokcen, Ataturk), Izmir (Adnan
    // Menderes, Cigli) and Adana (Cukurova, Sakirpasa, Incirlik) as "Ankara Esenboga 03C",
    // "Istanbul 35R", "Adana Incirlik 05" ... Elevations are the real ones, from 3 m to 965 m: the
    // game has to give the real height of the ground (TerrainHeight). Returns how many it
    // registered.
    int add_turkish_runways(const flecs::world& world);

    // --- Orders ----------------------------------------------------------------------------

    // Off the ground and up to the climb-out height. `runway` empty: the one of the airfield the
    // aircraft stands on (an airport's name: of its runways); away from any registered runway along
    // its heading. The aircraft taxies to the runway straight across the field when needed.
    // Helicopters go straight up.
    struct Takeoff
    {
        std::string runway;
    };

    // Fly to a point. The climb starts at once, the descent as late as possible.
    struct GoTo
    {
        GeoPoint point {};       // altitude NaN = the current one, after a takeoff one that suits the distance
        double speed = kUnknown; // in `speed_ref`; NaN = the vehicle's cruise speed
        SpeedRef speed_ref = SpeedRef::True;
        // AboveTerrain: point.altitude is a height above the ground, kept all the way.
        AltitudeRef altitude_ref = AltitudeRef::Absolute;
    };

    // Land and stop on a runway: from afar at cruise altitude with a late descent. `runway`
    // empty: the nearest one (helicopters: right here). Helicopters land on its start.
    struct Land
    {
        std::string runway;
    };

    // Orbit a point (helicopters and ships without a radius: stop there).
    struct Loiter
    {
        GeoPoint point { kUnknown, kUnknown, kUnknown }; // NaN position = here; NaN altitude as in GoTo
        double radius = 0.0;                             // m, 0 = suits the vehicle
        double seconds = kUnknown;                       // in the orbit; NaN: see "Lasting orders"
        bool clockwise = true;
        double speed = kUnknown; // in `speed_ref`; NaN = cruise speed on the way, then the endurance speed
        SpeedRef speed_ref = SpeedRef::True;
        AltitudeRef altitude_ref = AltitudeRef::Absolute;
    };

    // Fly straight on: heading, altitude and speed, NaN = the current ones (speed: the
    // vehicle's cruise speed).
    struct Hold
    {
        double heading = kUnknown;  // deg, true
        double altitude = kUnknown; // m, in `altitude_ref`
        double speed = kUnknown;    // in `speed_ref`
        double seconds = kUnknown;  // NaN: see "Lasting orders"
        SpeedRef speed_ref = SpeedRef::True;
        AltitudeRef altitude_ref = AltitudeRef::Absolute;
    };

    // Go on with what it is doing (parked, orbiting, following ...) for a while.
    struct Wait
    {
        double seconds = 0.0;
    };

    // Follow something: another aircraft, a ship, or any entity with the game's transform (or a
    // TrackedPose / TrackedGeoPose). Flies behind it; a fixed-wing aircraft orbits over what is
    // too slow for it or on the ground, a helicopter stays above what is on the ground.
    // On the ground: takes off, after its leader when that is an aircraft with flight AI.
    // It ends when the leader is deleted. A leader without a position yet is waited for.
    struct Follow
    {
        flecs::entity leader;
        double distance = 0.0;     // m behind the leader, 0 = suits the vehicles
        double height = kUnknown;  // m above the leader; NaN = level with it, or a safe one (orbits: 1000 m or more)
        double seconds = kUnknown; // NaN: see "Lasting orders"
    };

    enum class FormationShape
    {
        Vic,
        EchelonRight,
        EchelonLeft,
        LineAbreast,
        Trail,
    };

    // Fly in formation with a leader, else as Follow.
    struct Formation
    {
        flecs::entity leader;
        FormationShape shape = FormationShape::Vic;
        int number = 0;            // 1 = first wingman ...; 0 = the first free place
        double spacing = 0.0;      // m between neighbours, 0 = suits the vehicles
        double seconds = kUnknown; // NaN: see "Lasting orders"
    };

    using Order = std::variant<Takeoff, GoTo, Land, Loiter, Hold, Wait, Follow, Formation>;

    // Gives `e` these orders instead of all it had. Returns false (and changes nothing) when the
    // module is not loaded, `e` is not alive or an order has unusable values.
    bool order(flecs::entity e, std::vector<Order> orders);
    // Appends to the orders `e` has.
    bool then(flecs::entity e, std::vector<Order> orders);
    // As order(), or then() with `append`, but returns what is wrong instead of printing it.
    // Empty = the orders were given.
    std::string give_orders(flecs::entity e, std::vector<Order> orders, bool append = false);

    template <typename... O>
        requires(sizeof...(O) > 0 && (std::convertible_to<O, Order> && ...))
    bool order(flecs::entity e, O&&... orders)
    {
        return order(e, std::vector<Order> { Order(std::forward<O>(orders))... });
    }
    template <typename... O>
        requires(sizeof...(O) > 0 && (std::convertible_to<O, Order> && ...))
    bool then(flecs::entity e, O&&... orders)
    {
        return then(e, std::vector<Order> { Order(std::forward<O>(orders))... });
    }

    // Orders all `wingmen` into formation with `leader`, in this order (order() for each of them).
    // Parked ones take off one after the other once the leader is in the air. The leader's own
    // orders stay. Returns false when one of them could not be ordered.
    bool form_up(flecs::entity leader, const std::vector<flecs::entity>& wingmen, FormationShape shape = FormationShape::Vic, double spacing = 0.0);

    // Drops the orders of `e`; it goes on with what it is doing.
    void cancel_orders(flecs::entity e);
    // The orders left, the first one being carried out. Empty = out of orders.
    std::vector<Order> orders(flecs::entity e);

    // --- Event log -------------------------------------------------------------------------

    enum class OrderEventType
    {
        Started,
        Finished,
        Failed,    // the orders after it are dropped too
        Cancelled, // replaced by other orders, cancel_orders(), or the entity was deleted
    };

    constexpr const char* to_string(OrderEventType t)
    {
        switch (t)
        {
        case OrderEventType::Started:
            return "Started";
        case OrderEventType::Finished:
            return "Finished";
        case OrderEventType::Failed:
            return "Failed";
        case OrderEventType::Cancelled:
            return "Cancelled";
        }
        return "?";
    }

    // Every order that starts ends with one of the others. One that is dropped or replaced before
    // its turn came has no events, and giving the current order again is none either.
    struct OrderEvent
    {
        std::uint64_t number = 0; // 1, 2, 3 ...
        double time = 0.0;        // s, the world's time
        flecs::entity_t entity = 0;
        std::string name; // of the entity, "#id" without one
        OrderEventType type = OrderEventType::Started;
        std::string order; // "Land Esenboga", see to_string(const Order&) in fm/ecs/catalogue.hpp
        std::string text;  // Failed, Cancelled: why
    };

    // The events with a higher number than `after`, oldest first. The last 1000 are kept.
    std::vector<OrderEvent> order_events(const flecs::world& world, std::uint64_t after = 0);

    // --- Module internals --------------------------------------------------------------------

    // World singleton: the runways and every entity's orders. Behind a pointer with its own lock,
    // so that orders can be given from any system, without waiting for deferred operations.
    struct OrderBook
    {
        struct Data;
        std::shared_ptr<Data> data;
    };

    namespace detail
    {
        // Called by the module: the component, the singleton and OrderSystem (OnUpdate, single
        // threaded, before the other flight systems).
        void register_orders(flecs::world& world);
        // The elevation of the airfield `at` (local frame) is on or above: that of the closest
        // registered runway nearby, empty when there is none.
        std::optional<double> airfield_elevation(const flecs::world& world, const Vec3& at);
        // As runways() and order_events(), on any thread.
        std::vector<NamedRunway> runways(const OrderBook& book);
        std::vector<OrderEvent> order_events(const OrderBook& book, std::uint64_t after);
        // Calls `visit` with every entity that has orders left. It must not give orders.
        void each_with_orders(const flecs::world& world, const std::function<void(flecs::entity, const std::deque<Order>&)>& visit);
    } // namespace detail

} // namespace fm::ecs
