// Autopilot: takes over an aircraft of the game that the game has stopped moving, and lets go of
// it as soon as the game moves it again.
//
//   fm::ecs::connect<game::Transform>(world, 39.93, 32.80);
//   fm::ecs::enable_autopilot(jet, fm::presets::jet_trainer());
//   fm::ecs::order(jet, GoTo{{40.30, 32.70, 5000.0}}, Land{"Akinci"}); // optional, at any time
//
// Rules:
//  - It watches the game's transform (connect() or bind_geo_transform()). Unchanged for `delay`
//    seconds: the aircraft gets a flight AI at that position, with that yaw and the speed it was
//    last seen moving at (too slow to fly, or never seen moving: its cruise speed).
//  - Then it carries out its orders. Without any, an aircraft in the air waits there (fixed-wing:
//    orbit, helicopter: hover) and a moving ship stops; what stands on the ground (or a ship that
//    lies still) is not touched until it gets an order.
//  - The game writes another position or yaw to the transform: the flight AI is removed and the
//    game's values stay. agent(e) is nullptr then, FlightPose and GeoPose are gone. The orders
//    left are kept: the current one begins again at the next takeover.
//  - A game that writes a transform of its own every frame, even an unchanged one, takes the
//    aircraft back in the frame after each takeover.
//  - Paused (set_paused(), pause()): no time counts, and moves are edits that do not end it.
//  - On the ground is what stands at the height TerrainHeight / HeightAboveGround give (write them
//    for aircraft without a flight AI too) or at the elevation of a registered runway nearby
//    (add_runway). With neither, an aircraft that was not seen flying counts as parked; if it
//    has orders, only when the first one is a Takeoff.
//  - An aircraft that has a flight AI when it is enabled keeps it until the game moves it.
#pragma once

#include <cstdint>

#include "fm/ecs/flight_module.hpp"

namespace fm::ecs
{

    enum class AutopilotState
    {
        Off,
        Standby, // the game flies the aircraft (or it is parked)
        Engaged, // the flight model does
    };

    constexpr const char* to_string(AutopilotState s)
    {
        switch (s)
        {
        case AutopilotState::Off:
            return "Off";
        case AutopilotState::Standby:
            return "Standby";
        case AutopilotState::Engaged:
            return "Engaged";
        }
        return "?";
    }

    // Switches it on for `e`, flying as `params` (see presets::find). On already: the new values
    // count from the next takeover on. Returns false (and prints why) when `e` is not alive, the
    // module has no game transform bound or `delay` (s, > 0) is unusable. In a system it is on
    // when the system ends.
    bool enable_autopilot(flecs::entity e, const VehicleParams& params, double delay = 2.0);
    // Switches it off. An aircraft it took over goes back to the game, where it is; one that had
    // its flight AI before keeps it. Orders are kept, see cancel_orders().
    void disable_autopilot(flecs::entity e);
    AutopilotState autopilot_state(flecs::entity e);

    // --- Module internals --------------------------------------------------------------------

    // On every entity with the autopilot on.
    struct Autopilot
    {
        VehicleParams params;
        double delay = 2.0; // s
        // FlightController::generation of the agent it had last frame, and of the one the
        // autopilot attached itself (0 = none); attaching: that one appears in the next frame.
        std::uint32_t agent = 0;
        std::uint32_t own_agent = 0;
        bool attaching = false;
        // The game's transform while the game flies the aircraft.
        bool watching = false; // `last` is valid
        GeoPose last {};
        bool parked = false;     // stands on the ground there: nothing to do without orders
        double unchanged = 0.0;  // s, counted towards `delay`
        double since_move = 0.0; // s, real time since `last` changed
        Vec3 velocity {};        // m/s over the ground, smoothed
        bool has_velocity = false;
        double fuel = kUnknown; // kg, left at the last takeover
    };

    namespace detail
    {
        // Why enable_autopilot() would refuse, nullptr = it would not.
        const char* autopilot_problem(flecs::entity e, double delay);
        // Called by the module: the component and AutopilotSystem (OnUpdate, single threaded).
        void register_autopilot(flecs::world& world);
    } // namespace detail

} // namespace fm::ecs
