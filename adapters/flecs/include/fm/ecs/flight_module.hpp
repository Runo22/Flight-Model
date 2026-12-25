// Flecs integration of the flight model core. The core is Flecs-independent; this module
// only stores agents in components, feeds them environment/leader data and publishes poses.
//
// Cartesian worlds:
//   world.import<fm::ecs::FlightModule>();
//   fm::ecs::set_frame(world, fm::WorldFrame::unity());
//   fm::ecs::attach_at(e, fm::presets::airliner_jet(), runway_point, heading, 0.0, true);
//   // each frame: write TerrainHeight, world.progress(dt), read FlightPose
//
// Geodetic worlds (latitude/longitude/altitude), with the game's own transform component:
//   fm::ecs::connect<game::Transform>(world, 41.0, 29.0); // module, origin, transform binding
//   fm::ecs::attach_geo(e, fm::presets::airliner_jet(), {lat, lon, ground_alt}, yaw_deg, 0.0, true);
//   fm::ecs::agent(e)->go_to(fm::ecs::to_local(world, {lat2, lon2, 3000.0}));
//   // each frame: write TerrainHeight (meters), world.progress(dt), read game::Transform
#pragma once

// Qt's keywords are macros: `slots` would take FlightTakeoff::slots out of the struct, `emit` a
// function out of Flecs. Without them while this header is read, it can come after Qt's headers.
#pragma push_macro("emit")
#pragma push_macro("signals")
#pragma push_macro("slots")
#undef emit
#undef signals
#undef slots

#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <type_traits>
#include <vector>

// Projects that reach Flecs through their own header: <flecs_includer.h> is used by itself when
// it is on the include path. Another name: define FM_FLECS_HEADER, e.g.
// FM_FLECS_HEADER=<my_flecs.h> (CMake: the FM_FLECS_HEADER cache variable).
#ifdef FM_FLECS_HEADER
#include FM_FLECS_HEADER
#elif __has_include(<flecs_includer.h>)
#include <flecs_includer.h>
#else
#include <flecs.h>
#endif

#include "fm/flight_agent.hpp"
#include "fm/frames.hpp"
#include "fm/geo.hpp"

namespace fm::ecs
{

    // --- Configuration ---------------------------------------------------------------------

    // World singleton: how core ENU meters map to the game's world space. When `geo` is set,
    // the world is geodetic: agents fly in the projection's local frame (z = altitude) and
    // GeoPose / TrackedGeoPose carry latitude/longitude/altitude.
    struct FrameConfig
    {
        WorldFrame frame = WorldFrame::enu();
        std::optional<GeoProjection> geo;
    };

    // World singleton: runtime settings of the module.
    struct FlightSettings
    {
        bool paused = false;    // true: no agent is stepped; the rest of the world keeps running
        double max_step = 0.25; // s, longest simulated time per frame (hitches, debugger stops)
        // Agents see each other as traffic and resolve predicted conflicts (fixed-wing).
        bool collision_avoidance = true;
    };

    // --- Components ------------------------------------------------------------------------

    // Tag: this entity's agent is paused (not stepped, pose not written).
    struct Paused
    {
    };

    // Inputs written by the host (all optional) ------------------------------------------
    // Ground height below the entity, measured along the world up axis (world units).
    struct TerrainHeight
    {
        double value = 0.0;
    };
    // Alternative to TerrainHeight: distance from the entity down to the ground (world units).
    struct HeightAboveGround
    {
        double value = 0.0;
    };
    // Wind velocity in world units per second.
    struct Wind
    {
        Vec3 velocity {};
    };
    // World pose of an entity that has no FlightController but can be followed
    // (ground vehicles, players, scripted objects). Heading NaN = derived from motion.
    struct TrackedPose
    {
        Vec3 position {};
        double heading = std::numeric_limits<double>::quiet_NaN(); // rad, clockwise from North
    };

    // Geodetic counterpart of TrackedPose. Yaw NaN = derived from motion.
    struct TrackedGeoPose
    {
        GeoPoint position {};
        double yaw = std::numeric_limits<double>::quiet_NaN(); // deg, true heading
    };

    // Output, written every frame ----------------------------------------------------------
    // The game may also write FlightPose (position, heading or rotation) or GeoPose (latitude,
    // longitude, altitude or yaw) to move the entity: the agent continues from there, see
    // FlightAgent::relocate. bind_geo_transform() does this for a game transform component.

    // Geodetic pose (only in geodetic worlds, on entities created with attach_geo or that
    // have the component). Angles use the aviation convention.
    struct GeoPose
    {
        double latitude = 0.0;  // deg
        double longitude = 0.0; // deg
        double altitude = 0.0;  // m
        double roll = 0.0;      // deg, right wing down positive
        double pitch = 0.0;     // deg, nose up positive
        double yaw = 0.0;       // deg, true heading, clockwise from North, [0, 360)
    };

    struct FlightPose
    {
        Vec3 position {};                 // world units
        Quat rotation {};                 // asset local axes -> world
        Vec3 velocity {};                 // world units / s
        double heading = 0.0;             // deg, clockwise from North
        double pitch = 0.0;               // deg, nose up positive
        double roll = 0.0;                // deg, right wing down positive
        double airspeed = 0.0;            // m/s, true airspeed
        double calibrated_airspeed = 0.0; // m/s, what the airspeed indicator shows
        double mach = 0.0;
        double ground_speed = 0.0;   // m/s
        double vertical_speed = 0.0; // m/s
        double throttle = 0.0;
        Vec3 g_force { 0.0, 0.0, 1.0 };                         // g felt on board, body axes: x forward, y right, z up
        double angle_of_attack = 0.0;                           // deg
        double sideslip_angle = 0.0;                            // deg, positive = relative wind from the right
        double turn_rate = 0.0;                                 // deg/s, positive = right
        double fuel = std::numeric_limits<double>::quiet_NaN(); // kg left, NaN = not modelled
        // Landing gear: 0 up, 1 down, in between while it travels (fixed gear: 1, ships: 0).
        double gear_position = 1.0;
        // For animation and sound (0 = engines off): % of the rated speed (jets: the fan), and
        // rev/min of the propellers or the main rotor (jets: 0). Degrees to turn in a frame:
        // rotor_rpm * 6 * dt.
        double engine_rpm = 0.0;
        double rotor_rpm = 0.0;
        // Everything else (accelerations, rates, EAS, dynamic pressure ...): agent(e)->state().
        FlightMode mode = FlightMode::Cruise;
        FlightPhase phase = FlightPhase::Airborne;
        bool on_ground = false;
    };

    // The flight AI of an entity. Create it with attach() / attach_at().
    struct FlightController
    {
        std::optional<FlightAgent> agent;
        // Pose as last written to FlightPose / GeoPose. FlightSystem compares those components
        // with it before each step: a difference means the game moved the entity.
        struct Written
        {
            Vec3 position {};
            Quat rotation {};
            double heading = 0.0;
            GeoPose geo {};
            bool geo_valid = false;
        } written;
        // Different for every attached agent: attach*() on an entity that has one replaces it.
        std::uint32_t generation = 0;
    };

    // Formation / follow relation, managed by follow() and stop_following().
    struct FollowLeader
    {
        flecs::entity leader;
        FormationSlot slot {};
        // Velocity estimate for leaders that only have a TrackedPose.
        Vec3 last_position {};
        Vec3 velocity {};
        bool has_last_position = false;
    };

    // Bookkeeping of bind_geo_transform(): the values last written to the game's transform.
    struct TransformLink
    {
        GeoPose written {};
        bool moved = false; // by the game, since the last frame
    };

    // World singleton, set by bind_geo_transform(): reads the game's transform of any entity,
    // also of those without flight AI (empty when the entity has none), and writes it.
    struct TransformBinding
    {
        std::function<std::optional<GeoPose>(flecs::entity)> read;
        // Gives an entity the transform when it has none yet, and writes to it.
        std::function<void(flecs::entity, const GeoPose&)> write;
        flecs::entity_t component = 0; // the transform
    };

    // Flight (formation) takeoff and landing in sequence, see takeoff_flight() / land_flight().
    struct FlightTakeoff
    {
        double interval = 10.0;     // s between the brake releases of successive rows
        bool pairs = false;         // element takeoff: two aircraft side by side per row
        double side_offset = 8.0;   // m left / right of the centerline, alternating (0 = on it)
        double row_spacing = 150.0; // m between the line-up rows along the runway
        // Rejoin slots of the wingmen (index 0 = first wingman); missing = echelon right, 50 m.
        std::vector<FormationSlot> slots;
        // Taxi paths of the wingmen (index 0 = first wingman). Missing or empty: the leader's
        // path, entered once the aircraft ahead has moved on along it.
        std::vector<std::vector<Vec3>> taxi;
    };

    struct FlightLanding
    {
        double interval = 12.0; // s between touchdowns
        // Break direction; empty = away from the wingmen (left when they fly on the right).
        std::optional<bool> left_pattern;
        double break_distance = 300.0; // m past the runway start where the leader breaks
        double side_offset = 8.0;      // m left / right of the centerline, alternating
        double stop_spacing = 150.0;   // m between the stop positions (the leader stops furthest)
        double echelon_spacing = 80.0; // m, wingmen re-form in echelon for the break
    };

    // Bookkeeping of a flight sequence, on the leader entity. Removed when the sequence ends.
    struct FlightSequence
    {
        struct Member
        {
            flecs::entity entity;
            TakeoffPlan plan {}; // takeoff
            Runway runway {};    // landing (shifted to its side of the runway)
            LandingOptions landing {};
            FormationSlot slot {}; // rejoin slot after takeoff / echelon slot before the break
            // Landing: wingmen on the break side first drop back behind the echelon here, then
            // move to their slot at its outer end, so nobody crosses another's path.
            FormationSlot transit {};
            bool in_transit = false;
            int row = 0;               // takeoff: line-up row, released row * interval after row 0
            bool shared_taxi = false;  // takeoff: taxis along the leader's path
            bool passed_entry = false; // takeoff: reached the first point of the shared path
            bool started = false;      // takeoff command / landing command given
            bool released = false;
            bool done = false; // rejoined / landed, or dropped (deleted, no agent)
        };
        bool landing = false;
        std::vector<Member> members; // [0] = leader; landing: in landing order
        FlightTakeoff takeoff {};
        FlightLanding land {};
        double clock = 0.0;         // s since the sequence started
        double release_time = -1.0; // clock when the first row was released
        // Landing: pattern shared by the flight.
        Runway runway {};
        bool left_pattern = true;
        double initial_speed = 0.0; // m/s
        double break_spacing = 0.0; // m between successive break points
        double natural_stop = 0.0;  // m, longest landing roll of the flight
        bool ordered = false;       // landing order fixed once the leader is on the initial
    };

    // --- Module ----------------------------------------------------------------------------

    // Systems (phase OnUpdate, in this order):
    //   ControlSystem: commands from other threads, see fm/ecs/control.hpp (single threaded).
    //   AutopilotSystem: takes over and gives back aircraft of the game, see fm/ecs/autopilot.hpp
    //   (single threaded).
    //   OrderSystem: carries out the orders of fm/ecs/orders.hpp (single threaded).
    //   FlightSequenceSystem: flight takeoffs and landings in sequence (single threaded).
    //   FollowSystem: feeds followers with their leader's state (single threaded).
    //   TrafficSystem: nearby agents as traffic for collision avoidance (single threaded).
    //   FlightSystem: steps every agent and writes FlightPose (multi-thread safe).
    // PostUpdate: StatusSystem, the list of aircraft of fm/ecs/control.hpp (single threaded).
    struct FlightModule
    {
        explicit FlightModule(flecs::world& world);
    };

    // --- Loading and unloading (plugin DLLs) -------------------------------------------------
    //
    // The module must use the same Flecs runtime as the binary that created the world. A plugin
    // DLL that links its own static copy of Flecs while the host uses flecs.dll has a second,
    // uninitialized runtime: the first allocation (ecs_os_strdup) crashes and component ids get
    // mixed up. Link the plugin against the host's Flecs (see README, "Plugin DLLs").

    // Imports FlightModule and returns the module entity. Checking that the plugin runs on the
    // host's Flecs runtime (and the same version) is up to the caller. Pair it with unload().
    flecs::entity load(flecs::world& world);
    // Removes everything the module added so the binary can be unloaded: systems, components
    // (removed from all entities, destructors run in this binary), the frame singleton and
    // systems created in the module scope. Entities stay alive. load() works again afterwards.
    void unload(flecs::world& world);
    // Whether what is changed through `world` appears only later: inside a system, where Flecs
    // queues it (or, on the real world, refuses it). Creating entities and using them at once does
    // not work there.
    bool changes_wait(const flecs::world& world);
    // The module entity (empty if not loaded). Create bridge systems in its scope so unload()
    // removes them too, e.g. with world.set_scope(fm::ecs::module_entity(world)).
    flecs::entity module_entity(const flecs::world& world);

    // --- Helpers ---------------------------------------------------------------------------
    // attach*() are safe to call from systems with an entity of the system's iterator: since
    // Flecs 4.2 only handles bound to the stage queue their changes, a kept handle on the real
    // world applies them at once (rebind with e.stage(it); e.mut(it) in 4.1). Their optional
    // `setup` callback gets the new agent before it is stored, so commands can be issued right
    // away even when the component is not visible yet. agent() and follow() need the FlightController to exist.
    // Invalid coordinates (NaN, latitude beyond 90) attach nothing and print a message.

    using AgentSetup = std::function<void(FlightAgent&)>;

    // Pausing. A paused agent keeps its full state and continues where it stopped; the time
    // spent paused is not simulated. Paused leaders report zero velocity to their followers.
    void set_paused(flecs::world& world, bool paused); // all agents
    bool is_paused(const flecs::world& world);
    void pause(flecs::entity e); // one agent
    void resume(flecs::entity e);
    bool is_paused(flecs::entity e);
    // Longest time advanced per frame; longer frames (hitches) run slower instead of jumping.
    void set_max_step(flecs::world& world, double seconds);
    // Collision avoidance between all agents (on by default). Formation partners never avoid
    // each other.
    void set_collision_avoidance(flecs::world& world, bool enabled);

    void set_frame(flecs::world& world, const WorldFrame& frame);
    const WorldFrame& frame(const flecs::world& world);

    // Gives `e` a flight AI. `ic` is in core ENU meters.
    void attach(flecs::entity e, const VehicleParams& params, const InitialConditions& ic, const AgentSetup& setup = {});
    // Same, with a world-space position. `heading` is ENU (radians clockwise from North, see
    // heading_from_world_forward). When on_ground, `world_position` is the ground point.
    void attach_at(flecs::entity e, const VehicleParams& params, const Vec3& world_position, double heading, double speed, bool on_ground, const AgentSetup& setup = {});
    // ENU heading of a world-space forward vector.
    double heading_from_world_forward(const flecs::world& world, const Vec3& world_forward);

    // --- Geodetic worlds -------------------------------------------------------------------

    // Makes the world geodetic with the projection origin at (latitude, longitude) in degrees.
    // Choose a point near the middle of the play area (accuracy: 0.1% scale at 300 km).
    void set_geo_origin(flecs::world& world, double latitude, double longitude);
    // The projection, or nullptr for Cartesian worlds.
    const GeoProjection* geo(const flecs::world& world);
    // Geodetic point -> local frame used by commands (go_to, routes, loiter centers).
    // If no origin is set yet, `p` becomes the origin.
    Vec3 to_local(flecs::world& world, const GeoPoint& p);
    // True heading/course in degrees at `near` -> local heading in radians (hold(), runways).
    double local_heading(flecs::world& world, double true_heading_deg, const GeoPoint& near);
    // Gives `e` a flight AI at a geodetic position and adds GeoPose. `yaw` is the true heading
    // in degrees. When on_ground, `at.altitude` is the ground altitude.
    void attach_geo(flecs::entity e, const VehicleParams& params, const GeoPoint& at, double yaw, double speed, bool on_ground, const AgentSetup& setup = {});

    // The agent of `e`, or nullptr. The pointer is valid until components are added to or
    // removed from `e`; issue commands right away instead of storing it.
    FlightAgent* agent(flecs::entity e);

    // Make `follower` keep `slot` relative to `leader` (an entity with a FlightController, a
    // TrackedPose / TrackedGeoPose or the transform bound with bind_geo_transform()). Returns false when the follower has no agent, is on the ground or is the
    // leader itself. When the leader is deleted, the follower flies on alone (cruise).
    bool follow(flecs::entity follower, flecs::entity leader, const FormationSlot& slot);
    // Ends formation flight; the follower continues straight ahead.
    void stop_following(flecs::entity follower);

    // Lands helicopter / drone `e` on `spot` of `carrier`'s deck (a ship with a FlightController,
    // e.g. fm::presets::carrier_ship() and its params().deck_spots, or any entity with a
    // TrackedPose / TrackedGeoPose) and keeps it on the deck until takeoff(). Returns false when
    // `e` has no agent, cannot land on a deck or is on the ground.
    bool land_on(flecs::entity e, flecs::entity carrier, const DeckSpot& spot);

    // --- Flights: takeoff and landing in sequence --------------------------------------------
    // A flight is a leader and its wingmen (fixed-wing aircraft).

    // Takeoff of a flight on the ground. The aircraft taxi (the leader along plan.taxi, the
    // wingmen along their own paths or behind each other along the leader's), line up staggered
    // on alternating sides of plan.runway (the leader furthest down) and wait. Once all are
    // lined up, the rows release their brakes `interval` seconds apart (pairs roll side by side
    // with `pairs`). Every wingman joins the leader's formation when its takeoff ends; the
    // leader flies plan.then. Returns false (and commands nothing) without a runway or when an
    // aircraft has no fixed-wing agent on the ground.
    bool takeoff_flight(flecs::entity leader, const std::vector<flecs::entity>& wingmen, const TakeoffPlan& plan, const FlightTakeoff& options = {});

    // Overhead recovery of a flight in the air. The wingmen re-form in echelon on the side away
    // from the break, the leader flies to the initial point and along the runway, and breaks
    // over it; the wingmen break after it so that they touch down `interval` seconds apart, on
    // alternating sides of the runway, and stop one behind the other. Wingmen still not in
    // their echelon slot ~15 s before the leader's break (or not in its formation at all) land
    // last: each flies the pattern on its own once the aircraft before it has broken.
    // Returns false (and commands nothing) when an aircraft has no fixed-wing agent in the air.
    bool land_flight(flecs::entity leader, const std::vector<flecs::entity>& wingmen, const Runway& runway, const FlightLanding& options = {});

    // True while a takeoff_flight() / land_flight() of this leader is in progress.
    bool flight_sequence_active(flecs::entity leader);

    // --- Game transform binding -------------------------------------------------------------

    namespace detail
    {
        // True when `pose` is more than 1 cm away from `reference` or turned by more than 0.01 deg.
        // Smaller differences are rounding in the game's code; NaN never counts as a move.
        inline bool geo_moved(const GeoPose& pose, const GeoPose& reference)
        {
            constexpr double kDegrees = 1e-7; // ~1 cm on the ground
            constexpr double kMeters = 0.01;
            constexpr double kYawDegrees = 0.01;
            const double cos_lat = std::cos(deg2rad(reference.latitude));
            return std::abs(pose.latitude - reference.latitude) > kDegrees || std::abs(std::remainder(pose.longitude - reference.longitude, 360.0)) * cos_lat > kDegrees || std::abs(pose.altitude - reference.altitude) > kMeters || std::abs(std::remainder(pose.yaw - reference.yaw, 360.0)) > kYawDegrees;
        }

        // The game's transform -> GeoPose, when the game changed it.
        void transform_in(const GeoPose& game, GeoPose& pose, TransformLink& link);
        // GeoPose -> the game's transform: false when the game changed it during this frame (it
        // is left for transform_in), else `pose` is to be written and is remembered as written.
        bool transform_out(flecs::entity e, const GeoPose& game, const GeoPose& pose, TransformLink* link);
        // Deletes the systems of an earlier bind_geo_transform().
        void remove_transform_binding(flecs::world& world);
        // Where `track.leader` is and how it moves (local frame), from its agent, tracked pose or
        // bound transform; empty when it has none. `track` keeps the velocity estimate.
        std::optional<LeaderState> leader_state(const flecs::world& world, FollowLeader& track, double dt);
        // The part of connect() before the binding; `loaded` tells whether it loaded the module.
        flecs::entity connect_world(flecs::world& world, double latitude, double longitude, bool& loaded);
    } // namespace detail

    // A game transform component with a geodetic position and attitude: latitude, longitude,
    // roll, pitch and yaw in degrees (yaw = true heading), alt in meters.
    template <typename T>
    concept GeoTransform = requires(T t) {
        t.latitude_deg = 0.0;
        t.longitude_deg = 0.0;
        t.alt_m = 0.0;
        t.roll_deg = 0.0;
        t.pitch_deg = 0.0;
        t.yaw_deg = 0.0;
    };

    // A component that starts with six doubles in the order latitude, longitude, altitude, roll,
    // pitch, yaw (units as above), whatever the members are called. More members may follow;
    // they are never touched.
    template <typename T>
    concept GeoTransformLayout = std::is_aggregate_v<T> && std::is_standard_layout_v<T> && requires(double v) { T { v, v, v, v, v, v }; };

    // Binds the game's transform component T to the flight AI, both ways:
    //   PreUpdate:  when the game changed T (teleport, respawn, editor move), its position and
    //               yaw go to GeoPose and the agent continues from there (FlightAgent::relocate).
    //               Roll and pitch always come from the model.
    //   PostUpdate: GeoPose -> T. Skipped when the game changed T during this frame: the change
    //               is taken over at the next PreUpdate instead of being overwritten.
    // Only entities with a FlightController and a GeoPose are touched. Call it once after
    // load(); the systems live in the module scope, so unload() removes them. A world has one
    // binding: a second call replaces it.
    template <GeoTransform T>
    void bind_geo_transform(flecs::world& world)
    {
        const auto pose_of = [](const T& t) {
            return GeoPose { t.latitude_deg, t.longitude_deg, t.alt_m, t.roll_deg, t.pitch_deg, t.yaw_deg };
        };
        detail::remove_transform_binding(world);
        const flecs::entity previous_scope = world.set_scope(module_entity(world));
        world.system<const T, GeoPose, TransformLink>("GeoTransformIn")
            .kind(flecs::PreUpdate)
            .template with<FlightController>()
            .each([pose_of](const T& t, GeoPose& pose, TransformLink& link) { detail::transform_in(pose_of(t), pose, link); });
        world.system<const GeoPose, T, TransformLink*>("GeoTransformOut")
            .kind(flecs::PostUpdate)
            .template with<FlightController>()
            .each([pose_of](flecs::entity e, const GeoPose& pose, T& t, TransformLink* link) {
                if (!detail::transform_out(e, pose_of(t), pose, link))
                {
                    return;
                }
                t.latitude_deg = pose.latitude;
                t.longitude_deg = pose.longitude;
                t.alt_m = pose.altitude;
                t.roll_deg = pose.roll;
                t.pitch_deg = pose.pitch;
                t.yaw_deg = pose.yaw;
            });
        world.set_scope(previous_scope);
        world.set<TransformBinding>({ [pose_of](flecs::entity e) {
                                         const T* t = e.try_get<T>();
                                         return t ? std::optional<GeoPose>(pose_of(*t)) : std::nullopt;
                                     },
                                      [](flecs::entity e, const GeoPose& pose) {
                                          const T* had = e.try_get<T>();
                                          T t = had ? *had : T {};
                                          t.latitude_deg = pose.latitude;
                                          t.longitude_deg = pose.longitude;
                                          t.alt_m = pose.altitude;
                                          t.roll_deg = pose.roll;
                                          t.pitch_deg = pose.pitch;
                                          t.yaw_deg = pose.yaw;
                                          e.set<T>(t);
                                      },
                                      world.component<T>().id() });
    }

    // Same for a component given by its entity, e.g. world.lookup("game::Transform"), when the
    // C++ type is not known here. It must have the layout of GeoTransformLayout; only its size
    // can be checked. Returns false (and binds nothing) when it is no such component.
    bool bind_geo_transform(flecs::world& world, flecs::entity transform);

    // --- Connecting to a game's world -------------------------------------------------------

    // Everything a geodetic game needs, in one call: loads the module, sets the geodetic origin
    // (latitude, longitude in degrees, near the middle of the play area; an origin the world
    // already has is kept) and binds the game's transform component T, whose members are either
    // called as in GeoTransform or laid out as in GeoTransformLayout.
    //   fm::ecs::connect<game::Transform>(world, 39.93, 32.80);
    // Calling it again is harmless. Returns the module entity, or an empty entity (and leaves
    // the world as it was) when this binary has its own copy of Flecs instead of the host's, or
    // the origin is invalid. Pair it with unload() in a plugin.
    template <typename T>
        requires GeoTransform<T> || GeoTransformLayout<T>
    flecs::entity connect(flecs::world& world, double latitude, double longitude)
    {
        bool loaded = false;
        const flecs::entity module = detail::connect_world(world, latitude, longitude, loaded);
        if (module)
        {
            if constexpr (GeoTransform<T>)
            {
                bind_geo_transform<T>(world);
            }
            else
            {
                bind_geo_transform(world, world.component<T>());
            }
        }
        return module;
    }
    // Same with the transform component given by its entity, see bind_geo_transform().
    flecs::entity connect(flecs::world& world, double latitude, double longitude, flecs::entity transform);

} // namespace fm::ecs

#pragma pop_macro("slots")
#pragma pop_macro("signals")
#pragma pop_macro("emit")
