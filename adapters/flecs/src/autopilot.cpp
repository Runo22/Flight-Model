#include "fm/ecs/autopilot.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "fm/atmosphere.hpp"
#include "fm/ecs/orders.hpp"
#include "fm/relocation.hpp"
#include "stage.hpp"

namespace fm::ecs
{

    namespace
    {
        constexpr double kVelocityTau = 0.3;      // s, smoothing of the game's motion
        constexpr double kMaxSpeed = 1500.0;      // m/s, faster position changes are jumps
        constexpr double kGroundBand = 15.0;      // m above the ground, too slow to fly: standing on it
        constexpr double kShipUnderway = 1.0;     // m/s
        constexpr double kHelicopterFlies = 10.0; // m/s, faster than one taxies

        bool usable(const GeoPose& p)
        {
            return std::abs(p.latitude) <= 90.0 && std::isfinite(p.longitude) && std::isfinite(p.altitude) && std::isfinite(p.yaw);
        }

        // One entity in one frame.
        struct Watch
        {
            flecs::entity e;
            Autopilot& ap;
            const GeoProjection& projection;
            GeoPose now; // the game's transform

            Vec3 local(const GeoPose& p) const
            {
                return projection.to_local({ p.latitude, p.longitude, p.altitude });
            }

            void start(const Vec3& velocity, bool has_velocity)
            {
                ap.watching = true;
                ap.last = now;
                ap.parked = false;
                ap.unchanged = 0.0;
                ap.since_move = 0.0;
                ap.velocity = velocity;
                ap.has_velocity = has_velocity;
            }

            void give_back(const FlightAgent& agent)
            {
                const FlightState& s = agent.state();
                ap.fuel = s.fuel;
                ap.agent = 0;
                start(s.velocity, true);
                remove_flight_ai(e);
            }

            static void remove_flight_ai(flecs::entity e)
            {
                e.remove<FlightController>();
                e.remove<FlightPose>();
                e.remove<GeoPose>();
                e.remove<TransformLink>();
                e.remove<FollowLeader>();
                e.remove<FlightSequence>();
            }

            // Whether the transform did not change for long enough.
            bool stopped(double dt, double counted)
            {
                ap.since_move += dt;
                if (!detail::geo_moved(now, ap.last))
                {
                    ap.unchanged += counted;
                    return ap.unchanged >= ap.delay;
                }
                // Over the time since the last change: the game may move it only every few frames.
                // Not after a longer stop, when most of that time it stood still.
                const Vec3 raw = (local(now) - local(ap.last)) / std::max(ap.since_move, 1e-6);
                if (ap.since_move < ap.delay && raw.length() <= kMaxSpeed)
                {
                    const double k = ap.has_velocity ? 1.0 - std::exp(-ap.since_move / kVelocityTau) : 1.0;
                    ap.velocity += (raw - ap.velocity) * k;
                    ap.has_velocity = true;
                }
                else if (ap.since_move >= ap.delay)
                {
                    ap.velocity = {};
                    ap.has_velocity = false;
                }
                ap.last = now;
                ap.parked = false;
                ap.since_move = 0.0;
                ap.unchanged = 0.0;
                return false;
            }

            // Ground elevation below the aircraft from the host's inputs, NaN when it gives none.
            double terrain() const
            {
                const flecs::world world = e.world();
                const WorldFrame& f = frame(world);
                if (const TerrainHeight* t = e.try_get<TerrainHeight>())
                {
                    return f.height_to_enu(t->value);
                }
                const HeightAboveGround* h = e.try_get<HeightAboveGround>();
                return h ? now.altitude - h->value / f.units_per_meter : kUnknown;
            }

            void take_over(double speed, bool on_ground, double ground)
            {
                const auto prepare = [&](FlightAgent& agent) {
                    if (std::isfinite(ap.fuel))
                    {
                        agent.set_fuel(ap.fuel);
                    }
                    if (!on_ground)
                    {
                        agent.hover(); // until there are orders
                    }
                };
                attach_geo(e, ap.params, { now.latitude, now.longitude, on_ground ? ground : now.altitude }, now.yaw, speed, on_ground, prepare);
                e.set<TransformLink>({ now });
                ap.attaching = true;
                ap.watching = false;
            }

            // It stands still: takes over, unless it is parked and has nothing to do.
            void consider()
            {
                const std::vector<Order> todo = orders(e);
                if (ap.parked && todo.empty())
                {
                    return;
                }
                const Vec3 at = local(now);
                const Wind* wind = e.try_get<Wind>();
                const Vec3 air = ap.velocity - (wind && ap.has_velocity ? frame(e.world()).vector_to_enu(wind->velocity) : Vec3 {});
                const Vec2 ahead = heading_vector(projection.grid_heading(deg2rad(now.yaw), at));
                const double seen = std::max(0.0, dot(air.xy(), ahead)); // m/s, true airspeed

                if (std::holds_alternative<ShipParams>(ap.params))
                {
                    if (!todo.empty() || seen > kShipUnderway)
                    {
                        take_over(seen, false, 0.0);
                    }
                    return;
                }

                const FixedWingParams* plane = std::get_if<FixedWingParams>(&ap.params);
                const double gear = plane ? plane->gear_height : std::get<RotorcraftParams>(ap.params).gear_height;
                const double wheels = now.altitude - gear;
                // Two opinions on the ground, NaN = none. The runway's counts beside the host's
                // input, which may not be written for aircraft without a flight AI (still 0).
                const double measured = terrain();
                if (todo.empty() && wheels - measured < kRelocateLiftOffHeight)
                {
                    return; // parked
                }
                const double field = detail::airfield_elevation(e.world(), at).value_or(kUnknown);

                double speed = seen;
                bool flew = seen > kHelicopterFlies;
                if (plane)
                {
                    const AtmosphereSample atm = isa(at.z);
                    const double stall = FixedWingAgent(*plane, { at }).stall_speed(atm.density, false);
                    flew = seen > stall;
                    const double fastest = std::min(plane->max_speed / std::sqrt(atm.sigma), plane->mach_max * atm.speed_of_sound);
                    speed = seen < 1.2 * stall ? 0.0 : std::min(seen, fastest); // 0 = its cruise speed
                }
                const double band = flew ? kRelocateLiftOffHeight : kGroundBand;
                bool on_ground = wheels - measured < (plane ? band : kRelocateLiftOffHeight) || wheels - field < band;
                if (!flew && std::isnan(measured) && std::isnan(field))
                {
                    // Parked somewhere, most likely.
                    on_ground = todo.empty() || std::holds_alternative<Takeoff>(todo.front());
                }
                if (on_ground && todo.empty())
                {
                    ap.parked = true;
                    return;
                }
                if (!on_ground)
                {
                    take_over(speed, false, 0.0);
                    return;
                }
                // The transform is where the wheels are, or gear height above that.
                const auto level = [&](double ground) { return wheels - ground > -gear - 0.5 && wheels - ground < 0.5; };
                const double ground = std::abs(wheels - measured) < kGroundBand ? measured : level(field) ? field
                                                                                                          : now.altitude;
                take_over(0.0, true, ground);
            }

            void step(double dt, double counted, bool paused)
            {
                const FlightController* fc = e.try_get<FlightController>();
                if (fc && fc->agent)
                {
                    if (fc->generation != ap.agent)
                    {
                        // A new one, placed by whoever attached it: that was no move of the game.
                        ap.agent = fc->generation;
                        ap.own_agent = ap.attaching ? fc->generation : 0;
                        ap.attaching = false;
                        return;
                    }
                    const TransformLink* link = e.try_get<TransformLink>();
                    if (!paused && link && link->moved)
                    {
                        give_back(*fc->agent);
                    }
                    return;
                }
                ap.agent = 0;
                ap.attaching = false;
                if (!ap.watching)
                {
                    start({}, false);
                }
                else if (paused)
                {
                    if (detail::geo_moved(now, ap.last))
                    {
                        start(ap.velocity, ap.has_velocity);
                    }
                }
                else if (stopped(dt, counted))
                {
                    consider();
                }
            }
        };

        const Autopilot* autopilot_of(flecs::entity e)
        {
            // Asks for the module first: using the component of a module that is not loaded would
            // register it outside of the module.
            return e && e.is_alive() && module_entity(e.world()) ? e.try_get<Autopilot>() : nullptr;
        }
    } // namespace

    bool enable_autopilot(flecs::entity e, const VehicleParams& params, double delay)
    {
        if (const char* why = detail::autopilot_problem(e, delay))
        {
            std::fprintf(stderr, "fm::ecs::enable_autopilot: not enabled, %s\n", why);
            return false;
        }
        const Autopilot* had = autopilot_of(e);
        Autopilot ap = had ? *had : Autopilot {};
        ap.params = params;
        ap.delay = delay;
        e.set<Autopilot>(std::move(ap));
        return true;
    }

    void disable_autopilot(flecs::entity e)
    {
        const Autopilot* ap = autopilot_of(e);
        if (!ap)
        {
            return;
        }
        const FlightController* fc = e.try_get<FlightController>();
        if (ap->attaching || (fc && fc->generation == ap->own_agent))
        {
            Watch::remove_flight_ai(e);
        }
        e.remove<Autopilot>();
    }

    AutopilotState autopilot_state(flecs::entity e)
    {
        if (!autopilot_of(e))
        {
            return AutopilotState::Off;
        }
        const FlightController* fc = e.try_get<FlightController>();
        return fc && fc->agent ? AutopilotState::Engaged : AutopilotState::Standby;
    }

    namespace detail
    {
        const char* autopilot_problem(flecs::entity e, double delay)
        {
            if (!e || !e.is_alive())
            {
                return "the entity does not exist";
            }
            if (!module_entity(e.world()) || !geo(e.world()) || !e.world().try_get<TransformBinding>())
            {
                return "no game transform is bound, call connect() first";
            }
            return delay > 0.0 && std::isfinite(delay) ? nullptr : "the delay must be positive";
        }

        void register_autopilot(flecs::world& world)
        {
            world.component<Autopilot>();
            // Adds and removes the flight AI (declared, so that the systems after it see that).
            world.system<Autopilot>("AutopilotSystem")
                .kind(flecs::OnUpdate)
                .with<FlightController>()
                .write()
                .run([](flecs::iter& it) {
                    const flecs::world stage = detail::stage_of(it);
                    const TransformBinding* binding = stage.try_get<TransformBinding>();
                    const GeoProjection* projection = geo(stage);
                    if (!binding || !binding->read || !projection)
                    {
                        it.fini();
                        return;
                    }
                    const FlightSettings* settings = stage.try_get<FlightSettings>();
                    const double dt = it.delta_time();
                    const double counted = settings ? std::min(dt, settings->max_step) : dt;
                    const bool paused = is_paused(stage);
                    while (it.next())
                    {
                        auto autopilot = it.field<Autopilot>(0);
                        for (auto i : it)
                        {
                            const flecs::entity e = it.entity(i);
                            const std::optional<GeoPose> now = binding->read(e);
                            if (now && usable(*now))
                            {
                                Watch { e, autopilot[i], *projection, *now }.step(dt, counted, paused || e.has<Paused>());
                            }
                        }
                    }
                });
        }
    } // namespace detail

} // namespace fm::ecs
