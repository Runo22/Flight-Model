// A small geodetic game for the tests of the Flecs adapter: its transform component, three
// airfields registered as runways and the height of the ground.
#pragma once

#include <cmath>
#include <functional>
#include <vector>

#include "fm/ecs/orders.hpp"
#include "harness.hpp"

namespace game
{
    using namespace fm;

    inline constexpr float kFrame = 1.0f / 20.0f;

    struct Transform
    {
        double latitude_deg, longitude_deg, alt_m, roll_deg, pitch_deg, yaw_deg;
        int unused;
    };

    // Two airfields 37 km apart and one 230 km south of them. The ground is as high as the
    // closest one.
    struct Field
    {
        const char* name;
        GeoPoint threshold;
        double heading;
        double length;
    };
    inline const Field kWest { "Akinci", { 40.0672, 32.5559, 857.0 }, 34.0, 3000.0 };
    inline const Field kEast { "Esenboga", { 40.1141, 32.9828, 953.0 }, 34.0, 3750.0 };
    inline const Field kKonya { "Konya", { 37.97, 32.55, 1016.0 }, 10.0, 3350.0 };

    inline double metres(const GeoPoint& a, const GeoPoint& b)
    {
        const double dn = (a.latitude - b.latitude) * 111132.0;
        const double de = (a.longitude - b.longitude) * 111320.0 * std::cos(deg2rad(a.latitude));
        return std::hypot(dn, de);
    }

    struct Game
    {
        flecs::world world;
        Game()
        {
            CHECK(ecs::connect<Transform>(world, 40.0, 32.8));
            for (const Field* f : { &kWest, &kEast, &kKonya })
            {
                CHECK(ecs::add_runway(world, f->name, f->threshold, f->heading, f->length));
            }
            // In the module's scope: it uses a component of the module, so it goes with it.
            const flecs::entity scope = world.set_scope(ecs::module_entity(world));
            world.system<const Transform, ecs::TerrainHeight>("Ground").kind(flecs::PreUpdate).each([](const Transform& t, ecs::TerrainHeight& ground) {
                const GeoPoint at { t.latitude_deg, t.longitude_deg, 0.0 };
                double closest = 1e12;
                for (const Field* f : { &kWest, &kEast, &kKonya })
                {
                    if (const double d = metres(at, f->threshold); d < closest)
                    {
                        closest = d;
                        ground.value = f->threshold.altitude;
                    }
                }
            });
            world.set_scope(scope);
        }

        // An entity with the game's components only.
        flecs::entity entity(const char* name, const GeoPoint& at, double yaw)
        {
            return world.entity(name).set<Transform>({ at.latitude, at.longitude, at.altitude, 0.0, 0.0, yaw, 0 }).add<ecs::TerrainHeight>();
        }
        flecs::entity parked(const char* name, const VehicleParams& params, const Field& f)
        {
            flecs::entity e = entity(name, f.threshold, f.heading);
            ecs::attach_geo(e, params, f.threshold, f.heading, 0.0, true);
            return e;
        }
        flecs::entity flying(const char* name, const VehicleParams& params, const GeoPoint& at, double yaw, double speed)
        {
            flecs::entity e = entity(name, at, yaw);
            ecs::attach_geo(e, params, at, yaw, speed, false);
            return e;
        }

        // Frames for `seconds` or until `done`; whether it got done.
        bool run(double seconds, const std::function<bool()>& done = {})
        {
            for (int i = 0; i < static_cast<int>(seconds / kFrame); ++i)
            {
                world.progress(kFrame);
                if (done && done())
                {
                    return true;
                }
            }
            return !done;
        }
        bool until_out_of_orders(flecs::entity e, double seconds)
        {
            return run(seconds, [&] { return ecs::orders(e).empty(); });
        }
    };

    inline const ecs::FlightPose& pose(flecs::entity e)
    {
        return *e.try_get<ecs::FlightPose>();
    }
    inline GeoPoint at(flecs::entity e)
    {
        const Transform& t = *e.try_get<Transform>();
        return { t.latitude_deg, t.longitude_deg, t.alt_m };
    }
    inline bool stands_on(flecs::entity e, const Field& f)
    {
        const double d = metres(at(e), f.threshold);
        return pose(e).phase == FlightPhase::Landed && d < f.length;
    }
    // 25 km north of the western field, 45 km from the eastern one.
    inline const GeoPoint kNorth { 40.30, 32.55, 4000.0 };
} // namespace game
