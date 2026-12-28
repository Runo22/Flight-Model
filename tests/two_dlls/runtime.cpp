#include "api.hpp"

#include "fm/ecs/control.hpp"
#include "fm/presets.hpp"

namespace
{
    fm::ecs::Control ui;
} // namespace

TWO_DLLS_API const fm::ecs::Control* runtime_open(ecs_world_t* raw)
{
    flecs::world world(raw);
    if (!fm::ecs::connect<Transform>(world, 40.0, 32.8))
    {
        return nullptr;
    }
    fm::ecs::add_runway(world, "West", { 40.0672, 32.5559, 857.0 }, 34.0, 3000.0);
    const fm::GeoPoint at { 40.3, 32.55, 4000.0 };
    for (const char* name : { "Viper 1", "Viper 2" })
    {
        const flecs::entity e = world.entity(name).set<Transform>({ at.latitude, at.longitude, at.altitude, 0.0, 0.0, 90.0 });
        fm::ecs::attach_geo(e, fm::presets::fast_jet(), at, 90.0, 200.0, false);
    }
    ui = fm::ecs::control(world);
    return &ui;
}

TWO_DLLS_API void runtime_close(ecs_world_t* raw)
{
    ui = {};
    flecs::world world(raw);
    fm::ecs::unload(world);
}
