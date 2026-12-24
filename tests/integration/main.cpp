// A game with its own Flecs wrapper header and Transform component: one include, one call.
#include "fm/ecs/flight_module.hpp"

#ifndef GAME_FLECS_INCLUDER
#error "flight_module.hpp did not find the game's flecs_includer.h"
#endif

#include <cstdio>

#include "fm/presets.hpp"

namespace game
{
    struct Transform
    {
        double lat = 0.0;   // deg
        double lon = 0.0;   // deg
        double alt = 0.0;   // m
        double roll = 0.0;  // deg
        double pitch = 0.0; // deg
        double yaw = 0.0;   // deg
        int unused = 7;
    };
} // namespace game

int main()
{
    flecs::world world;
    if (!fm::ecs::connect<game::Transform>(world, 39.93, 32.80))
    {
        std::printf("FAIL: not connected\n");
        return 1;
    }
    flecs::entity jet = world.entity("jet").set<game::Transform>({ 40.0, 32.8, 3000.0, 0, 0, 90 });
    fm::ecs::attach_geo(jet, *fm::presets::find("Hurjet"), { 40.0, 32.8, 3000.0 }, 90.0, 200.0, false);
    for (int i = 0; i < 600; ++i)
    {
        world.progress(1.0f / 60.0f);
    }
    const game::Transform& t = *jet.try_get<game::Transform>();
    std::printf("10 s later: lat %.5f lon %.5f alt %.1f yaw %.1f\n", t.lat, t.lon, t.alt, t.yaw);
    const bool ok = t.lon > 32.82 && t.lon < 32.83 && t.alt > 2950.0 && t.alt < 3050.0 && t.unused == 7;
    fm::ecs::unload(world);
    std::printf("%s\n", ok ? "OK" : "FAIL: did not fly east");
    return ok ? 0 : 1;
}
