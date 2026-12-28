// Stand-in (tests/resim only): one prefab per platform type, with a StartingLocation.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>

#include "components.hpp"
#include "resim_world.hpp"

namespace resim::core
{

    inline flecs::entity get_core_prefab(PlatformType type)
    {
        flecs::world world = get_world();
        const std::string name = "PlatformPrefab" + std::to_string(static_cast<int>(type));
        flecs::entity prefab = world.lookup(name.c_str());
        return prefab ? prefab : world.prefab(name.c_str()).set<StartingLocation>({});
    }

    // The height of terrain (HOT): a gently rolling basin at ~900 m, hills around the city, Elmadag
    // (~1,850 m) to the east-south-east, flat airfields.
    inline double terrain_offset = 0.0; // m, set by a test
    inline bool terrain_is_loaded = true;

    inline std::optional<double> terrain_height(const flecs::world& /*world*/, double lat, double lon)
    {
        if (!terrain_is_loaded)
        {
            return std::nullopt;
        }
        const auto metres = [&](double lat2, double lon2) {
            const double kDeg = 3.14159265358979 / 180.0;
            return std::hypot((lat2 - lat) * 111132.0, (lon2 - lon) * 111320.0 * std::cos(0.5 * (lat + lat2) * kDeg));
        };
        const auto hill = [&](double hlat, double hlon, double height, double radius) {
            const double d = metres(hlat, hlon) / radius;
            return height * std::exp(-d * d);
        };
        double z = 900.0 + 40.0 * std::sin((lat - 39.9) * 25.0) * std::cos((lon - 32.8) * 20.0);
        z += hill(39.8600, 33.2300, 950.0, 7000.0);  // Elmadag
        z += hill(39.9600, 32.9700, 420.0, 3000.0);  // Huseyingazi
        z += hill(40.3200, 32.7500, 500.0, 14000.0); // hills towards Kizilcahamam
        z += hill(39.7600, 32.8000, 90.0, 12000.0);  // Golbasi plateau
        // Akinci, Esenboga, Guvercinlik
        for (const auto& [flat, flon, elevation] : { std::array { 40.0789, 32.5656, 857.0 }, std::array { 40.1281, 32.9951, 953.0 }, std::array { 39.9351, 32.7408, 820.0 } })
        {
            const double w = std::clamp((metres(flat, flon) - 2500.0) / 2000.0, 0.0, 1.0);
            z = elevation + (z - elevation) * w * w * (3.0 - 2.0 * w);
        }
        return z + terrain_offset;
    }

} // namespace resim::core
