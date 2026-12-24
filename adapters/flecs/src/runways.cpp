// The real runways of the airports around four cities in Turkey, see add_turkish_runways().
//
// Ends of the paved runways (a displaced threshold is further on) and their elevations from
// OurAirports (public domain), checked against OpenStreetMap; the third runway of Esenboga and
// those of Cukurova from OpenStreetMap ((c) OpenStreetMap contributors, ODbL). Heading and length
// follow from the two ends.
#include <cmath>
#include <string>

#include "fm/ecs/orders.hpp"

namespace fm::ecs
{

    namespace
    {
        struct End
        {
            const char* number;
            GeoPoint at;
        };
        struct Strip
        {
            const char* airport;
            End ends[2];
        };

        // The first runway of an airport is the one its name alone stands for.
        constexpr Strip kStrips[] = {
            { "Ankara Esenboga", { { "03C", { 40.114114, 32.983180, 944.0 } }, { "21C", { 40.141300, 33.009102, 952.0 } } } },
            { "Ankara Esenboga", { { "03L", { 40.117802, 32.983700, 945.0 } }, { "21R", { 40.142399, 33.007198, 952.0 } } } },
            { "Ankara Esenboga", { { "03R", { 40.100358, 32.989761, 943.0 } }, { "21L", { 40.127568, 33.015557, 965.0 } } } }, // elevations: SRTM
            { "Ankara Akinci", { { "03", { 40.066200, 32.555000, 832.0 } }, { "21", { 40.091592, 32.576302, 843.0 } } } },
            { "Ankara Etimesgut", { { "11L", { 39.958698, 32.665710, 808.0 } }, { "29R", { 39.947887, 32.697884, 809.0 } } } },
            { "Ankara Guvercinlik", { { "06", { 39.930599, 32.729401, 817.0 } }, { "24", { 39.938599, 32.750599, 820.0 } } } },
            { "Istanbul", { { "35R", { 41.261921, 28.727760, 94.0 } }, { "17L", { 41.298828, 28.727039, 62.0 } } } },
            { "Istanbul", { { "35L", { 41.261902, 28.725300, 94.0 } }, { "17R", { 41.298801, 28.724501, 62.0 } } } },
            { "Istanbul", { { "34R", { 41.264900, 28.709900, 99.0 } }, { "16L", { 41.298599, 28.709200, 66.0 } } } },
            { "Istanbul", { { "34L", { 41.264839, 28.707411, 99.0 } }, { "16R", { 41.298599, 28.706751, 66.0 } } } },
            { "Istanbul", { { "36", { 41.262199, 28.756701, 94.0 } }, { "18", { 41.289799, 28.756200, 67.0 } } } },
            { "Istanbul", { { "09", { 41.253693, 28.766272, 84.0 } }, { "27", { 41.254063, 28.800018, 84.0 } } } },
            { "Istanbul Sabiha Gokcen", { { "06R", { 40.884846, 29.302591, 88.0 } }, { "24L", { 40.898762, 29.340384, 88.0 } } } },
            { "Istanbul Sabiha Gokcen", { { "06L", { 40.892700, 29.293400, 89.0 } }, { "24R", { 40.904400, 29.325001, 93.0 } } } },
            { "Istanbul Ataturk", { { "05", { 40.965616, 28.809922, 28.0 } }, { "23", { 40.977798, 28.836201, 27.0 } } } },
            { "Izmir Adnan Menderes", { { "34R", { 38.278198, 27.161200, 111.0 } }, { "16L", { 38.306599, 27.152700, 126.0 } } } },
            { "Izmir Adnan Menderes", { { "34L", { 38.277802, 27.159201, 112.0 } }, { "16R", { 38.306198, 27.150600, 125.0 } } } },
            { "Izmir Cigli", { { "35", { 38.499599, 27.011400, 3.0 } }, { "17", { 38.526501, 27.008699, 4.0 } } } },
            { "Adana Cukurova", { { "03R", { 36.878361, 35.061211, 8.0 } }, { "21L", { 36.905261, 35.081627, 11.0 } } } },
            { "Adana Cukurova", { { "03L", { 36.879526, 35.059252, 8.0 } }, { "21R", { 36.906253, 35.079622, 11.0 } } } },
            { "Adana Sakirpasa", { { "05", { 36.974800, 35.268002, 16.0 } }, { "23", { 36.989498, 35.292801, 20.0 } } } },
            { "Adana Incirlik", { { "05", { 36.993698, 35.412201, 53.0 } }, { "23", { 37.010300, 35.439499, 73.0 } } } },
        };
    } // namespace

    int add_turkish_runways(const flecs::world& world)
    {
        int added = 0;
        for (const Strip& strip : kStrips)
        {
            for (const int i : { 0, 1 })
            {
                const End& start = strip.ends[i];
                // From its start, where north on the map is true north.
                const Vec2 along = GeoProjection(start.at.latitude, start.at.longitude).to_local(strip.ends[1 - i].at).xy();
                const std::string name = std::string(strip.airport) + " " + start.number;
                if (!add_runway(world, name, start.at, rad2deg(wrap_2pi(heading_of(along))), along.length()))
                {
                    return added; // no module
                }
                ++added;
            }
        }
        return added;
    }

} // namespace fm::ecs
