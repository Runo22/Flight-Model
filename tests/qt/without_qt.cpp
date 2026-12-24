// What test_qt.cpp sees after Qt's headers has to be the same here, without them.
#include <cstddef>

#include "fm/ecs/control.hpp"
#include "without_qt.hpp"

Layout layout_without_qt()
{
    return { sizeof(fm::ecs::FlightTakeoff), sizeof(fm::ecs::AircraftStatus), sizeof(flecs::entity) };
}
