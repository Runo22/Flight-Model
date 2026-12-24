// The world and the stage of a running system, for Flecs 4.1 and 4.2.
//
// A system must queue its changes: on its stage. Since Flecs 4.2 iter::world() is the real world,
// which refuses changes while systems run, and iter::stage() the stage; before, iter::world() was
// the stage. The entities of the iterator are on the stage in both.
#pragma once

#include "fm/ecs/flight_module.hpp"

namespace fm::ecs::detail
{

    template <typename Iter>
    flecs::world stage_of(const Iter& it)
    {
        if constexpr (requires { it.stage(); })
        {
            return it.stage();
        }
        else
        {
            return it.world();
        }
    }

    // Calls `change` with the world of an immediate() system, so that what it changes is there at
    // once.
    template <typename World, typename Change>
    void change_at_once(World world, Change&& change)
    {
        if constexpr (requires { world.defer_suspend(); }) // until Flecs 4.1
        {
            world.defer_suspend();
            change(world);
            world.defer_resume();
        }
        else
        {
            change(world);
        }
    }

} // namespace fm::ecs::detail
