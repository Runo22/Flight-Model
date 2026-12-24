// Entities by name, for people who type: names of entities can be long. Forms, text commands
// and user interfaces find entities with these functions.
//
//   find_entity(world, "Hurjet_Block2_0012_Ankara");  // the whole name
//   find_entity(world, "hurjet 12");                  // parts of it, when they fit only one aircraft
//   find_entity(world, "#612");                       // its number, see display_name()
//   set_callsign(world, "h1", { jet });               // a short name of one's own
//   find_entity(world, "h1");
//   find_entities(world, { "h1", "viper*", "all" });
//
// All functions belong on the world's thread or into a system that is not multi-threaded.
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "fm/ecs/flight_module.hpp"

namespace fm::ecs
{

    // The entity's name without its parents, "#id" when it has none.
    std::string display_name(flecs::entity e);

    // The entity `name` stands for. Upper / lower case, spaces, dashes and Turkish letters do not
    // matter. In this order:
    //  1. "#id" and call signs,
    //  2. the whole name of an aircraft (an entity with a flight AI or the autopilot), then of any
    //     entity with the game's transform,
    //  3. parts of such a name or of its parents' names, in their order ("hurjet 12"), when only
    //     one has them; names that begin with the text go before others, aircraft before other
    //     entities; a number only as a whole ("viper 1" is not Viper-12),
    //  4. the exact path of any entity ("scene::truck").
    // Empty when there is none, or several fit; `error` says which.
    flecs::entity find_entity(const flecs::world& world, std::string_view name, std::string* error = nullptr);

    // Several: each name as above, a call sign of several entities, a pattern ("viper*", "*wing*")
    // or "all" (every aircraft). None twice. Empty when one of the names fits nothing; `error`
    // says which.
    std::vector<flecs::entity> find_entities(const flecs::world& world, const std::vector<std::string>& names, std::string* error = nullptr);

    // --- Call signs ------------------------------------------------------------------------

    // The call sign that `select` of the text commands sets: whom commands without a name are for.
    inline constexpr const char* kSelected = "selected";

    // Lets `callsign` stand for `entities` until it is set again; none = removes it. Deleted
    // entities drop out by themselves. Returns what is wrong (no letters or digits in it, the name
    // of another aircraft, the module is not loaded), empty = done.
    std::string set_callsign(const flecs::world& world, std::string_view callsign, const std::vector<flecs::entity>& entities);
    // The call sign that stands for `e` alone, empty when it has none.
    std::string callsign(flecs::entity e);
    // What `callsign` stands for.
    std::vector<flecs::entity> called(const flecs::world& world, std::string_view callsign);

    // --- Module internals --------------------------------------------------------------------

    // World singleton: the call signs. Behind a pointer, so that they can be set in systems too.
    struct CallSigns
    {
        struct Entry
        {
            std::string text; // as typed
            std::vector<flecs::entity_t> entities;
        };
        std::shared_ptr<std::map<std::string, Entry>> by_name; // by normalized_name()
    };

    namespace detail
    {
        // Called by the module.
        void register_entities(flecs::world& world);
        // Whether it has a flight AI, the autopilot or the game's transform.
        bool is_vehicle(flecs::entity e);
        // Where `e` is: its flight AI, tracked pose or game transform.
        std::optional<GeoPoint> position_of(flecs::entity e);
        // The runs of letters and of digits in it, normalized: "F-16 Viper_07" -> f, 16, viper, 07.
        std::vector<std::string> pieces_of(std::string_view name);
        // Whether `name` has the pieces of `text` in their order: letters as part of a piece,
        // numbers as a whole one ("12" fits "0012", not "120").
        bool has_parts(std::string_view name, std::string_view text);
        // The same for searching: any part of a number fits, no text fits everything.
        bool contains_parts(std::string_view name, std::string_view text);
    } // namespace detail

} // namespace fm::ecs
