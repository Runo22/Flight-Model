// Catalogue: the orders of fm/ecs/orders.hpp with their parameters, and the aircraft types, as
// data. Menus, forms and text commands are built from it.
//
//   for (const OrderInfo& o : order_catalogue()) { menu.add(o.name, o.help); }
//   for (const ParameterInfo& p : order_info("Loiter")->parameters) { form.add_field(p); }
//
//   OrderForm form { "Loiter", { { "latitude", "40.10" }, { "longitude", "32.60" }, { "radius", "2000" } } };
//   std::string error;
//   if (std::optional<Order> o = make_order(world, form, &error)) { order(uav, *o); }
//
// order_catalogue(), order_info() and vehicle_types() work on any thread and without a world; the
// functions that take a world or an entity belong on the world's thread (or into a system). From
// another thread send forms with fm/ecs/control.hpp.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "fm/ecs/orders.hpp"

namespace fm::ecs
{

    // --- Orders ----------------------------------------------------------------------------

    enum class ParameterKind
    {
        Number,
        Integer,
        Flag,   // "true" or "false"
        Choice, // one of ParameterInfo::choices
        Runway, // the name of a registered runway or its airport, see runways()
        Entity, // the name of an entity or "#id", see find_entity()
    };

    struct ParameterInfo
    {
        std::string name; // "altitude"
        ParameterKind kind = ParameterKind::Number;
        std::string unit; // "m", "deg" ...; empty = none
        bool required = false;
        // As text, what counts when it is left out. Empty: `help` tells what happens then.
        std::string default_value;
        std::string help;
        std::vector<std::string> choices;
        // Numbers: the range allowed, infinite = no limit.
        double min = 0.0;
        double max = 0.0;
    };

    struct OrderInfo
    {
        std::string name; // "Loiter", as the struct
        std::string help;
        std::vector<ParameterInfo> parameters;
    };

    // All orders.
    const std::vector<OrderInfo>& order_catalogue();
    // One of them; upper / lower case does not matter. nullptr when there is none of that name.
    const OrderInfo* order_info(std::string_view name);

    // An order as typed into a form or a command: its name and values by parameter name. Left out
    // and empty values are the defaults. Numbers have a decimal point, whatever the locale.
    struct OrderForm
    {
        std::string order;
        std::map<std::string, std::string> values;
    };

    // The order a form describes. Empty when it is not usable (unknown order, parameter, runway
    // or entity, a required value missing, no number, out of range ...); `error` says why.
    std::optional<Order> make_order(const flecs::world& world, const OrderForm& form, std::string* error = nullptr);

    // An order in short: "GoTo 40.3 32.7 5000 speed=180", "Land \"Ankara Esenboga 03C\"". Values
    // that are the default are left out.
    std::string to_string(const Order& order);

    // --- Entities by name ------------------------------------------------------------------

    // The entity's name, "#id" when it has none.
    std::string display_name(flecs::entity e);
    // The entity called `name`: "#id", else an aircraft (flight AI or autopilot) by its name
    // without its parents, spelled as in find_runway(), else any entity by its exact path. Empty
    // when there is none or several aircraft have that name; `error` says which.
    flecs::entity find_entity(const flecs::world& world, std::string_view name, std::string* error = nullptr);

    // --- Aircraft types --------------------------------------------------------------------

    // What enable_autopilot() can fly: a preset (fm/presets.hpp).
    struct VehicleType
    {
        std::string name; // "light_uav"
        VehicleKind kind = VehicleKind::FixedWing;
        std::vector<std::string> aircraft; // "tb2" ...: other names presets::find() knows it by
    };
    const std::vector<VehicleType>& vehicle_types();

} // namespace fm::ecs
