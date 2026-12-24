#include "fm/ecs/catalogue.hpp"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <utility>

#include "fm/ecs/autopilot.hpp"
#include "fm/names.hpp"
#include "fm/presets.hpp"

namespace fm::ecs
{

    namespace
    {
        constexpr double kNoLimit = std::numeric_limits<double>::infinity();

        // A parameter and its place in the order.
        struct Field
        {
            ParameterInfo info;
            // to_string() gives it without its name.
            bool plain = false;
            // Sets it from a text; returns what is wrong with that, empty = nothing.
            std::function<std::string(const flecs::world&, const std::string&, Order&)> set;
            std::function<std::string(const Order&)> get;
        };

        struct Entry
        {
            Order blank; // nothing filled in
            std::vector<Field> fields;
        };

        // --- Texts <-> values ----------------------------------------------------------------

        std::string text_of(double value)
        {
            if (std::isnan(value))
            {
                return {};
            }
            char buffer[352]; // every double fits
            const int size = std::snprintf(buffer, sizeof buffer, "%.6f", value);
            std::string text(buffer, static_cast<std::size_t>(size));
            // Whatever the locale makes of the decimal point.
            if (const std::size_t point = text.find_first_not_of("-0123456789"); point != std::string::npos)
            {
                text[point] = '.';
                text.erase(text.find_last_not_of('0') + 1);
                if (text.back() == '.')
                {
                    text.pop_back();
                }
            }
            return text == "-0" ? "0" : text;
        }

        template <typename T>
        std::string read_number(const std::string& text, const ParameterInfo& info, T& value)
        {
            const char* begin = text.data() + (text.starts_with('+') ? 1 : 0);
            const char* end = text.data() + text.size();
            T read {};
            const auto [stop, problem] = std::from_chars(begin, end, read);
            if (problem != std::errc {} || stop != end || !std::isfinite(static_cast<double>(read)))
            {
                return "'" + text + (info.kind == ParameterKind::Integer ? "' is not a whole number" : "' is not a number");
            }
            if (static_cast<double>(read) < info.min || static_cast<double>(read) > info.max)
            {
                return text + (static_cast<double>(read) < info.min ? " is less than " + text_of(info.min) : " is more than " + text_of(info.max));
            }
            value = read;
            return {};
        }

        std::string trimmed(const std::string& text)
        {
            constexpr const char* kSpace = " \t\r\n";
            const std::size_t begin = text.find_first_not_of(kSpace);
            return begin == std::string::npos ? std::string() : text.substr(begin, text.find_last_not_of(kSpace) - begin + 1);
        }

        std::string list(const std::vector<std::string>& texts)
        {
            std::string all;
            for (const std::string& t : texts)
            {
                all += (all.empty() ? "" : ", ") + t;
            }
            return all;
        }

        // --- The table -----------------------------------------------------------------------

        // Describes the order O. `at` is a function that gives the member of an order.
        template <typename O>
        class Table
        {
        public:
            Table(const char* name, const char* help, O blank = {})
                : blank_(std::move(blank))
            {
                info_.name = name;
                info_.help = help;
            }

            template <typename At>
            Table& number(const char* name, const char* unit, double min, double max, const char* help, At at)
            {
                using Value = std::remove_cvref_t<decltype(at(std::declval<O&>()))>;
                Field f = field(name, std::is_integral_v<Value> ? ParameterKind::Integer : ParameterKind::Number, help);
                f.info.unit = unit;
                f.info.min = min;
                f.info.max = max;
                f.set = [info = f.info, at](const flecs::world&, const std::string& text, Order& o) { return read_number(text, info, at(std::get<O>(o))); };
                f.get = [at](const Order& o) { return text_of(static_cast<double>(at(std::get<O>(o)))); };
                return add(std::move(f));
            }

            // `choices`: one for each value of the enum, in its order.
            template <typename At>
            Table& choice(const char* name, std::vector<std::string> choices, const char* help, At at)
            {
                using Value = std::remove_cvref_t<decltype(at(std::declval<O&>()))>;
                Field f = field(name, ParameterKind::Choice, help);
                f.info.choices = choices;
                f.set = [choices, at](const flecs::world&, const std::string& text, Order& o) {
                    const std::string wanted = normalized_name(text);
                    for (std::size_t i = 0; i < choices.size(); ++i)
                    {
                        if (normalized_name(choices[i]) == wanted)
                        {
                            at(std::get<O>(o)) = static_cast<Value>(i);
                            return std::string();
                        }
                    }
                    return "'" + text + "' is none of " + list(choices);
                };
                f.get = [choices, at](const Order& o) { return choices[static_cast<std::size_t>(at(std::get<O>(o)))]; };
                return add(std::move(f));
            }

            template <typename At>
            Table& flag(const char* name, const char* help, At at)
            {
                Field f = field(name, ParameterKind::Flag, help);
                f.set = [at](const flecs::world&, const std::string& text, Order& o) {
                    const std::string value = normalized_name(text);
                    const bool yes = value == "true" || value == "yes" || value == "on" || value == "1";
                    if (!yes && value != "false" && value != "no" && value != "off" && value != "0")
                    {
                        return "'" + text + "' is neither true nor false";
                    }
                    at(std::get<O>(o)) = yes;
                    return std::string();
                };
                f.get = [at](const Order& o) { return std::string(at(std::get<O>(o)) ? "true" : "false"); };
                return add(std::move(f));
            }

            Table& runway(const char* help)
            {
                Field f = field("runway", ParameterKind::Runway, help);
                f.set = [](const flecs::world& world, const std::string& text, Order& o) {
                    if (!find_runway(world, text))
                    {
                        return "no runway called '" + text + "'";
                    }
                    std::get<O>(o).runway = text;
                    return std::string();
                };
                f.get = [](const Order& o) { return std::get<O>(o).runway; };
                return add(std::move(f)).plain();
            }

            Table& leader(const char* help)
            {
                Field f = field("leader", ParameterKind::Entity, help);
                f.set = [](const flecs::world& world, const std::string& text, Order& o) {
                    std::string error;
                    std::get<O>(o).leader = find_entity(world, text, &error);
                    return error;
                };
                f.get = [](const Order& o) {
                    const flecs::entity& leader = std::get<O>(o).leader;
                    return leader ? display_name(leader) : std::string();
                };
                return add(std::move(f)).required();
            }

            // Speed and what its number is.
            Table& speed(const char* help)
            {
                return number("speed", "m/s", 0.0, kNoLimit, help, [](auto& o) -> auto& { return o.speed; })
                    .choice("speed_ref", { "tas", "cas", "mach", "ktas", "kcas" }, "What speed is: true (tas) or calibrated airspeed (cas) in m/s, Mach number, or the airspeeds in knots.", [](auto& o) -> auto& { return o.speed_ref; });
            }
            Table& altitude_ref()
            {
                return choice("altitude_ref", { "msl", "agl", "keep" }, "What altitude is: above sea level (msl) or above the ground (agl); keep: the current altitude.", [](auto& o) -> auto& { return o.altitude_ref; });
            }
            Table& seconds(const char* help)
            {
                return number("seconds", "s", 0.0, kNoLimit, help, [](auto& o) -> auto& { return o.seconds; });
            }
            Table& point(const char* where, const char* altitude)
            {
                return number("latitude", "deg", -90.0, 90.0, where, [](auto& o) -> auto& { return o.point.latitude; })
                    .plain()
                    .number("longitude", "deg", -180.0, 180.0, where, [](auto& o) -> auto& { return o.point.longitude; })
                    .plain()
                    .number("altitude", "m", -kNoLimit, kNoLimit, altitude, [](auto& o) -> auto& { return o.point.altitude; })
                    .plain();
            }

            // About the parameter added last.
            Table& plain()
            {
                fields_.back().plain = true;
                return *this;
            }
            Table& required()
            {
                fields_.back().info.required = true;
                fields_.back().info.default_value.clear();
                return plain();
            }

            void add_to(std::vector<OrderInfo>& infos, std::vector<Entry>& entries)
            {
                for (const Field& f : fields_)
                {
                    info_.parameters.push_back(f.info);
                }
                infos.push_back(std::move(info_));
                entries.push_back({ std::move(blank_), std::move(fields_) });
            }

            // Both coordinates.
            Table& required_point()
            {
                for (Field& f : fields_)
                {
                    f.info.required = f.info.required || f.info.name == "latitude" || f.info.name == "longitude";
                }
                return *this;
            }

        private:
            static Field field(const char* name, ParameterKind kind, const char* help)
            {
                Field f;
                f.info.name = name;
                f.info.kind = kind;
                f.info.help = help;
                return f;
            }
            Table& add(Field f)
            {
                f.info.default_value = f.get(blank_);
                fields_.push_back(std::move(f));
                return *this;
            }

            OrderInfo info_;
            Order blank_;
            std::vector<Field> fields_;
        };

        struct Catalogue
        {
            std::vector<OrderInfo> infos;
            std::vector<Entry> entries; // the same order

            Catalogue()
            {
                constexpr const char* kLasting = "How long, counted from when it is there; empty = until the next order.";
                constexpr const char* kPointAltitude = "Empty = the current one, after a takeoff one that suits the distance.";
                const GeoPoint nowhere { kUnknown, kUnknown, kUnknown };

                Table<Takeoff>("Takeoff", "Take off and climb out.")
                    .runway("The runway or airport; empty = the runway of the airfield it stands on.")
                    .add_to(infos, entries);
                GoTo go;
                go.point = nowhere;
                Table<GoTo>("GoTo", "Fly to a point.", go)
                    .point("Where to.", kPointAltitude)
                    .required_point()
                    .speed("Empty = the cruise speed.")
                    .altitude_ref()
                    .add_to(infos, entries);
                Table<Land>("Land", "Fly to a runway, land and stop.")
                    .runway("The runway or airport; empty = the nearest one (helicopters: right here).")
                    .add_to(infos, entries);
                Table<Loiter>("Loiter", "Orbit a point; helicopters hover and ships stop there without a radius.")
                    .point("Center of the orbit; empty = here.", kPointAltitude)
                    .number("radius", "m", 0.0, kNoLimit, "0 = suits the aircraft.", [](auto& o) -> auto& { return o.radius; })
                    .seconds(kLasting)
                    .flag("clockwise", "The direction, seen from above.", [](auto& o) -> auto& { return o.clockwise; })
                    .speed("Empty = the cruise speed on the way, then the one of longest endurance.")
                    .altitude_ref()
                    .add_to(infos, entries);
                Table<Hold>("Hold", "Fly straight on.")
                    .number("heading", "deg", 0.0, 360.0, "True heading; empty = the current one.", [](auto& o) -> auto& { return o.heading; })
                    .number("altitude", "m", -kNoLimit, kNoLimit, "Empty = the current one.", [](auto& o) -> auto& { return o.altitude; })
                    .seconds(kLasting)
                    .speed("Empty = the cruise speed.")
                    .altitude_ref()
                    .add_to(infos, entries);
                Table<Wait>("Wait", "Go on with what it is doing for a while.")
                    .seconds("How long.")
                    .required()
                    .add_to(infos, entries);
                Table<Follow>("Follow", "Follow an aircraft, a ship or a vehicle.")
                    .leader("Whom.")
                    .number("distance", "m", 0.0, kNoLimit, "Behind the leader; 0 = suits the vehicles.", [](auto& o) -> auto& { return o.distance; })
                    .number("height", "m", -kNoLimit, kNoLimit, "Above the leader; empty = level with it, or a safe one.", [](auto& o) -> auto& { return o.height; })
                    .seconds(kLasting)
                    .add_to(infos, entries);
                Table<Formation>("Formation", "Fly in formation with a leader.")
                    .leader("Whom.")
                    .choice("shape", { "vic", "echelon_right", "echelon_left", "line_abreast", "trail" }, "The formation.", [](auto& o) -> auto& { return o.shape; })
                    .number("number", "", 0.0, 1000.0, "The place in it: 1 = first wingman ...; 0 = the first free one.", [](auto& o) -> auto& { return o.number; })
                    .number("spacing", "m", 0.0, kNoLimit, "Between neighbours; 0 = suits the vehicles.", [](auto& o) -> auto& { return o.spacing; })
                    .seconds(kLasting)
                    .add_to(infos, entries);
            }
        };

        const Catalogue& catalogue()
        {
            static const Catalogue all;
            return all;
        }

        // Its place in the catalogue, or its size.
        std::size_t index_of(std::string_view order)
        {
            const std::vector<OrderInfo>& infos = catalogue().infos;
            const std::string wanted = normalized_name(order);
            std::size_t i = 0;
            while (i < infos.size() && normalized_name(infos[i].name) != wanted)
            {
                ++i;
            }
            return i;
        }

        std::string quoted(const std::string& text)
        {
            return text.find_first_of(" ,;=\t") == std::string::npos ? text : '"' + text + '"';
        }
    } // namespace

    const std::vector<OrderInfo>& order_catalogue()
    {
        return catalogue().infos;
    }

    const OrderInfo* order_info(std::string_view name)
    {
        const std::size_t i = index_of(name);
        return i < catalogue().infos.size() ? &catalogue().infos[i] : nullptr;
    }

    std::optional<Order> make_order(const flecs::world& world, const OrderForm& form, std::string* error)
    {
        const auto fail = [&](std::string why) {
            if (error)
            {
                *error = std::move(why);
            }
            return std::nullopt;
        };
        const std::size_t index = index_of(form.order);
        if (index >= catalogue().entries.size())
        {
            std::vector<std::string> names;
            for (const OrderInfo& info : catalogue().infos)
            {
                names.push_back(info.name);
            }
            return fail("no order called '" + form.order + "', there are " + list(names));
        }
        const Entry& entry = catalogue().entries[index];
        const std::string& name = catalogue().infos[index].name;
        for (const auto& [key, value] : form.values)
        {
            bool known = false;
            for (const Field& f : entry.fields)
            {
                known = known || normalized_name(f.info.name) == normalized_name(key);
            }
            if (!known)
            {
                return fail(name + " has no parameter '" + key + "'");
            }
        }
        Order order = entry.blank;
        for (const Field& f : entry.fields)
        {
            std::string text;
            for (const auto& [key, value] : form.values)
            {
                if (normalized_name(key) == normalized_name(f.info.name))
                {
                    text = trimmed(value);
                }
            }
            if (text.empty())
            {
                if (f.info.required)
                {
                    return fail(name + " needs a value for " + f.info.name);
                }
                continue;
            }
            if (const std::string why = f.set(world, text, order); !why.empty())
            {
                return fail(name + ": " + f.info.name + ": " + why);
            }
        }
        return order;
    }

    std::string to_string(const Order& order)
    {
        const Entry& entry = catalogue().entries[order.index()];
        std::string text = catalogue().infos[order.index()].name;
        bool skipped = false;
        for (const Field& f : entry.fields)
        {
            const std::string value = f.get(order);
            if (value == f.info.default_value && !f.info.required)
            {
                skipped = true;
                continue;
            }
            text += ' ';
            if (skipped || !f.plain)
            {
                text += f.info.name + '=';
            }
            text += quoted(value);
        }
        return text;
    }

    std::string display_name(flecs::entity e)
    {
        if (e && e.is_alive())
        {
            const flecs::string_view name = e.name();
            if (name.length())
            {
                return name.c_str();
            }
        }
        return "#" + std::to_string(static_cast<std::uint32_t>(e.id())); // without its generation
    }

    flecs::entity find_entity(const flecs::world& world, std::string_view name, std::string* error)
    {
        const auto fail = [&](std::string why) {
            if (error)
            {
                *error = std::move(why);
            }
            return flecs::entity();
        };
        const std::string text = trimmed(std::string(name));
        if (text.starts_with('#'))
        {
            std::uint32_t id = 0;
            const auto [stop, problem] = std::from_chars(text.data() + 1, text.data() + text.size(), id);
            const flecs::entity e = problem == std::errc {} && stop == text.data() + text.size() && id ? world.get_alive(id) : flecs::entity();
            return e ? e : fail("no entity " + text);
        }
        if (text.empty())
        {
            return fail("no name given");
        }
        if (module_entity(world))
        {
            const std::string wanted = normalized_name(text);
            std::vector<flecs::entity> matches;
            std::vector<flecs::entity> exact;
            const auto look_at = [&](flecs::entity e) {
                if (e.has(flecs::Prefab))
                {
                    return;
                }
                const flecs::string_view own = e.name();
                if (own.length() && !wanted.empty() && normalized_name(own.c_str()) == wanted)
                {
                    matches.push_back(e);
                    if (text == own.c_str())
                    {
                        exact.push_back(e);
                    }
                }
            };
            world.each([&](flecs::entity e, const FlightController&) { look_at(e); });
            world.each([&](flecs::entity e, const Autopilot&) {
                if (!e.has<FlightController>())
                {
                    look_at(e);
                }
            });
            const std::vector<flecs::entity>& found = exact.empty() ? matches : exact;
            if (found.size() == 1)
            {
                return found.front();
            }
            if (!found.empty())
            {
                std::vector<std::string> ids;
                for (const flecs::entity& e : found)
                {
                    ids.push_back("#" + std::to_string(static_cast<std::uint32_t>(e.id())));
                }
                return fail("several aircraft are called '" + text + "': " + list(ids));
            }
        }
        const flecs::entity e = world.lookup(text.c_str());
        return e ? e : fail("no entity called '" + text + "'");
    }

    const std::vector<VehicleType>& vehicle_types()
    {
        static const std::vector<VehicleType> all = [] {
            std::vector<VehicleType> types;
            for (const std::string_view name : presets::names())
            {
                VehicleType type;
                type.name = name;
                type.kind = static_cast<VehicleKind>(presets::find(name)->index());
                for (const std::string_view aircraft : presets::aircraft(name))
                {
                    type.aircraft.emplace_back(aircraft);
                }
                types.push_back(std::move(type));
            }
            return types;
        }();
        return all;
    }

} // namespace fm::ecs
