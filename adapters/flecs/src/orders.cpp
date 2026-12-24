#include "fm/ecs/orders.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <map>
#include <mutex>

#include "fm/flight_plan.hpp"
#include "fm/names.hpp"

namespace fm::ecs
{

    namespace
    {
        constexpr double kAirfieldRadius = 3000.0;      // m around the runway: on its airfield
        constexpr double kAssumedRunwayLength = 2500.0; // m, when unknown

        struct Queue
        {
            std::deque<Order> orders;
            // The command of the first order was given to the agent.
            bool started = false;
            // FlightController::generation of the agent it was given to.
            std::uint32_t generation = 0;
            // The runway the agent was last sent to land on, as normalized_name().
            std::string landing_on;
        };
    } // namespace

    struct OrderBook::Data
    {
        std::mutex mutex;
        std::vector<NamedRunway> runways;
        std::map<flecs::entity_t, Queue> queues; // ordered: the same run every time
    };

    namespace
    {
        // The book of a loaded module, else nullptr. Asks for the module first: using the
        // component of a module that is not loaded would register it outside of the module.
        std::shared_ptr<OrderBook::Data> book_of(const flecs::world& world)
        {
            if (!module_entity(world))
            {
                return nullptr;
            }
            const OrderBook* book = world.try_get<OrderBook>();
            return book ? book->data : nullptr;
        }

        const NamedRunway* find(const OrderBook::Data& book, std::string_view name)
        {
            const std::string wanted = normalized_name(name);
            for (const NamedRunway& r : book.runways)
            {
                if (normalized_name(r.name) == wanted)
                {
                    return &r;
                }
            }
            return nullptr;
        }

        std::string name_of(flecs::entity e)
        {
            const flecs::string_view name = e.name();
            return name.length() ? std::string(name.c_str()) : "entity " + std::to_string(e.id());
        }

        // --- One frame of an entity's orders -------------------------------------------------

        enum class Progress
        {
            Running,
            Done,
            Failed,
        };

        struct Turn
        {
            flecs::entity e;
            FlightAgent& agent;
            const GeoProjection& projection;
            OrderBook::Data& book;
            Queue& queue;
            std::string error;

            Progress fail(std::string why)
            {
                error = std::move(why);
                return Progress::Failed;
            }
            bool ship() const
            {
                return agent.kind() == VehicleKind::Ship;
            }
            bool on_ground() const
            {
                return !ship() && agent.state().on_ground;
            }

            // Parked: not taking off, and not braking after a landing (a landed helicopter stays
            // in FlightMode::Land).
            bool standing() const
            {
                const FlightMode mode = agent.mode();
                return on_ground() && mode != FlightMode::Takeoff && !(mode == FlightMode::Land && agent.fixed_wing());
            }

            Runway local(const NamedRunway& r) const
            {
                const Vec3 start = projection.to_local(r.threshold);
                return { start, projection.grid_heading(deg2rad(r.heading), start) };
            }

            // Horizontal distance from the runway, 0 on its centerline.
            double distance_from(const NamedRunway& r) const
            {
                const Runway runway = local(r);
                const Vec2 dir = heading_vector(runway.heading);
                const Vec2 at = agent.state().position.xy() - runway.start.xy();
                const double length = r.length > 0.0 ? r.length : kAssumedRunwayLength;
                return (at - dir * std::clamp(dot(at, dir), 0.0, length)).length();
            }

            // The runway of the airfield the aircraft stands on: the closest one, of the two
            // directions of a runway the one the aircraft is pointing in.
            const NamedRunway* runway_here() const
            {
                const NamedRunway* best = nullptr;
                double best_score = std::numeric_limits<double>::infinity();
                for (const NamedRunway& r : book.runways)
                {
                    const double distance = distance_from(r);
                    const double turned = std::abs(wrap_pi(local(r).heading - agent.state().attitude.heading));
                    const double score = distance + 100.0 * turned;
                    if (distance <= kAirfieldRadius && score < best_score)
                    {
                        best = &r;
                        best_score = score;
                    }
                }
                return best;
            }

            const NamedRunway* nearest_runway() const
            {
                const NamedRunway* best = nullptr;
                for (const NamedRunway& r : book.runways)
                {
                    if (!best || distance_from(r) < distance_from(*best))
                    {
                        best = &r;
                    }
                }
                return best;
            }

            // The point of a GoTo in the local frame, with its altitude filled in.
            Vec3 target(const GoTo& go, AltitudeRef& ref) const
            {
                GeoPoint point = go.point;
                ref = go.altitude_ref;
                if (std::isfinite(point.altitude) && ref != AltitudeRef::Keep)
                {
                    return projection.to_local(point);
                }
                point.altitude = 0.0;
                Vec3 p = projection.to_local(point);
                ref = AltitudeRef::Keep;
                if (on_ground())
                {
                    ref = AltitudeRef::Absolute;
                    const FlightState& s = agent.state();
                    p.z = cruise_altitude(agent, (p.xy() - s.position.xy()).length(), s.position.z);
                }
                return p;
            }

            GoToOptions options(const GoTo& go, AltitudeRef ref) const
            {
                GoToOptions o;
                o.altitude_ref = ref;
                o.speed = go.speed;
                o.speed_ref = go.speed_ref;
                o.on_arrival = EndBehavior::Loiter;
                // Heights above the terrain are followed from the start.
                o.vertical = ref == AltitudeRef::AboveTerrain ? VerticalProfile::Immediate : VerticalProfile::ClimbCruiseDescend;
                return o;
            }

            // What the aircraft flies after the takeoff for `next` (the climb-out blends into it,
            // and the host can show it during the takeoff). Its own turn gives it again.
            std::optional<Route> route_after_takeoff(const Order& next) const
            {
                if (const GoTo* go = std::get_if<GoTo>(&next))
                {
                    Waypoint w;
                    w.position = target(*go, w.altitude_ref);
                    const GoToOptions o = options(*go, w.altitude_ref);
                    w.speed = o.speed;
                    w.speed_ref = o.speed_ref;
                    w.fly_over = true;
                    Route route;
                    route.waypoints.push_back(w);
                    route.on_end = o.on_arrival;
                    route.vertical = o.vertical;
                    return route;
                }
                if (const Land* land = std::get_if<Land>(&next))
                {
                    const NamedRunway* r = land->runway.empty() ? nullptr : find(book, land->runway);
                    return r && distance_from(*r) > kAirfieldRadius ? arrival_route(agent, local(*r)) : std::nullopt;
                }
                return std::nullopt;
            }

            // Gets the aircraft into the air when it is not: Done once the climb-out is over.
            Progress take_off(const std::string& runway, const Order* next)
            {
                if (ship())
                {
                    return fail("a ship cannot take off");
                }
                if (!on_ground())
                {
                    return agent.mode() == FlightMode::Takeoff ? Progress::Running : Progress::Done;
                }
                if (!standing())
                {
                    return Progress::Running; // on its way already, or first to stop after a landing
                }
                TakeoffPlan plan;
                if (agent.fixed_wing())
                {
                    const NamedRunway* r = runway.empty() ? runway_here() : find(book, runway);
                    if (!runway.empty() && !r)
                    {
                        return fail("no runway called '" + runway + "'");
                    }
                    if (r && distance_from(*r) > kAirfieldRadius)
                    {
                        return fail("not at " + r->name);
                    }
                    if (r)
                    {
                        plan = departure_plan(agent, local(*r), r->length);
                    }
                }
                if (next)
                {
                    plan.then = route_after_takeoff(*next);
                }
                agent.use_default_speed();
                if (!agent.takeoff(plan))
                {
                    return fail("cannot take off");
                }
                return Progress::Running;
            }

            // Before a command in the air: out of the formation it was flying in.
            void leave_formation() const
            {
                if (e.has<FollowLeader>())
                {
                    e.remove<FollowLeader>();
                }
                queue.landing_on.clear();
            }

            Progress carry_out(Takeoff& order)
            {
                const Order* next = queue.orders.size() > 1 ? &queue.orders[1] : nullptr;
                const Progress progress = take_off(order.runway, next);
                if (progress == Progress::Running)
                {
                    queue.started = true;
                }
                else if (progress == Progress::Done && queue.started && !next)
                {
                    agent.hover(); // nothing else to do: wait over the airfield
                }
                return progress;
            }

            Progress carry_out(GoTo& order)
            {
                if (queue.started)
                {
                    return agent.mode() == FlightMode::GoTo ? Progress::Running : Progress::Done;
                }
                if (!ship())
                {
                    const Progress progress = take_off({}, &queue.orders.front());
                    if (progress != Progress::Done)
                    {
                        return progress;
                    }
                }
                leave_formation();
                agent.use_default_speed();
                AltitudeRef ref = AltitudeRef::Absolute;
                const Vec3 point = target(order, ref);
                agent.go_to(point, options(order, ref));
                queue.started = true;
                return Progress::Running;
            }

            Progress carry_out(Land& order)
            {
                if (ship())
                {
                    return fail("a ship cannot land");
                }
                const bool here = order.runway.empty();
                const NamedRunway* r = here ? nullptr : find(book, order.runway);
                if (!here && !r)
                {
                    return fail("no runway called '" + order.runway + "'");
                }
                if (on_ground())
                {
                    if (standing() && (here || distance_from(*r) <= kAirfieldRadius))
                    {
                        return Progress::Done;
                    }
                }
                else if (queue.started)
                {
                    return Progress::Running; // on its way or on the approach, going around if need be
                }
                if (const Progress progress = take_off({}, &queue.orders.front()); progress != Progress::Done)
                {
                    return progress;
                }

                if (here && !agent.fixed_wing())
                {
                    leave_formation();
                    agent.land();
                    queue.started = true;
                    return Progress::Running;
                }
                if (!r)
                {
                    r = nearest_runway();
                    if (!r)
                    {
                        return fail("there is no runway to land on (add_runway)");
                    }
                    order.runway = r->name; // stays with this one
                }
                queue.started = true;
                const std::string name = normalized_name(r->name);
                if (agent.mode() == FlightMode::Land && queue.landing_on == name)
                {
                    return Progress::Running; // on the approach already
                }
                leave_formation();
                agent.use_default_speed();
                if (std::optional<Route> route = arrival_route(agent, local(*r)))
                {
                    agent.follow_route(std::move(*route));
                }
                else
                {
                    agent.land(local(*r));
                }
                queue.landing_on = name;
                return Progress::Running;
            }
        };

        void carry_out_orders(flecs::entity e, FlightController& fc, const GeoProjection& projection, OrderBook::Data& book, Queue& queue)
        {
            FlightAgent& agent = *fc.agent;
            if (queue.generation != fc.generation)
            {
                // Another agent than the one that got the command (attached again).
                queue.generation = fc.generation;
                queue.started = false;
                queue.landing_on.clear();
            }
            Turn turn { e, agent, projection, book, queue, {} };
            while (!queue.orders.empty())
            {
                Progress progress = agent.state().phase == FlightPhase::TerrainContact && !turn.ship()
                    ? turn.fail("it touched the ground outside of a landing")
                    : std::visit([&](auto& order) { return turn.carry_out(order); }, queue.orders.front());
                if (progress == Progress::Running)
                {
                    return;
                }
                queue.started = false;
                if (progress == Progress::Failed)
                {
                    std::fprintf(stderr, "fm::ecs: %s: %s, orders dropped\n", name_of(e).c_str(), turn.error.c_str());
                    queue.orders.clear();
                    if (!turn.on_ground() && agent.mode() == FlightMode::Cruise)
                    {
                        agent.hover(); // not straight on for ever
                    }
                    return;
                }
                queue.orders.pop_front();
            }
        }

        void run_orders(const flecs::world& world)
        {
            const std::shared_ptr<OrderBook::Data> book = book_of(world);
            const GeoProjection* projection = geo(world);
            if (!book || !projection || is_paused(world))
            {
                return;
            }
            const std::lock_guard lock(book->mutex);
            for (auto it = book->queues.begin(); it != book->queues.end();)
            {
                const flecs::entity e(world, it->first);
                if (!e.is_alive())
                {
                    it = book->queues.erase(it);
                    continue;
                }
                FlightController* fc = e.try_get_mut<FlightController>();
                if (fc && fc->agent && !e.has<Paused>())
                {
                    if (e.has<FlightSequence>())
                    {
                        // Its flight takeoff or landing ends; not waiting for a release any more.
                        e.remove<FlightSequence>();
                        fc->agent->release_takeoff();
                    }
                    carry_out_orders(e, *fc, *projection, *book, it->second);
                    if (it->second.orders.empty())
                    {
                        it = book->queues.erase(it);
                        continue;
                    }
                }
                ++it;
            }
        }

        // --- Input -------------------------------------------------------------------------

        bool usable(const GeoPoint& p)
        {
            return std::abs(p.latitude) <= 90.0 && std::isfinite(p.longitude) && !std::isinf(p.altitude);
        }
        const char* problem(const Takeoff&)
        {
            return nullptr;
        }
        const char* problem(const GoTo& go)
        {
            if (!usable(go.point))
            {
                return "GoTo with an invalid position";
            }
            return go.speed <= 0.0 || std::isinf(go.speed) ? "GoTo with an invalid speed" : nullptr;
        }
        const char* problem(const Land&)
        {
            return nullptr;
        }

        bool give(flecs::entity e, std::vector<Order> orders, bool append)
        {
            if (!e || !e.is_alive())
            {
                std::fprintf(stderr, "fm::ecs: orders for an entity that does not exist\n");
                return false;
            }
            const std::shared_ptr<OrderBook::Data> book = book_of(e.world());
            if (!book)
            {
                std::fprintf(stderr, "fm::ecs: %s: no orders without the flight module, call connect() or load() first\n", name_of(e).c_str());
                return false;
            }
            for (const Order& o : orders)
            {
                if (const char* what = std::visit([](const auto& order) { return problem(order); }, o))
                {
                    std::fprintf(stderr, "fm::ecs: %s: %s, orders ignored\n", name_of(e).c_str(), what);
                    return false;
                }
            }
            const std::lock_guard lock(book->mutex);
            Queue& queue = book->queues[e.id()];
            if (!append)
            {
                queue.orders.clear();
                queue.started = false;
            }
            for (Order& o : orders)
            {
                queue.orders.push_back(std::move(o));
            }
            return true;
        }
    } // namespace

    bool add_runway(const flecs::world& world, std::string_view name, const GeoPoint& threshold, double true_heading_deg, double length)
    {
        const std::shared_ptr<OrderBook::Data> book = book_of(world);
        const char* why = nullptr;
        if (!book)
        {
            why = "the flight module is not loaded";
        }
        else if (normalized_name(name).empty())
        {
            why = "its name has no letters or digits";
        }
        else if (!usable(threshold) || !std::isfinite(threshold.altitude) || !std::isfinite(true_heading_deg) || !(length >= 0.0) || std::isinf(length))
        {
            why = "invalid position, heading or length";
        }
        if (why)
        {
            std::fprintf(stderr, "fm::ecs::add_runway: '%.*s' not added, %s\n", static_cast<int>(name.size()), name.data(), why);
            return false;
        }
        NamedRunway runway { std::string(name), threshold, true_heading_deg, length };
        const std::lock_guard lock(book->mutex);
        if (const NamedRunway* same = find(*book, name))
        {
            book->runways[static_cast<std::size_t>(same - book->runways.data())] = std::move(runway);
        }
        else
        {
            book->runways.push_back(std::move(runway));
        }
        return true;
    }

    std::optional<NamedRunway> find_runway(const flecs::world& world, std::string_view name)
    {
        const std::shared_ptr<OrderBook::Data> book = book_of(world);
        if (!book)
        {
            return std::nullopt;
        }
        const std::lock_guard lock(book->mutex);
        const NamedRunway* r = find(*book, name);
        return r ? std::optional<NamedRunway>(*r) : std::nullopt;
    }

    bool order(flecs::entity e, std::vector<Order> orders)
    {
        return give(e, std::move(orders), false);
    }

    bool then(flecs::entity e, std::vector<Order> orders)
    {
        return give(e, std::move(orders), true);
    }

    void cancel_orders(flecs::entity e)
    {
        if (!e)
        {
            return;
        }
        if (const std::shared_ptr<OrderBook::Data> book = book_of(e.world()))
        {
            const std::lock_guard lock(book->mutex);
            book->queues.erase(e.id());
        }
    }

    std::vector<Order> orders(flecs::entity e)
    {
        if (!e)
        {
            return {};
        }
        const std::shared_ptr<OrderBook::Data> book = book_of(e.world());
        if (!book)
        {
            return {};
        }
        const std::lock_guard lock(book->mutex);
        const auto found = book->queues.find(e.id());
        if (found == book->queues.end())
        {
            return {};
        }
        return { found->second.orders.begin(), found->second.orders.end() };
    }

    namespace detail
    {
        void register_orders(flecs::world& world)
        {
            world.component<OrderBook>();
            if (!world.try_get<OrderBook>())
            {
                world.set<OrderBook>({ std::make_shared<OrderBook::Data>() });
            }
            // Works on many entities and removes components (declared, so that the systems after
            // it see them gone): single threaded.
            world.system("OrderSystem")
                .kind(flecs::OnUpdate)
                .with<FlightSequence>()
                .write()
                .with<FollowLeader>()
                .write()
                .run([](flecs::iter& it) {
                    run_orders(it.world());
                    while (it.next())
                    {
                    }
                });
        }
    } // namespace detail

} // namespace fm::ecs
