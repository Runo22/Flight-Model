#include "fm/ecs/orders.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <map>
#include <mutex>

#include "fm/ecs/catalogue.hpp"
#include "fm/flight_plan.hpp"
#include "fm/names.hpp"
#include "stage.hpp"

namespace fm::ecs
{

    namespace
    {
        constexpr double kAirfieldRadius = 3000.0;      // m around the runway: on its airfield
        constexpr double kAssumedRunwayLength = 2500.0; // m, when unknown
        // Fixed-wing followers orbit over leaders slower than this, in stall speeds (they fly 1.3
        // at least), and fall in behind them again from the second one on.
        constexpr double kTooSlow = 1.35;
        constexpr double kFastEnough = 1.5;
        constexpr double kOverheadHeight = 1000.0; // m over the leader at least, when no height is given
        constexpr double kWatchTime = 3.0;         // s until the speed of a leader is known
        constexpr double kGroundVehicle = 15.0;    // m above the ground: still something on the ground
        constexpr std::size_t kEventsKept = 1000;

        struct Queue
        {
            std::deque<Order> orders;
            // The command of the first order was given to the agent.
            bool started = false;
            // FlightController::generation of the agent it was given to.
            std::uint32_t generation = 0;
            // The runway the agent was last sent to land on, as normalized_name().
            std::string landing_on;
            // Took off and was not sent anywhere yet: only as high as the climb-out, so a flight
            // without an altitude needs one. Outlives the orders.
            bool climbed_out = false;
            // The first order as in its Started event, and whose it is. Empty = not logged yet.
            std::string running;
            std::string name;

            // Lasting orders: whether the aircraft is there, and for how long it has been.
            bool there = false;
            double elapsed = 0.0; // s
            // Follow / Formation.
            enum class Escort
            {
                None,
                Slot,
                Overhead, // orbiting over the leader
            } escort = Escort::None;
            FormationSlot slot {};
            Vec3 overhead {}; // center of the orbit (Loiter too)
            AltitudeRef loiter_ref = AltitudeRef::Absolute;
            FollowLeader track {}; // the leader's velocity estimate
            double watched = 0.0;  // s, time for that estimate to settle

            // The first order is to be begun (again).
            void restart()
            {
                started = false;
                there = false;
                elapsed = 0.0;
                escort = Escort::None;
                track = {};
                watched = 0.0;
            }
        };
    } // namespace

    struct OrderBook::Data
    {
        struct Entry : NamedRunway
        {
            std::string key; // normalized_name(name)
        };
        std::mutex mutex;
        std::vector<Entry> runways;
        std::map<flecs::entity_t, Queue> queues; // ordered: the same run every time
        std::deque<OrderEvent> events;
        std::uint64_t last_event = 0;

        // The event log; the mutex is locked.
        void log(const flecs::world& world, flecs::entity_t e, const Queue& queue, OrderEventType type, std::string text = {})
        {
            events.push_back({ ++last_event, world.get_info()->world_time_total, e, queue.name, type, queue.running, std::move(text) });
            if (events.size() > kEventsKept)
            {
                events.pop_front();
            }
        }
        // The first order is being carried out, since this frame or an earlier one.
        void start(flecs::entity e, Queue& queue)
        {
            if (queue.running.empty())
            {
                queue.running = to_string(queue.orders.front());
                queue.name = display_name(e);
                log(e.world(), e.id(), queue, OrderEventType::Started);
            }
        }
        // It ends, if one had started.
        void end(const flecs::world& world, flecs::entity_t e, Queue& queue, OrderEventType type, std::string text = {})
        {
            if (!queue.running.empty())
            {
                log(world, e, queue, type, std::move(text));
                queue.running.clear();
            }
        }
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

        // Whether `wanted` (a normalized_name) is made of whole words of `name`, not just of its
        // runway number.
        bool has_words(std::string_view name, const std::string& wanted)
        {
            if (wanted.empty() || (wanted.front() >= '0' && wanted.front() <= '9'))
            {
                return false;
            }
            constexpr std::string_view kSeparators = " -_/(),.";
            for (std::size_t begin = name.find_first_not_of(kSeparators); begin < name.size();)
            {
                std::size_t end = begin;
                std::string words;
                while (end < name.size() && words.size() < wanted.size())
                {
                    end = std::min(name.find_first_of(kSeparators, name.find_first_not_of(kSeparators, end)), name.size());
                    words = normalized_name(name.substr(begin, end - begin));
                }
                if (words == wanted)
                {
                    return true;
                }
                begin = name.find_first_not_of(kSeparators, std::min(name.find_first_of(kSeparators, begin), name.size()));
            }
            return false;
        }

        // The runway called `name`, else the first one of the airport called so.
        const OrderBook::Data::Entry* find(const OrderBook::Data& book, std::string_view name)
        {
            const std::string wanted = normalized_name(name);
            for (const OrderBook::Data::Entry& r : book.runways)
            {
                if (r.key == wanted)
                {
                    return &r;
                }
            }
            for (const OrderBook::Data::Entry& r : book.runways)
            {
                if (has_words(r.name, wanted))
                {
                    return &r;
                }
            }
            return nullptr;
        }

        Runway local_runway(const GeoProjection& projection, const NamedRunway& r)
        {
            const Vec3 start = projection.to_local(r.threshold);
            return { start, projection.grid_heading(deg2rad(r.heading), start) };
        }

        // Horizontal distance of `position` from the runway, 0 on its centerline.
        double distance_from_runway(const GeoProjection& projection, const NamedRunway& r, const Vec3& position)
        {
            const Runway runway = local_runway(projection, r);
            const Vec2 dir = heading_vector(runway.heading);
            const Vec2 at = position.xy() - runway.start.xy();
            const double length = r.length > 0.0 ? r.length : kAssumedRunwayLength;
            return (at - dir * std::clamp(dot(at, dir), 0.0, length)).length();
        }

        // Whom a Follow or Formation is about, else 0.
        flecs::entity_t leader_of(const Order& order)
        {
            const Follow* follow = std::get_if<Follow>(&order);
            const Formation* formation = std::get_if<Formation>(&order);
            return follow ? follow->leader.id() : formation ? formation->leader.id()
                                                            : 0;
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
            double dt; // s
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
                return local_runway(projection, r);
            }

            // Horizontal distance from the runway, 0 on its centerline.
            double distance_from(const NamedRunway& r) const
            {
                return distance_from_runway(projection, r, agent.state().position);
            }

            // The runway of the airfield the aircraft stands on: the closest one, of the two
            // directions of a runway the one the aircraft is pointing in. With a `name`: only
            // of the airport called so.
            const NamedRunway* runway_here(std::string_view name = {}) const
            {
                const std::string airport = normalized_name(name);
                const NamedRunway* best = nullptr;
                double best_score = std::numeric_limits<double>::infinity();
                for (const NamedRunway& r : book.runways)
                {
                    if (!airport.empty() && !has_words(r.name, airport))
                    {
                        continue;
                    }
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
                    // As far within a meter: another direction of the same one, the first counts.
                    if (!best || distance_from(r) < distance_from(*best) - 1.0)
                    {
                        best = &r;
                    }
                }
                return best;
            }

            // The point of a GoTo or Loiter in the local frame, with its altitude filled in.
            template <typename Flight>
            Vec3 target(const Flight& go, AltitudeRef& ref) const
            {
                GeoPoint point = go.point;
                if (!std::isfinite(point.latitude))
                { // Loiter here
                    const GeoPoint here = projection.to_geo(agent.state().position);
                    point.latitude = here.latitude;
                    point.longitude = here.longitude;
                }
                ref = go.altitude_ref;
                if (std::isfinite(point.altitude) && ref != AltitudeRef::Keep)
                {
                    return projection.to_local(point);
                }
                point.altitude = 0.0;
                Vec3 p = projection.to_local(point);
                ref = AltitudeRef::Keep;
                if (on_ground() || queue.climbed_out)
                {
                    ref = AltitudeRef::Absolute;
                    const FlightState& s = agent.state();
                    const double ground = s.position.z - (std::isfinite(s.height_above_terrain) ? s.height_above_terrain : 0.0);
                    p.z = cruise_altitude(agent, (p.xy() - s.position.xy()).length(), ground);
                }
                return p;
            }

            template <typename Flight>
            GoToOptions options(const Flight& go, AltitudeRef ref) const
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
            template <typename Flight>
            Route route_to(const Flight& go) const
            {
                Waypoint w;
                w.position = target(go, w.altitude_ref);
                const GoToOptions o = options(go, w.altitude_ref);
                w.speed = o.speed;
                w.speed_ref = o.speed_ref;
                w.fly_over = true;
                Route route;
                route.waypoints.push_back(w);
                route.on_end = o.on_arrival;
                route.vertical = o.vertical;
                return route;
            }
            std::optional<Route> route_after_takeoff(const Order& next) const
            {
                if (const GoTo* go = std::get_if<GoTo>(&next))
                {
                    return route_to(*go);
                }
                if (const Loiter* loiter = std::get_if<Loiter>(&next))
                {
                    return route_to(*loiter);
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
                    if (r && !runway.empty() && normalized_name(r->name) != normalized_name(runway))
                    {
                        const NamedRunway* closest = runway_here(runway); // an airport: any of its runways
                        r = closest ? closest : r;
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
                queue.climbed_out = true;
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
                else if (progress == Progress::Done && queue.started && (!next || std::holds_alternative<Wait>(*next)))
                {
                    agent.hover(); // nothing else to do: wait over the airfield
                }
                return progress;
            }

            // In the air for the first order; ships always are.
            Progress airborne()
            {
                return ship() ? Progress::Done : take_off({}, &queue.orders.front());
            }

            bool last() const
            {
                return queue.orders.size() == 1;
            }

            // A lasting order once the aircraft is there.
            Progress last_for(double seconds)
            {
                queue.elapsed += dt;
                const bool over = std::isfinite(seconds) ? queue.elapsed >= seconds : !last();
                return over ? Progress::Done : Progress::Running;
            }

            Progress carry_out(const Wait& order)
            {
                return last_for(order.seconds);
            }

            Progress carry_out(const Hold& order)
            {
                if (!queue.started)
                {
                    if (const Progress progress = airborne(); progress != Progress::Done)
                    {
                        return progress;
                    }
                    leave_formation();
                    agent.use_default_speed();
                    const FlightState& s = agent.state();
                    const double course = std::isfinite(order.heading) ? projection.grid_heading(deg2rad(order.heading), s.position) : s.attitude.heading;
                    queue.climbed_out = false;
                    agent.hold(course, order.altitude, order.speed, std::isfinite(order.altitude) ? order.altitude_ref : AltitudeRef::Keep, order.speed_ref);
                    queue.started = true;
                }
                const Progress progress = last_for(order.seconds);
                if (progress == Progress::Done && last())
                {
                    agent.hover();
                }
                return progress;
            }

            Progress carry_out(const Loiter& order)
            {
                if (!queue.started)
                {
                    if (const Progress progress = airborne(); progress != Progress::Done)
                    {
                        return progress;
                    }
                    leave_formation();
                    agent.use_default_speed();
                    AltitudeRef ref = AltitudeRef::Absolute;
                    const Vec3 point = target(order, ref);
                    queue.overhead = point;
                    queue.loiter_ref = ref;
                    agent.go_to(point, options(order, ref));
                    queue.started = true;
                    queue.climbed_out = false;
                }
                if (!queue.there)
                {
                    // Into the orbit from outside instead of over its center.
                    const FlightState& s = agent.state();
                    const double speed = s.velocity.xy().length();
                    const double radius = order.radius > 0.0 ? order.radius : agent.fixed_wing() ? 0.2 * speed * speed
                                                                                                 : 0.0;
                    const double distance = (s.position.xy() - queue.overhead.xy()).length();
                    if (agent.mode() == FlightMode::GoTo && distance > 2.0 * radius)
                    {
                        return Progress::Running;
                    }
                    agent.loiter(queue.overhead, order.radius, order.clockwise, queue.loiter_ref);
                    queue.there = true;
                }
                return last_for(order.seconds);
            }

            // --- Following -------------------------------------------------------------------

            // The distance `v` keeps to others at least.
            static double separation(const FlightAgent& v)
            {
                return v.fixed_wing() ? v.fixed_wing()->params().formation_min_separation : v.rotorcraft() ? v.rotorcraft()->params().formation_min_separation
                                                                                                           : v.ship()->params().formation_min_separation;
            }

            // One that suits `agent` and the leader.
            double separation_from(const FlightAgent* leader) const
            {
                const double own = separation(agent);
                if (!leader)
                {
                    return own;
                }
                if (leader->kind() == VehicleKind::Ship && !ship())
                {
                    return std::max(own, 60.0); // clear of the hull
                }
                return std::max(own, separation(*leader));
            }

            // Whether the leader, its leader ... is this entity.
            bool in_a_circle(flecs::entity_t leader) const
            {
                for (std::size_t i = 0; leader && i <= book.queues.size(); ++i)
                {
                    if (leader == e.id())
                    {
                        return true;
                    }
                    const auto found = book.queues.find(leader);
                    leader = found == book.queues.end() || found->second.orders.empty() ? 0 : leader_of(found->second.orders.front());
                }
                return false;
            }

            // Another aircraft with orders is taking off from this airfield.
            bool runway_in_use() const
            {
                for (const auto& [id, other] : book.queues)
                {
                    const flecs::entity o(e.world(), id);
                    if (id == e.id() || !o.is_alive())
                    {
                        continue;
                    }
                    const FlightController* fc = o.try_get<FlightController>();
                    if (fc && fc->agent && fc->agent->mode() == FlightMode::Takeoff && fc->agent->state().on_ground && (fc->agent->state().position - agent.state().position).length() < kAirfieldRadius)
                    {
                        return true;
                    }
                }
                return false;
            }

            // Follow and Formation: `slot` for a leader in the air, `height` over one on the ground.
            template <typename SlotFor>
            Progress escort(const flecs::entity& ordered_leader, double height, double seconds, SlotFor&& slot_for)
            {
                const flecs::entity leader(e.world(), ordered_leader.id());
                if (!leader.is_alive())
                {
                    if (!on_ground() && queue.escort != Queue::Escort::None)
                    {
                        leave_formation();
                        agent.hover();
                    }
                    return Progress::Done;
                }
                if (in_a_circle(leader.id()))
                {
                    return fail("it would follow itself");
                }
                queue.track.leader = leader;
                const std::optional<LeaderState> state = detail::leader_state(e.world(), queue.track, dt);
                const FlightController* fc = leader.try_get<FlightController>();
                const FlightAgent* other = fc && fc->agent ? &*fc->agent : nullptr;
                const bool flies = other && other->kind() != VehicleKind::Ship;

                if (!ship())
                {
                    // A parked wingman leaves after its leader, one at a time.
                    if (standing() && (!state || (flies && other->state().on_ground) || (agent.fixed_wing() && runway_in_use())))
                    {
                        return Progress::Running;
                    }
                    if (const Progress progress = take_off({}, nullptr); progress != Progress::Done)
                    {
                        return progress;
                    }
                }
                queue.started = true;
                if (!state)
                {
                    if (queue.escort != Queue::Escort::Overhead)
                    {
                        leave_formation();
                        agent.hover();
                        queue.escort = Queue::Escort::Overhead;
                        queue.overhead = agent.state().position;
                    }
                    return Progress::Running;
                }
                queue.watched += dt;
                queue.climbed_out = false;

                const FlightState& s = agent.state();
                const double distance = (state->position.xy() - s.position.xy()).length();
                const double ground = std::isfinite(s.height_above_terrain) ? s.position.z - s.height_above_terrain : -std::numeric_limits<double>::infinity();
                const bool grounded = flies ? other->state().on_ground : other || state->position.z - ground < kGroundVehicle;
                bool overhead = false;
                if (const FixedWingAgent* plane = agent.fixed_wing())
                {
                    const double stall = plane->stall_speed(isa(s.position.z).density, false);
                    const double limit = queue.escort == Queue::Escort::Slot ? kTooSlow : kFastEnough;
                    const bool busy = flies && (grounded || other->mode() == FlightMode::Takeoff || other->mode() == FlightMode::Land);
                    overhead = busy || state->velocity.xy().length() < limit * stall;
                }

                bool there = false;
                if (overhead)
                {
                    const bool begins = queue.escort != Queue::Escort::Overhead;
                    if (begins)
                    {
                        leave_formation();
                        agent.use_default_speed();
                        queue.overhead.z = std::max(s.position.z, std::max(state->position.z, ground) + std::max(agent.fixed_wing()->params().takeoff_climb_height, kOverheadHeight));
                        queue.escort = Queue::Escort::Overhead;
                    }
                    if (begins || (queue.overhead.xy() - state->position.xy()).length() > 50.0)
                    {
                        queue.overhead.x = state->position.x;
                        queue.overhead.y = state->position.y;
                        const double altitude = std::isfinite(height) ? state->position.z + height : queue.overhead.z;
                        agent.loiter({ queue.overhead.x, queue.overhead.y, altitude }, 0.0, true, AltitudeRef::Absolute);
                    }
                    const double speed = s.velocity.xy().length();
                    there = distance < std::max(0.3 * speed * speed, 500.0);
                }
                else
                {
                    FormationSlot slot = slot_for(other);
                    if (std::isfinite(height))
                    {
                        slot.offset.z = height;
                    }
                    else if (const RotorcraftAgent* heli = agent.rotorcraft(); heli && grounded)
                    {
                        slot.offset.z = std::max(2.0 * heli->params().takeoff_height, 20.0);
                    }
                    if (queue.escort != Queue::Escort::Slot || (slot.offset - queue.slot.offset).length() > 1.0)
                    {
                        leave_formation();
                        agent.use_default_speed();
                        if (!follow(e, leader, slot))
                        {
                            return fail("cannot follow " + display_name(leader));
                        }
                        queue.escort = Queue::Escort::Slot;
                        queue.slot = slot;
                    }
                    const double heading = std::isfinite(state->heading) ? state->heading : heading_of(state->velocity.xy());
                    const Vec2 ahead = heading_vector(heading);
                    const Vec2 place = state->position.xy() + right_of(ahead) * slot.offset.x + ahead * slot.offset.y;
                    there = (place - s.position.xy()).length() < std::max(2.0 * separation_from(other), 30.0);
                }
                if (!queue.there)
                {
                    queue.there = there && queue.watched > kWatchTime;
                    if (!queue.there)
                    {
                        return Progress::Running;
                    }
                }
                const Progress progress = last_for(seconds);
                if (progress == Progress::Done && last())
                {
                    leave_formation();
                    agent.hover();
                }
                return progress;
            }

            Progress carry_out(const Follow& order)
            {
                return escort(order.leader, order.height, order.seconds, [&](const FlightAgent* leader) {
                    return formation::trail(0, order.distance > 0.0 ? order.distance : 4.0 * separation_from(leader));
                });
            }

            Progress carry_out(Formation& order)
            {
                if (order.number <= 0)
                {
                    order.number = free_place(order.leader.id());
                }
                return escort(order.leader, kUnknown, order.seconds, [&](const FlightAgent* leader) {
                    const double spacing = order.spacing > 0.0 ? order.spacing : 2.0 * separation_from(leader);
                    const int index = order.number - 1;
                    switch (order.shape)
                    {
                    case FormationShape::EchelonRight:
                        return formation::echelon_right(index, spacing);
                    case FormationShape::EchelonLeft:
                        return formation::echelon_left(index, spacing);
                    case FormationShape::LineAbreast:
                        return formation::line_abreast(index, spacing);
                    case FormationShape::Trail:
                        return formation::trail(index, spacing);
                    case FormationShape::Vic:
                        break;
                    }
                    return formation::vic(index, spacing);
                });
            }

            // The lowest number no other wingman of `leader` has.
            int free_place(flecs::entity_t leader) const
            {
                std::vector<int> taken;
                for (const auto& [id, other] : book.queues)
                {
                    const Formation* f = id == e.id() || other.orders.empty() ? nullptr : std::get_if<Formation>(&other.orders.front());
                    if (f && f->leader.id() == leader)
                    {
                        taken.push_back(f->number);
                    }
                }
                int number = 1;
                while (std::find(taken.begin(), taken.end(), number) != taken.end())
                {
                    ++number;
                }
                return number;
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
                queue.climbed_out = false;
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
                if (r)
                {
                    order.runway = r->name; // of an airport: stays with this one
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
                queue.climbed_out = false;
                return Progress::Running;
            }
        };

        // Follow and Formation have to look after the aircraft all the time (the leader may land or
        // slow down), so waiting behind an unlimited one is part of it.
        void wait_in_escort(Queue& queue)
        {
            const Wait* wait = queue.orders.size() > 1 ? std::get_if<Wait>(&queue.orders[1]) : nullptr;
            Follow* follow = std::get_if<Follow>(&queue.orders.front());
            Formation* formation = std::get_if<Formation>(&queue.orders.front());
            double* seconds = follow ? &follow->seconds : formation ? &formation->seconds
                                                                    : nullptr;
            if (!wait || !seconds || std::isfinite(*seconds))
            {
                return;
            }
            *seconds = wait->seconds;
            queue.elapsed = 0.0;
            queue.orders.erase(queue.orders.begin() + 1);
        }

        void carry_out_orders(flecs::entity e, FlightController& fc, const GeoProjection& projection, OrderBook::Data& book, Queue& queue, double dt)
        {
            FlightAgent& agent = *fc.agent;
            if (queue.generation != fc.generation)
            {
                // Another agent than the one that got the command (attached again).
                queue.generation = fc.generation;
                queue.restart();
                queue.landing_on.clear();
                queue.climbed_out = false;
            }
            Turn turn { e, agent, projection, book, queue, dt, {} };
            while (!queue.orders.empty())
            {
                wait_in_escort(queue);
                book.start(e, queue);
                Progress progress = agent.state().phase == FlightPhase::TerrainContact && !turn.ship()
                    ? turn.fail("it touched the ground outside of a landing")
                    : std::visit([&](auto& order) { return turn.carry_out(order); }, queue.orders.front());
                if (progress == Progress::Running)
                {
                    return;
                }
                queue.restart();
                if (progress == Progress::Failed)
                {
                    std::fprintf(stderr, "fm::ecs: %s: %s, orders dropped\n", queue.name.c_str(), turn.error.c_str());
                    book.end(e.world(), e.id(), queue, OrderEventType::Failed, turn.error);
                    queue.orders.clear();
                    if (!turn.on_ground() && agent.mode() == FlightMode::Cruise)
                    {
                        agent.hover(); // not straight on for ever
                    }
                    return;
                }
                book.end(e.world(), e.id(), queue, OrderEventType::Finished);
                queue.orders.pop_front();
            }
        }

        void run_orders(const flecs::world& world, double frame_time)
        {
            const std::shared_ptr<OrderBook::Data> book = book_of(world);
            const GeoProjection* projection = geo(world);
            if (!book || !projection || is_paused(world))
            {
                return;
            }
            const FlightSettings* settings = world.try_get<FlightSettings>();
            const double dt = settings ? std::min(frame_time, settings->max_step) : frame_time; // as simulated
            const std::lock_guard lock(book->mutex);
            for (auto it = book->queues.begin(); it != book->queues.end();)
            {
                const flecs::entity e(world, it->first);
                if (!e.is_alive())
                {
                    book->end(world, it->first, it->second, OrderEventType::Cancelled, "the entity was deleted");
                    it = book->queues.erase(it);
                    continue;
                }
                FlightController* fc = e.try_get_mut<FlightController>();
                if (fc && fc->agent && !e.has<Paused>() && !it->second.orders.empty())
                {
                    if (e.has<FlightSequence>())
                    {
                        // Its flight takeoff or landing ends; not waiting for a release any more.
                        e.remove<FlightSequence>();
                        fc->agent->release_takeoff();
                    }
                    carry_out_orders(e, *fc, *projection, *book, it->second, dt);
                    if (it->second.orders.empty() && !it->second.climbed_out)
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
        bool usable_speed(double speed)
        {
            return !(speed <= 0.0) && !std::isinf(speed); // NaN = default
        }
        bool usable_time(double seconds)
        {
            return !(seconds < 0.0) && !std::isinf(seconds); // NaN = no limit
        }
        bool usable_size(double meters)
        {
            return meters >= 0.0 && std::isfinite(meters); // 0 = default
        }
        const char* problem(const Takeoff&, flecs::entity)
        {
            return nullptr;
        }
        const char* problem(const GoTo& go, flecs::entity)
        {
            if (!usable(go.point))
            {
                return "GoTo with an invalid position";
            }
            return usable_speed(go.speed) ? nullptr : "GoTo with an invalid speed";
        }
        const char* problem(const Land&, flecs::entity)
        {
            return nullptr;
        }
        const char* problem(const Loiter& o, flecs::entity)
        {
            const bool here = std::isnan(o.point.latitude) && std::isnan(o.point.longitude) && !std::isinf(o.point.altitude);
            return (here || usable(o.point)) && usable_size(o.radius) && usable_time(o.seconds) && usable_speed(o.speed) ? nullptr : "Loiter with invalid values";
        }
        const char* problem(const Hold& o, flecs::entity)
        {
            return !std::isinf(o.heading) && !std::isinf(o.altitude) && usable_time(o.seconds) && usable_speed(o.speed) ? nullptr : "Hold with invalid values";
        }
        const char* problem(const Wait& o, flecs::entity)
        {
            return std::isfinite(o.seconds) && o.seconds >= 0.0 ? nullptr : "Wait without a valid time";
        }
        const char* problem_with_leader(flecs::entity leader, flecs::entity e)
        {
            if (!leader || !leader.is_alive())
            {
                return "following an entity that does not exist";
            }
            return leader.id() == e.id() ? "following itself" : nullptr;
        }
        const char* problem(const Follow& o, flecs::entity e)
        {
            return !usable_size(o.distance) || std::isinf(o.height) || !usable_time(o.seconds) ? "Follow with invalid values" : problem_with_leader(o.leader, e);
        }
        const char* problem(const Formation& o, flecs::entity e)
        {
            return !usable_size(o.spacing) || o.number < 0 || !usable_time(o.seconds) ? "Formation with invalid values" : problem_with_leader(o.leader, e);
        }

        std::string give(flecs::entity e, std::vector<Order> orders, bool append)
        {
            if (!e || !e.is_alive())
            {
                return "the entity does not exist";
            }
            const flecs::world world = e.world().get_world(); // not the stage of a system
            const std::shared_ptr<OrderBook::Data> book = book_of(world);
            if (!book)
            {
                return "no orders without the flight module, call connect() or load() first";
            }
            for (Order& o : orders)
            {
                if (const char* what = std::visit([e](const auto& order) { return problem(order, e); }, o))
                {
                    return what;
                }
                std::visit([&](auto& order) {
                    if constexpr (requires { order.leader; })
                    {
                        order.leader = flecs::entity(world, order.leader.id());
                    }
                },
                           o);
            }
            const std::lock_guard lock(book->mutex);
            Queue& queue = book->queues[e.id()];
            if (!append)
            {
                // Given again what it is doing, maybe every frame: no news.
                if (orders.empty() || to_string(orders.front()) != queue.running)
                {
                    book->end(world, e.id(), queue, OrderEventType::Cancelled, "replaced");
                }
                const flecs::entity_t leader = orders.empty() || queue.orders.empty() ? 0 : leader_of(queue.orders.front());
                if (leader && leader == leader_of(orders.front()))
                {
                    // Still the same leader: stays with it (and in its place) without joining again.
                    const Formation* had = std::get_if<Formation>(&queue.orders.front());
                    Formation* gets = std::get_if<Formation>(&orders.front());
                    if (had && gets && gets->number == 0)
                    {
                        gets->number = had->number;
                    }
                    queue.elapsed = 0.0;
                }
                else
                {
                    queue.restart();
                }
                queue.orders.clear();
            }
            for (Order& o : orders)
            {
                queue.orders.push_back(std::move(o));
            }
            return {};
        }

        bool give_or_print(flecs::entity e, std::vector<Order> orders, bool append)
        {
            const std::string why = give(e, std::move(orders), append);
            if (!why.empty())
            {
                std::fprintf(stderr, "fm::ecs: %s: %s, orders ignored\n", display_name(e).c_str(), why.c_str());
            }
            return why.empty();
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
        OrderBook::Data::Entry runway { { std::string(name), threshold, true_heading_deg, length }, normalized_name(name) };
        const std::lock_guard lock(book->mutex);
        const auto same = std::find_if(book->runways.begin(), book->runways.end(), [&](const auto& r) { return r.key == runway.key; });
        if (same != book->runways.end())
        {
            *same = std::move(runway);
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

    std::vector<NamedRunway> runways(const flecs::world& world)
    {
        return detail::runways({ book_of(world) });
    }

    bool order(flecs::entity e, std::vector<Order> orders)
    {
        return give_or_print(e, std::move(orders), false);
    }

    bool then(flecs::entity e, std::vector<Order> orders)
    {
        return give_or_print(e, std::move(orders), true);
    }

    std::string give_orders(flecs::entity e, std::vector<Order> orders, bool append)
    {
        return give(e, std::move(orders), append);
    }

    bool form_up(flecs::entity leader, const std::vector<flecs::entity>& wingmen, FormationShape shape, double spacing)
    {
        bool all = true;
        int number = 1;
        for (const flecs::entity& e : wingmen)
        {
            all = order(e, Formation { leader, shape, number++, spacing }) && all;
        }
        return all;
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
            if (const auto found = book->queues.find(e.id()); found != book->queues.end())
            {
                book->end(e.world(), e.id(), found->second, OrderEventType::Cancelled, "cancelled");
                book->queues.erase(found);
            }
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

    std::vector<OrderEvent> order_events(const flecs::world& world, std::uint64_t after)
    {
        return detail::order_events({ book_of(world) }, after);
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
                .with<FlightController>()
                .read()
                .run([](flecs::iter& it) {
                    run_orders(detail::stage_of(it), it.delta_time());
                    while (it.next())
                    {
                    }
                });
        }

        std::optional<double> airfield_elevation(const flecs::world& world, const Vec3& at)
        {
            const std::shared_ptr<OrderBook::Data> book = book_of(world);
            const GeoProjection* projection = geo(world);
            if (!book || !projection)
            {
                return std::nullopt;
            }
            const std::lock_guard lock(book->mutex);
            std::optional<double> elevation;
            double closest = kAirfieldRadius;
            for (const NamedRunway& r : book->runways)
            {
                if (const double distance = distance_from_runway(*projection, r, at); distance <= closest)
                {
                    closest = distance;
                    elevation = r.threshold.altitude;
                }
            }
            return elevation;
        }

        std::vector<NamedRunway> runways(const OrderBook& book)
        {
            if (!book.data)
            {
                return {};
            }
            const std::lock_guard lock(book.data->mutex);
            return { book.data->runways.begin(), book.data->runways.end() };
        }

        std::vector<OrderEvent> order_events(const OrderBook& book, std::uint64_t after)
        {
            if (!book.data)
            {
                return {};
            }
            const std::lock_guard lock(book.data->mutex);
            const std::deque<OrderEvent>& events = book.data->events;
            const auto first = std::find_if(events.begin(), events.end(), [&](const OrderEvent& e) { return e.number > after; });
            return { first, events.end() };
        }

        void each_with_orders(const flecs::world& world, const std::function<void(flecs::entity, const std::deque<Order>&)>& visit)
        {
            const std::shared_ptr<OrderBook::Data> book = book_of(world);
            if (!book)
            {
                return;
            }
            const std::lock_guard lock(book->mutex);
            for (const auto& [id, queue] : book->queues)
            {
                const flecs::entity e(world, id);
                if (e.is_alive() && !queue.orders.empty())
                {
                    visit(e, queue.orders);
                }
            }
        }
    } // namespace detail

} // namespace fm::ecs
