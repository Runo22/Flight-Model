#include "fm/rotorcraft.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "fm/guidance.hpp"

namespace fm
{

    namespace
    {
        constexpr double kMaxSubstep = 0.01; // s
        constexpr double kNoGround = -1e9;
        constexpr double kFormationGain = 0.8;   // 1/s, slot error -> velocity (with feedforward)
        constexpr double kAltitudeGain = 0.8;    // 1/s
        constexpr double kCrossTrackGain = 0.5;  // 1/s
        constexpr double kVerticalTau = 0.5;     // s, vertical speed response
        constexpr double kAttitudeRateMax = 6.0; // rad/s, roll/pitch rate limit
        constexpr double kYawTau = 0.5;          // s
        constexpr double kLeaderTimeout = 2.0;   // s
        constexpr double kHardImpactSpeed = 3.0; // m/s, faster ground contact counts as a crash
        constexpr double kTurnSpeed = 15.0;      // m/s, banked turns above this speed (helicopters)
        // Deck landing: approach to a gate astern of the spot, then over the spot and down.
        constexpr double kDeckGateDistance = 60.0;   // m astern of the spot
        constexpr double kDeckGateHeight = 10.0;     // m above the hover height
        constexpr double kDeckGateRadius = 15.0;     // m, gate reached
        constexpr double kDeckNearDistance = 100.0;  // m from the gate: nose to the deck heading
        constexpr double kDeckFloorDistance = 400.0; // m from the gate: terrain floor off (over the sea)
        constexpr double kDeckTranslateSpeed = 3.0;  // m/s relative to the deck, moving over the spot
        constexpr double kDeckAlignRadius = 1.0;     // m, over the spot

        // Rotor speed; helicopters start in rotor_start_time.
        constexpr double kRotorStopTime = 30.0; // s
        constexpr double kMotorStartTime = 0.3; // s, electric motors of multirotors
        constexpr double kMotorStopTime = 1.0;
    } // namespace

    RotorcraftAgent::RotorcraftAgent(RotorcraftParams params, const InitialConditions& ic)
        : p_(std::move(params))
        , terrain_(std::max(0.5, p_.cruise_speed * 0.25))
    {
        position_ = ic.position;
        attitude_.heading = wrap_2pi(ic.heading);
        yaw_target_ = attitude_.heading;
        course_target_ = attitude_.heading;
        course_anchor_ = position_.xy();
        speed_target_ = p_.cruise_speed;
        ground_reference_ = kNoGround;
        on_ground_ = ic.on_ground;
        hold_point_ = position_.xy();

        if (on_ground_)
        {
            ground_reference_ = ic.position.z;
            ground_reference_at_ = position_.xy();
            position_.z = ic.position.z + p_.gear_height;
            phase_ = FlightPhase::Parked;
            mode_ = FlightMode::Hover;
        }
        else
        {
            thrust_ = p_.mass * kGravity;
            phase_ = FlightPhase::Airborne;
            if (ic.speed > 0.5)
            {
                velocity_ = Vec3 { std::sin(attitude_.heading), std::cos(attitude_.heading), 0.0 } * std::min(ic.speed, p_.max_speed);
                speed_target_ = std::min(ic.speed, p_.max_speed);
                mode_ = FlightMode::Cruise;
            }
            else
            {
                mode_ = FlightMode::Hover;
            }
        }
        altitude_target_ = position_.z;
        resolved_altitude_target_ = position_.z;
        rotor_speed_.reset(!on_ground_, rotor_speed());
        update_output(isa(position_.z), {});
    }

    // --- Commands -------------------------------------------------------------------------

    void RotorcraftAgent::cruise()
    {
        const double gs = velocity_.xy().length();
        if (gs < 1.0)
        {
            hover();
            return;
        }
        hold(heading_of(velocity_.xy()), resolved_altitude_target_, gs);
    }

    void RotorcraftAgent::hold(double course, double altitude, double speed, AltitudeRef altitude_ref)
    {
        end_deck_operation();
        mode_ = FlightMode::Cruise;
        route_.clear();
        course_target_ = wrap_2pi(course);
        course_anchor_ = position_.xy();
        if (altitude_ref != AltitudeRef::Keep)
        {
            altitude_target_ = altitude;
            altitude_ref_ = altitude_ref;
        }
        set_speed(speed);
    }

    void RotorcraftAgent::set_speed(double speed)
    {
        if (std::isfinite(speed) && speed > 0.0)
        {
            speed_target_ = std::min(speed, p_.max_speed);
        }
    }

    void RotorcraftAgent::set_speed(double speed, SpeedRef ref)
    {
        if (std::isfinite(speed))
        {
            set_speed(true_airspeed(speed, ref, isa(position_.z)));
        }
    }

    void RotorcraftAgent::use_default_speed()
    {
        speed_target_ = p_.cruise_speed;
    }

    void RotorcraftAgent::hover()
    {
        if (on_ground_)
        {
            takeoff({});
            return;
        }
        end_deck_operation();
        mode_ = FlightMode::Hover;
        route_.clear();
        hold_point_ = position_.xy();
        hold_here_ = true;
        altitude_target_ = resolved_altitude_target_;
        altitude_ref_ = AltitudeRef::Absolute;
    }

    void RotorcraftAgent::go_to(const Vec3& point, const GoToOptions& options)
    {
        Route r;
        Waypoint wp;
        wp.position = point;
        wp.altitude_ref = options.altitude_ref;
        wp.speed = options.speed;
        wp.speed_ref = options.speed_ref;
        wp.fly_over = true;
        r.waypoints.push_back(wp);
        r.on_end = options.on_arrival;
        r.vertical = options.vertical;
        follow_route(std::move(r));
        if (mode_ == FlightMode::Route)
        {
            mode_ = FlightMode::GoTo;
        }
    }

    void RotorcraftAgent::follow_route(Route route)
    {
        if (route.waypoints.empty())
        {
            hover();
            return;
        }
        if (on_ground_)
        {
            TakeoffPlan plan;
            plan.then = std::move(route);
            takeoff(plan);
            return;
        }
        end_deck_operation();
        route_.start(std::move(route), position_, resolved_altitude_target_);
        hold_timer_ = 0.0;
        waiting_ = false;
        mode_ = FlightMode::Route;
    }

    void RotorcraftAgent::loiter(const Vec3& center, double radius, bool clockwise, AltitudeRef altitude_ref)
    {
        if (on_ground_)
        {
            Route r;
            Waypoint wp;
            wp.position = center;
            wp.altitude_ref = altitude_ref;
            r.waypoints.push_back(wp);
            r.on_end = EndBehavior::Loiter;
            r.loiter_radius = radius;
            follow_route(std::move(r));
            return;
        }
        end_deck_operation();
        route_.clear();
        if (altitude_ref != AltitudeRef::Keep)
        {
            altitude_target_ = center.z;
            altitude_ref_ = altitude_ref;
        }
        if (radius <= 0.0)
        {
            mode_ = FlightMode::Hover;
            hold_point_ = center.xy();
            hold_here_ = false;
            return;
        }
        mode_ = FlightMode::Loiter;
        loiter_center_ = center;
        loiter_radius_ = radius;
        loiter_clockwise_ = clockwise;
    }

    bool RotorcraftAgent::takeoff(const TakeoffPlan& plan)
    {
        if (!on_ground_ || phase_ == FlightPhase::TerrainContact)
        {
            return false;
        }
        takeoff_ = plan;
        ground_reference_ = ground_elevation();
        hold_point_ = position_.xy();
        mode_ = FlightMode::Takeoff;
        phase_ = FlightPhase::Parked; // until it lifts off, see begin_climb()
        route_.clear();
        begin_climb();
        return true;
    }

    void RotorcraftAgent::begin_climb()
    {
        if (!on_ground_ || mode_ != FlightMode::Takeoff || phase_ != FlightPhase::Parked || !rotor_ready())
        {
            return;
        }
        phase_ = FlightPhase::InitialClimb;
        if (deck_stage_ == DeckStage::OnDeck)
        {
            deck_stage_ = DeckStage::Takeoff;
        }
    }

    bool RotorcraftAgent::land()
    {
        if (on_ground_)
        {
            return false;
        }
        end_deck_operation();
        if (!terrain_.valid() && position_.z - p_.gear_height < ground_reference_)
        {
            ground_reference_ = 0.0; // lower than the ground last known, so that is not here
        }
        mode_ = FlightMode::Land;
        phase_ = FlightPhase::Landing;
        route_.clear();
        hold_point_ = position_.xy();
        return true;
    }

    bool RotorcraftAgent::land(const Runway& runway)
    {
        if (on_ground_)
        {
            return false;
        }
        Route r;
        Waypoint wp;
        wp.position = runway.start;
        wp.altitude_ref = AltitudeRef::Keep;
        wp.fly_over = true;
        r.waypoints.push_back(wp);
        r.on_end = EndBehavior::Land;
        r.runway = runway;
        follow_route(std::move(r));
        if (mode_ == FlightMode::Route)
        {
            mode_ = FlightMode::GoTo;
        }
        return true;
    }

    bool RotorcraftAgent::land_on(const DeckSpot& spot)
    {
        if (on_ground_)
        {
            return false;
        }
        deck_spot_ = spot;
        deck_stage_ = DeckStage::Approach;
        mode_ = FlightMode::Land;
        phase_ = FlightPhase::Approach;
        route_.clear();
        hold_point_ = position_.xy(); // waits here until the carrier's state arrives
        leader_tracker_.reset();
        leader_age_ = 0.0;
        return true;
    }

    void RotorcraftAgent::join_formation(const FormationSlot& slot)
    {
        if (on_ground_)
        {
            return;
        }
        end_deck_operation();
        mode_ = FlightMode::Formation;
        route_.clear();
        slot_ = slot;
        leader_tracker_.reset();
        leader_age_ = 0.0;
    }

    void RotorcraftAgent::set_leader_state(const LeaderState& leader)
    {
        leader_ = leader;
        leader_age_ = 0.0;
    }

    bool RotorcraftAgent::relocate(const Vec3& position, double heading)
    {
        const Relocation r = classify_relocation(position_, attitude_.heading, position, heading);
        motion_.reset();
        // Samples from far away say nothing about the slope here.
        if ((position - position_).xy().length() > 2.0 * terrain_.spacing())
        {
            terrain_.reset();
        }
        position_ = position;
        attitude_.heading = wrap_2pi(attitude_.heading + r.turn);
        yaw_target_ = wrap_2pi(yaw_target_ + r.turn);
        // The velocity turns with the vehicle (clockwise rotation by r.turn).
        const double c = std::cos(r.turn);
        const double s = std::sin(r.turn);
        velocity_ = { c * velocity_.x + s * velocity_.y, c * velocity_.y - s * velocity_.x, velocity_.z };
        // Ground contact is resolved in the next step, once the terrain there is known.
        relocation_ = relocation_ ? combine(*relocation_, r) : r;

        if (r.jump)
        {
            // Restart the current task from here.
            const Vec2 here = position_.xy();
            const bool new_altitude = r.vertical_jump && altitude_ref_ == AltitudeRef::Absolute;
            // Moved away from the deck: off the carrier. A deck approach becomes a hover here.
            if (deck_stage_ != DeckStage::None)
            {
                const bool approaching = deck_stage_ != DeckStage::OnDeck && deck_stage_ != DeckStage::Takeoff;
                deck_stage_ = DeckStage::None;
                if (approaching)
                {
                    mode_ = FlightMode::Hover;
                    phase_ = FlightPhase::Airborne;
                    hold_here_ = true;
                    altitude_target_ = position_.z;
                    altitude_ref_ = AltitudeRef::Absolute;
                    resolved_altitude_target_ = position_.z;
                }
            }
            switch (mode_)
            {
            case FlightMode::Cruise:
                course_target_ = wrap_2pi(course_target_ + r.turn);
                course_anchor_ = here;
                if (new_altitude)
                {
                    altitude_target_ = position_.z;
                }
                break;
            case FlightMode::Hover:
                if (hold_here_)
                {
                    hold_point_ = here;
                    if (new_altitude)
                    {
                        altitude_target_ = position_.z;
                    }
                }
                break;
            case FlightMode::GoTo:
            case FlightMode::Route:
                route_.restart_leg(position_, r.vertical_jump ? position_.z : resolved_altitude_target_);
                break;
            case FlightMode::Formation:
                leader_tracker_.reset();
                hold_point_ = here;
                break;
            case FlightMode::Takeoff:
            case FlightMode::Land:
                hold_point_ = here; // vertical takeoff / landing right here
                break;
            default:
                break;
            }
        }
        update_output(isa(position_.z), wind_);
        return true;
    }

    // --- Simulation -----------------------------------------------------------------------

    void RotorcraftAgent::step(double dt, const Environment& input)
    {
        if (!(dt > 0.0) || !std::isfinite(dt))
        {
            return;
        }
        const Environment env = sanitized(input); // bad host data must not poison the state
        wind_ = env.wind;
        terrain_.update(position_.xy(), env.terrain_elevation);
        if (relocation_)
        {
            const Relocation r = *relocation_;
            relocation_.reset();
            settle_relocation(r);
        }
        if (on_ground_)
        {
            ground_reference_at_ = position_.xy();
        }

        if (helicopter())
        {
            update_power_curve(isa(position_.z, env.temperature_offset).density);
        }

        SlotReference slot_ref {};
        leader_fresh_ = false;
        const bool deck = deck_stage_ != DeckStage::None;
        if (mode_ == FlightMode::Formation || deck)
        {
            leader_age_ += dt;
            if (leader_age_ > kLeaderTimeout)
            {
                if (deck)
                {
                    lose_deck();
                }
                else
                {
                    hover();
                }
            }
            else if (leader_.valid)
            {
                const FormationSlot spot { deck_spot_.offset };
                slot_ref = leader_tracker_.update(leader_, deck ? spot : slot_, dt);
                leader_fresh_ = true;
            }
        }
        begin_climb();
        if (deck_stage_ == DeckStage::OnDeck)
        {
            ride_deck(slot_ref, dt);
            update_rotor_speed(dt);
            update_output(isa(position_.z, env.temperature_offset), env.wind);
            motion_.update(out_, dt);
            return;
        }

        const int substeps = std::max(1, static_cast<int>(std::ceil(dt / kMaxSubstep)));
        const double h = dt / substeps;
        AtmosphereSample atm {};
        for (int i = 0; i < substeps; ++i)
        {
            atm = isa(position_.z, env.temperature_offset);
            frame_time_ = h * i;
            SlotReference ref = slot_ref;
            ref.position += ref.velocity * frame_time_;
            const Command cmd = guidance(ref);
            integrate(cmd, atm, env.wind, h);
            update_rotor_speed(h);
            if (deck_stage_ == DeckStage::Descent && on_ground_)
            {
                deck_stage_ = DeckStage::OnDeck;
            }
            hold_timer_ = std::max(0.0, hold_timer_ - h);
        }
        update_output(atm, env.wind);
        motion_.update(out_, dt);
    }

    RotorcraftAgent::Command RotorcraftAgent::guidance(const SlotReference& ref)
    {
        Command cmd;
        cmd.yaw = yaw_target_;

        const bool parked = phase_ == FlightPhase::Parked || phase_ == FlightPhase::Landed || phase_ == FlightPhase::TerrainContact;
        if (on_ground_ && parked)
        {
            cmd.motors_off = true;
            return cmd;
        }

        if ((mode_ == FlightMode::GoTo || mode_ == FlightMode::Route) && route_.active())
        {
            guide_route(cmd); // may finish the route and switch mode
        }

        Vec2 v_h = cmd.velocity.xy();
        double altitude = altitude_target_now();
        double vz = kUnknown; // NaN = derived from `altitude`
        bool face_motion = true;
        bool terrain_floor = true;

        if (deck_stage_ != DeckStage::None)
        {
            const Target t = guide_deck(ref);
            v_h = t.velocity;
            altitude = t.altitude;
            vz = t.vertical_speed;
            face_motion = t.face_motion;
            terrain_floor = t.terrain_floor;
        }
        else
        {
            switch (mode_)
            {
            case FlightMode::Cruise:
            {
                const Vec2 dir = heading_vector(course_target_);
                const double crosstrack = dot(position_.xy() - course_anchor_, right_of(dir));
                const double correction = std::clamp(-kCrossTrackGain * crosstrack, -0.5 * speed_target_, 0.5 * speed_target_);
                v_h = dir * speed_target_ + right_of(dir) * correction;
                break;
            }
            case FlightMode::Hover:
                v_h = position_hold_velocity(hold_point_, speed_target_);
                break;
            case FlightMode::GoTo:
            case FlightMode::Route:
                altitude = resolved_altitude_target_; // set by guide_route
                break;
            case FlightMode::Loiter:
            {
                const Vec2 r = position_.xy() - loiter_center_.xy();
                const double d = std::max(r.length(), 1e-6);
                const Vec2 ur = r / d;
                const Vec2 tangent = loiter_clockwise_ ? right_of(ur) : -right_of(ur);
                // Limit the orbit speed to what the acceleration (or bank) limit can turn.
                const double speed = std::min(speed_target_, 0.9 * std::sqrt(lateral_acceleration_max() * loiter_radius_));
                v_h = tangent * speed + ur * std::clamp(position_gain() * (loiter_radius_ - d), -speed, speed);
                break;
            }
            case FlightMode::Takeoff:
            {
                terrain_floor = false;
                face_motion = false;
                const double climb = takeoff_.climb_height > 0.0 ? takeoff_.climb_height : p_.takeoff_height;
                v_h = position_hold_velocity(hold_point_, 2.0);
                altitude = ground_reference_ + p_.gear_height + climb;
                vz = std::min(p_.climb_rate_max, std::max(1.0, kAltitudeGain * (altitude - position_.z)));
                // Never back down when placed above the takeoff height (relocation).
                if (position_.z >= altitude - 0.5)
                {
                    finish_takeoff(std::max(altitude, position_.z));
                }
                break;
            }
            case FlightMode::Land:
            {
                terrain_floor = false;
                face_motion = false;
                v_h = position_hold_velocity(hold_point_, speed_target_);
                const double height = position_.z - p_.gear_height - ground_elevation();
                vz = -std::min(p_.descent_rate_max, std::max(p_.landing_speed, 0.4 * height));
                break;
            }
            case FlightMode::Formation:
            {
                if (!leader_.valid)
                {
                    v_h = position_hold_velocity(hold_point_, speed_target_);
                    break;
                }
                face_motion = false;
                const Vec3 err = ref.position - position_;
                // Damping ~0.7 with the velocity response (slow, heavy vehicles get a lower gain).
                const double gain = std::min(kFormationGain, 0.5 / p_.velocity_time_constant);
                v_h = ref.velocity.xy() + err.xy() * gain;
                altitude = ref.position.z;
                cmd.yaw = ref.heading;
                // Push away from the leader when closer than the minimum separation.
                const double min_sep = slot_.min_separation > 0.0 ? slot_.min_separation : p_.formation_min_separation;
                const Vec3 from_leader = position_ - (leader_.position + leader_.velocity * frame_time_);
                const double dist = from_leader.length();
                if (dist < min_sep)
                {
                    const Vec3 away = dist > 1e-6 ? from_leader / dist : Vec3 { 0.0, 0.0, 1.0 };
                    v_h += away.xy() * (p_.max_speed * (1.0 - dist / min_sep));
                    altitude += away.z * (min_sep - dist);
                }
                break;
            }
            default:
                break;
            }
        }

        // Limit the horizontal speed.
        const double vh_len = v_h.length();
        if (vh_len > p_.max_speed)
        {
            v_h = v_h * (p_.max_speed / vh_len);
        }
        // En route a change of direction is a banked turn; keeping a position (formation
        // slot, hover, landing) is done by decelerating instead.
        const bool en_route = mode_ == FlightMode::Cruise || mode_ == FlightMode::GoTo || mode_ == FlightMode::Route || mode_ == FlightMode::Loiter;
        if (p_.bank_max > 0.0 && en_route)
        {
            limit_turn(v_h);
        }

        if (terrain_floor && terrain_.valid())
        {
            const double lookahead = std::max(velocity_.xy().length(), 1.0) * p_.terrain_lookahead;
            altitude = std::max(altitude, terrain_.predicted_max(lookahead) + p_.min_terrain_clearance);
        }
        if (std::isnan(vz))
        {
            vz = vertical_speed_to(altitude);
        }
        if (mode_ == FlightMode::Formation && leader_.valid)
        {
            vz = std::clamp(vz + ref.velocity.z, -p_.descent_rate_max, p_.climb_rate_max);
        }

        if (face_motion && v_h.length() > 2.0)
        {
            yaw_target_ = heading_of(v_h);
        }
        if (mode_ != FlightMode::Formation)
        {
            cmd.yaw = yaw_target_;
        }
        limit_sideways(v_h); // after the yaw target: the nose turns first
        if (helicopter())
        {
            limit_by_power(v_h, vz);
        }
        cmd.velocity = { v_h.x, v_h.y, vz };
        return cmd;
    }

    void RotorcraftAgent::guide_route(Command& cmd)
    {
        const Vec2 pos = position_.xy();
        LegProgress lp = route_.progress(pos);
        const EndBehavior end = route_.route().on_end;

        auto advance = [&]() {
            if (!route_.advance(position_, resolved_altitude_target_))
            {
                finish_route(end);
                return false;
            }
            lp = route_.progress(pos);
            return true;
        };

        auto hold_at_waypoint = [&](const Waypoint& wp) {
            const Vec2 v = position_hold_velocity(wp.position.xy(), speed_target_);
            cmd.velocity = { v.x, v.y, 0.0 };
            resolved_altitude_target_ = RouteTracker::resolve_altitude(wp, terrain_, 0.0, resolved_altitude_target_);
        };
        // Turn at the end of the current leg (rad), 0 at the end of the route.
        auto corner_turn = [&]() {
            const Waypoint* next = route_.next();
            if (!next)
            {
                return 0.0;
            }
            const Vec2 next_dir = (next->position.xy() - route_.target().position.xy()).normalized();
            return std::abs(angle_right(lp.direction, next_dir));
        };
        // Banked fly-by turn: the corner is cut along an arc instead of stopping at it.
        auto banked_corner = [&]() {
            const Waypoint& wp = route_.target();
            return p_.bank_max > 0.0 && !wp.fly_over && wp.hold_time <= 0.0 && route_.next();
        };
        // Speed at which the current leg ends: stop for holds and route ends, slow down for
        // sharp corners (banked turns only for very sharp ones).
        auto end_speed_of_leg = [&]() {
            const Waypoint& wp = route_.target();
            if (wp.hold_time > 0.0)
            {
                return 0.0;
            }
            if (route_.next())
            {
                const double turn = corner_turn();
                if (banked_corner())
                {
                    return speed_target_ * std::clamp(1.5 * std::cos(0.5 * turn), 0.4, 1.0);
                }
                return speed_target_ * std::clamp(std::cos(turn), 0.15, 1.0);
            }
            return end == EndBehavior::ContinueStraight ? speed_target_ : 0.0;
        };
        // Distance before the waypoint where the next leg starts.
        auto switch_distance = [&]() {
            double d = std::max(1.0, end_speed_of_leg());
            if (banked_corner())
            {
                const double v = std::max(end_speed_of_leg(), velocity_.xy().length());
                const double radius = 1.2 * v * v / lateral_acceleration_max(); // roll-in lag
                const Vec2 next_leg = route_.next()->position.xy() - route_.target().position.xy();
                d = std::max(d, std::min({ radius * std::tan(0.5 * std::min(corner_turn(), deg2rad(150.0))), 0.5 * lp.length, 0.5 * next_leg.length() }));
            }
            return d;
        };

        if (waiting_)
        {
            hold_at_waypoint(route_.target());
            if (hold_timer_ > 0.0)
            {
                return;
            }
            waiting_ = false;
            if (!advance())
            {
                return;
            }
        }
        else if (lp.remaining() <= switch_distance())
        {
            if (route_.target().hold_time > 0.0)
            {
                waiting_ = true;
                hold_timer_ = route_.target().hold_time;
                hold_at_waypoint(route_.target());
                return;
            }
            if (!advance())
            {
                return;
            }
        }

        set_speed(route_.target().speed, route_.target().speed_ref);
        const double end_speed = end_speed_of_leg();
        const double brake = 0.5 * p_.max_acceleration;
        const double remaining = std::max(lp.remaining(), 0.0);
        const double along_speed = std::min({ speed_target_, std::sqrt(end_speed * end_speed + 2.0 * brake * remaining), end_speed + position_gain() * remaining });
        const double correction = std::clamp(-kCrossTrackGain * lp.crosstrack, -0.5 * speed_target_, 0.5 * speed_target_);
        Vec2 v = lp.direction * along_speed + right_of(lp.direction) * correction;
        // Helicopters correct the track by turning, not by flying faster.
        if (p_.bank_max > 0.0 && v.length() > along_speed && along_speed > kTurnSpeed)
        {
            v = v * (along_speed / v.length());
        }
        cmd.velocity = { v.x, v.y, 0.0 };
        const double lookahead = std::max(velocity_.xy().length(), 1.0) * 2.0;
        resolved_altitude_target_ = route_.altitude_target(lp, terrain_, lookahead, resolved_altitude_target_);
    }

    RotorcraftAgent::Target RotorcraftAgent::guide_deck(const SlotReference& ref)
    {
        Target t;
        t.face_motion = false;
        t.terrain_floor = false;
        if (!leader_fresh_)
        { // no carrier state yet: wait
            t.velocity = position_hold_velocity(hold_point_, speed_target_);
            t.altitude = resolved_altitude_target_;
            t.terrain_floor = true;
            return t;
        }
        // `ref` is the spot on the deck, moving with the carrier.
        deck_altitude_ = ref.position.z;
        deck_velocity_ = ref.velocity;
        const Vec2 spot = ref.position.xy();
        const Vec2 relative = velocity_.xy() - ref.velocity.xy();
        const double hover = deck_altitude_ + p_.gear_height + deck_hover_height();
        yaw_target_ = wrap_2pi(ref.heading + deck_spot_.heading);

        switch (deck_stage_)
        {
        case DeckStage::Approach:
        {
            const Vec2 gate = spot - heading_vector(ref.heading) * kDeckGateDistance;
            const double distance = (gate - position_.xy()).length();
            t.velocity = ref.velocity.xy() + position_hold_velocity(gate, speed_target_);
            t.altitude = hover + kDeckGateHeight;
            t.face_motion = distance > kDeckNearDistance;
            t.terrain_floor = distance > kDeckFloorDistance;
            if (distance < kDeckGateRadius && std::abs(position_.z - t.altitude) < 3.0 && relative.length() < 2.0)
            {
                deck_stage_ = DeckStage::Hover;
            }
            break;
        }
        case DeckStage::Hover:
            t.velocity = ref.velocity.xy() + position_hold_velocity(spot, kDeckTranslateSpeed);
            t.altitude = hover;
            if ((spot - position_.xy()).length() < kDeckAlignRadius && relative.length() < 0.7 && std::abs(position_.z - hover) < 1.5)
            {
                deck_stage_ = DeckStage::Descent;
                phase_ = FlightPhase::Landing;
            }
            break;
        case DeckStage::Descent:
        {
            t.velocity = ref.velocity.xy() + position_hold_velocity(spot, kDeckTranslateSpeed);
            t.altitude = deck_altitude_ + p_.gear_height;
            // Off the spot (the deck turned or surged): hold the height until back over it.
            const bool over_spot = (spot - position_.xy()).length() < 2.0 * kDeckAlignRadius;
            const double height = position_.z - p_.gear_height - deck_altitude_;
            const double sink = over_spot ? std::min(p_.descent_rate_max, std::max(p_.landing_speed, 0.4 * height))
                                          : 0.0;
            t.vertical_speed = ref.velocity.z - sink;
            break;
        }
        case DeckStage::Takeoff:
        {
            t.velocity = ref.velocity.xy() + position_hold_velocity(spot, 2.0);
            const double climb = takeoff_.climb_height > 0.0 ? takeoff_.climb_height : p_.takeoff_height;
            t.altitude = deck_altitude_ + p_.gear_height + climb;
            t.vertical_speed = ref.velocity.z + std::min(p_.climb_rate_max, std::max(1.0, kAltitudeGain * (t.altitude - position_.z)));
            if (position_.z >= t.altitude - 0.5)
            {
                deck_stage_ = DeckStage::None; // clear of the deck
                finish_takeoff(position_.z);
            }
            break;
        }
        default:
            break;
        }
        return t;
    }

    void RotorcraftAgent::ride_deck(const SlotReference& ref, double dt)
    {
        thrust_ = 0.0;
        on_ground_ = true;
        if (!leader_fresh_)
        { // the carrier is gone: stays where it is
            velocity_ = {};
            return;
        }
        // The carrier's state is from the start of the step.
        deck_altitude_ = ref.position.z + ref.velocity.z * dt;
        deck_velocity_ = ref.velocity;
        position_ = ref.position + ref.velocity * dt + Vec3 { 0.0, 0.0, p_.gear_height };
        velocity_ = ref.velocity;
        attitude_.heading = wrap_2pi(ref.heading + ref.turn_rate * dt + deck_spot_.heading);
        attitude_.roll = 0.0;
        attitude_.pitch = 0.0;
        yaw_target_ = attitude_.heading;
    }

    void RotorcraftAgent::end_deck_operation()
    {
        if (deck_stage_ != DeckStage::OnDeck)
        {
            deck_stage_ = DeckStage::None;
        }
    }

    void RotorcraftAgent::lose_deck()
    {
        switch (deck_stage_)
        {
        case DeckStage::Approach:
        case DeckStage::Hover:
        case DeckStage::Descent:
            deck_stage_ = DeckStage::None;
            resolved_altitude_target_ = position_.z;
            hover();
            break;
        case DeckStage::Takeoff: // goes on as a vertical takeoff from the deck height
            deck_stage_ = DeckStage::None;
            hold_point_ = position_.xy();
            ground_reference_ = deck_altitude_;
            break;
        default: // on the deck: stays there
            break;
        }
    }

    double RotorcraftAgent::deck_hover_height() const
    {
        return std::max(4.0, 3.0 * p_.gear_height);
    }

    void RotorcraftAgent::finish_route(EndBehavior behavior)
    {
        const Waypoint last = route_.target();
        const double last_altitude = RouteTracker::resolve_altitude(last, terrain_, 0.0, resolved_altitude_target_);
        const bool agl = last.altitude_ref == AltitudeRef::AboveTerrain;
        const double radius = route_.route().loiter_radius;
        const Vec2 leg = route_.leg_end() - route_.leg_start();
        const std::optional<Runway> runway = route_.route().runway;
        route_.clear();
        altitude_ref_ = agl ? AltitudeRef::AboveTerrain : AltitudeRef::Absolute;
        altitude_target_ = agl ? last.position.z : last_altitude;
        resolved_altitude_target_ = last_altitude;

        switch (behavior)
        {
        case EndBehavior::ContinueStraight:
            mode_ = FlightMode::Cruise;
            course_target_ = leg.length() > 0.1 ? heading_of(leg) : attitude_.heading;
            course_anchor_ = last.position.xy();
            break;
        case EndBehavior::Loiter:
            if (radius > 0.0)
            {
                mode_ = FlightMode::Loiter;
                loiter_center_ = { last.position.x, last.position.y, last_altitude };
                loiter_radius_ = radius;
                loiter_clockwise_ = true;
            }
            else
            {
                mode_ = FlightMode::Hover;
                hold_point_ = last.position.xy();
                hold_here_ = false;
            }
            break;
        case EndBehavior::Land:
            mode_ = FlightMode::Land;
            phase_ = FlightPhase::Landing;
            hold_point_ = last.position.xy();
            if (runway)
            {
                ground_reference_ = runway->start.z;
            }
            break;
        }
    }

    void RotorcraftAgent::finish_takeoff(double altitude)
    {
        phase_ = FlightPhase::Airborne;
        altitude_target_ = altitude;
        altitude_ref_ = AltitudeRef::Absolute;
        resolved_altitude_target_ = altitude;
        if (takeoff_.then)
        {
            Route r = std::move(*takeoff_.then);
            takeoff_.then.reset();
            follow_route(std::move(r));
        }
        else
        {
            hover();
        }
    }

    void RotorcraftAgent::settle_relocation(const Relocation& r)
    {
        // Without terrain input, a ground reference from far away is meaningless.
        if (r.jump && !on_ground_ && !terrain_.valid())
        {
            ground_reference_ = kNoGround;
        }
        const double ground = ground_elevation();
        const double height = position_.z - p_.gear_height - ground;

        if (on_ground_)
        {
            if (r.new_altitude && height > kRelocateLiftOffHeight)
            {
                // Placed in the air: hover there, or go on with the takeoff plan.
                on_ground_ = false;
                thrust_ = p_.mass * kGravity;
                rotor_speed_.reset(true, rotor_speed());
                velocity_ = {};
                if (mode_ == FlightMode::Takeoff)
                {
                    finish_takeoff(position_.z);
                }
                else
                {
                    phase_ = FlightPhase::Airborne;
                    resolved_altitude_target_ = position_.z;
                    hover();
                }
                return;
            }
            // Stays on the ground (the host may only have moved it horizontally).
            if (!terrain_.valid())
            {
                ground_reference_ = position_.z - p_.gear_height;
            }
            position_.z = ground_elevation() + p_.gear_height;
            if (mode_ == FlightMode::Takeoff)
            {
                ground_reference_ = ground_elevation();
            }
            if (r.jump && phase_ == FlightPhase::TerrainContact)
            {
                phase_ = FlightPhase::Parked;
            }
            return;
        }
        if (ground > kNoGround && height < 0.0)
        {
            position_.z = ground + p_.gear_height + kRelocateGroundClearance;
            velocity_.z = std::max(velocity_.z, 0.0);
        }
        // A takeoff climb continues to the takeoff height above the new ground.
        if (mode_ == FlightMode::Takeoff && r.jump && terrain_.valid())
        {
            ground_reference_ = terrain_.current();
        }
    }

    void RotorcraftAgent::integrate(const Command& cmd, const AtmosphereSample& atm, const Vec3& wind, double dt)
    {
        const double m = p_.mass;
        const double g = kGravity;
        const double weight = m * g;
        const double ground = ground_elevation();

        if (cmd.motors_off)
        {
            thrust_ = 0.0;
            // Standing on a deck moves with the deck.
            velocity_ = deck_stage_ != DeckStage::None ? deck_velocity_ : Vec3 {};
            position_ += velocity_ * dt;
            attitude_.pitch = 0.0;
            attitude_.roll = 0.0;
            if (ground > kNoGround)
            {
                position_.z = ground + p_.gear_height;
            }
            return;
        }

        // Quadratic drag: from the parasite drag area, or sized so that max tilt holds exactly
        // max_speed in still air.
        const double drag_coeff = p_.flat_plate_area > 0.0
            ? 0.5 * atm.density * p_.flat_plate_area
            : weight * std::tan(p_.max_tilt) / (p_.max_speed * p_.max_speed);
        const Vec3 v_air = velocity_ - wind;
        const Vec3 drag = v_air * (-drag_coeff * v_air.length());

        // Desired acceleration from the velocity command.
        Vec2 a_h = (cmd.velocity.xy() - velocity_.xy()) / p_.velocity_time_constant;
        const double speed = velocity_.xy().length();
        if (p_.bank_max > 0.0 && speed > 1.0)
        {
            // Speed changes up to max_acceleration, turns up to the bank limit.
            const Vec2 u = velocity_.xy() / speed;
            const double along = std::clamp(dot(a_h, u), -p_.max_acceleration, p_.max_acceleration);
            const double lateral = lateral_acceleration_max();
            const double side = std::clamp(dot(a_h, right_of(u)), -lateral, lateral);
            a_h = u * along + right_of(u) * side;
        }
        else
        {
            const double a_len = a_h.length();
            if (a_len > p_.max_acceleration)
            {
                a_h = a_h * (p_.max_acceleration / a_len);
            }
        }
        const double t_max = p_.thrust_to_weight * weight;
        const double a_z = std::clamp((cmd.velocity.z - velocity_.z) / kVerticalTau, -0.6 * g, 0.8 * (p_.thrust_to_weight - 1.0) * g);

        // Required thrust vector (gravity and drag compensated), tilt and thrust limited with
        // priority on the vertical component.
        Vec3 force = Vec3 { a_h.x, a_h.y, a_z + g } * m - drag;
        force.z = std::clamp(force.z, 0.2 * weight, 0.95 * t_max);
        const double max_h = std::min(force.z * std::tan(p_.max_tilt), std::sqrt(std::max(t_max * t_max - force.z * force.z, 0.0)));
        const double f_h = force.xy().length();
        if (f_h > max_h)
        {
            force.x *= max_h / f_h;
            force.y *= max_h / f_h;
        }

        // Attitude follows the thrust direction with a lag; yaw turns at a limited rate.
        const double yaw_rate = std::clamp(wrap_pi(cmd.yaw - attitude_.heading) / kYawTau, -p_.yaw_rate_max, p_.yaw_rate_max);
        attitude_.heading = wrap_2pi(attitude_.heading + yaw_rate * dt);
        const Attitude desired = attitude_from_up(force, attitude_.heading);
        const double max_step = kAttitudeRateMax * dt;
        attitude_.roll = approach(attitude_.roll, lag(attitude_.roll, desired.roll, p_.attitude_time_constant, dt), max_step);
        attitude_.pitch = approach(attitude_.pitch, lag(attitude_.pitch, desired.pitch, p_.attitude_time_constant, dt), max_step);
        thrust_ = lag(thrust_, std::min(force.length(), t_max), p_.thrust_time_constant, dt);

        const Vec3 up = body_axes(attitude_).up;
        const Vec3 accel = (up * thrust_ + drag) / m - Vec3 { 0.0, 0.0, g };
        velocity_ += accel * dt;
        position_ += velocity_ * dt;

        if (ground > kNoGround && position_.z - p_.gear_height <= ground)
        {
            // On a deck the ground moves: impact and friction are relative to it.
            const Vec3 surface = deck_stage_ != DeckStage::None ? deck_velocity_ : Vec3 {};
            const double impact = surface.z - velocity_.z;
            position_.z = ground + p_.gear_height;
            velocity_.z = std::max(velocity_.z, surface.z);
            const double friction = std::exp(-8.0 * dt);
            velocity_.x = surface.x + (velocity_.x - surface.x) * friction;
            velocity_.y = surface.y + (velocity_.y - surface.y) * friction;
            if (!on_ground_ && mode_ != FlightMode::Takeoff)
            {
                phase_ = impact > kHardImpactSpeed ? FlightPhase::TerrainContact : FlightPhase::Landed;
                mode_ = FlightMode::Land;
                route_.clear();
            }
            on_ground_ = true;
        }
        else
        {
            on_ground_ = false;
        }
    }

    double RotorcraftAgent::rotor_speed() const
    {
        // Helicopters change the pitch of the blades, multirotors the speed: thrust ~ speed^2.
        return helicopter() ? 1.0 : std::sqrt(std::clamp(thrust_ / (p_.thrust_to_weight * p_.mass * kGravity), 0.0, 1.0));
    }

    bool RotorcraftAgent::rotor_ready() const
    {
        return !helicopter() || p_.rotor_start_time <= 0.0 || rotor_speed_.value() >= 1.0;
    }

    void RotorcraftAgent::update_rotor_speed(double dt)
    {
        const bool running = !on_ground_ || mode_ == FlightMode::Takeoff;
        const bool large = helicopter();
        rotor_speed_.update(running, rotor_speed(), 0.0, large ? p_.rotor_start_time : kMotorStartTime, large ? kRotorStopTime : kMotorStopTime, dt);
    }

    void RotorcraftAgent::update_output(const AtmosphereSample& atm, const Vec3& wind)
    {
        const Vec3 v_air = velocity_ - wind;
        out_.position = position_;
        out_.velocity = velocity_;
        out_.attitude = attitude_;
        out_.airspeed = v_air.length();
        set_air_data(out_, atm);
        out_.mass = p_.mass;
        set_air_angles(out_, v_air, true);
        out_.ground_speed = velocity_.xy().length();
        out_.vertical_speed = velocity_.z;
        out_.track = out_.ground_speed > 0.1 ? heading_of(velocity_.xy()) : attitude_.heading;
        out_.flight_path_angle = std::atan2(velocity_.z, std::max(out_.ground_speed, 1e-6));
        out_.load_factor = thrust_ / (p_.mass * kGravity);
        out_.throttle = thrust_ / (p_.thrust_to_weight * p_.mass * kGravity);
        out_.engine_rpm = 100.0 * rotor_speed_.value();
        out_.rotor_rpm = p_.rotor_rpm * rotor_speed_.value();
        out_.mach = out_.airspeed / atm.speed_of_sound;
        if (terrain_.valid())
        {
            out_.height_above_terrain = position_.z - terrain_.current();
        }
        else
        {
            out_.height_above_terrain = ground_reference_ > kNoGround && near_ground_reference() ? position_.z - ground_reference_ : kUnknown;
        }
        out_.on_ground = on_ground_;
        out_.speed_brake = false;
        out_.flaps = false;
        out_.phase = phase_;
    }

    // --- Helpers --------------------------------------------------------------------------

    Vec2 RotorcraftAgent::position_hold_velocity(const Vec2& target, double max_speed) const
    {
        const Vec2 d = target - position_.xy();
        const double dist = d.length();
        if (dist < 1e-3)
        {
            return {};
        }
        const double brake = 0.5 * p_.max_acceleration;
        const double speed = std::min({ max_speed, std::sqrt(2.0 * brake * dist), position_gain() * dist });
        return d * (speed / dist);
    }

    double RotorcraftAgent::vertical_speed_to(double altitude) const
    {
        return std::clamp(kAltitudeGain * (altitude - position_.z), -p_.descent_rate_max, p_.climb_rate_max);
    }

    double RotorcraftAgent::ground_elevation() const
    {
        // Over the deck it is the ground (the terrain input is the sea surface below).
        if (deck_stage_ == DeckStage::Descent || deck_stage_ == DeckStage::OnDeck || deck_stage_ == DeckStage::Takeoff)
        {
            return deck_altitude_;
        }
        return terrain_.valid() ? terrain_.current() : near_ground_reference() ? ground_reference_
                                                                               : kNoGround;
    }

    bool RotorcraftAgent::near_ground_reference() const
    {
        return on_ground_ || mode_ == FlightMode::Takeoff || mode_ == FlightMode::Land || (position_.xy() - ground_reference_at_).length() < kGroundReferenceRange;
    }

    double RotorcraftAgent::lateral_acceleration_max() const
    {
        return p_.bank_max > 0.0 ? kGravity * std::tan(p_.bank_max) : p_.max_acceleration;
    }

    void RotorcraftAgent::limit_turn(Vec2& v_h) const
    {
        // In forward flight a large change of direction is flown as a banked turn that keeps
        // the speed (an arc instead of stopping to turn): the command keeps the commanded speed
        // along the current track and asks for up to 1.5x the bank limit sideways; integrate()
        // limits the lateral acceleration to bank_max.
        const Vec2 v_now = velocity_.xy();
        const double speed_now = v_now.length();
        const double speed_cmd = v_h.length();
        if (speed_now < kTurnSpeed || speed_cmd < 1e-3)
        {
            return;
        }
        const double turn = wrap_pi(heading_of(v_h) - heading_of(v_now));
        const double lateral = lateral_acceleration_max();
        const double max_turn = lateral / speed_now * p_.velocity_time_constant;
        if (std::abs(turn) <= max_turn)
        {
            return;
        }
        const Vec2 track = v_now / speed_now;
        const double side = lateral * p_.velocity_time_constant * std::min(1.5, std::abs(turn) / max_turn);
        v_h = track * speed_cmd + right_of(track) * std::copysign(side, turn);
    }

    void RotorcraftAgent::limit_sideways(Vec2& v_h) const
    {
        if (p_.max_sideways_speed <= 0.0 && p_.max_rearward_speed <= 0.0)
        {
            return;
        }
        const Vec2 forward = heading_vector(attitude_.heading);
        const Vec2 right = right_of(forward);
        double along = dot(v_h, forward);
        double side = dot(v_h, right);
        if (p_.max_rearward_speed > 0.0)
        {
            along = std::max(along, -p_.max_rearward_speed);
        }
        if (p_.max_sideways_speed > 0.0)
        {
            side = std::clamp(side, -p_.max_sideways_speed, p_.max_sideways_speed);
        }
        v_h = forward * along + right * side;
    }

    // --- Helicopter power ---------------------------------------------------------------------

    double RotorcraftAgent::power_available(double density) const
    {
        double engines = p_.engine_power * std::pow(density / kSeaLevelDensity, p_.power_lapse_exponent);
        if (p_.transmission_limit > 0.0)
        {
            engines = std::min(engines, p_.transmission_limit);
        }
        return p_.power_efficiency * engines;
    }

    double RotorcraftAgent::ground_effect(double airspeed, double density) const
    {
        // Cheeseman-Bennett: less induced power close to the ground, fading out with speed.
        const double ground = ground_elevation();
        if (ground <= kNoGround)
        {
            return 1.0;
        }
        const double radius = std::sqrt(p_.rotor_disc_area / kPi);
        const double rotor_height = std::max(position_.z - p_.gear_height - ground, 0.0) + 0.5 * radius;
        const double r = radius / (4.0 * rotor_height);
        const double vh = std::sqrt(p_.mass * kGravity / (2.0 * density * p_.rotor_disc_area));
        return 1.0 - (1.0 - std::max(1.0 - r * r, 0.5)) * std::exp(-airspeed / (2.0 * vh));
    }

    double RotorcraftAgent::power_required(double airspeed, double climb, double density) const
    {
        // Momentum theory: induced velocity from vi * sqrt(V^2 + (Vc + vi)^2) = vh^2.
        const double thrust = p_.mass * kGravity;
        const double vh2 = thrust / (2.0 * density * p_.rotor_disc_area);
        double vi = std::sqrt(vh2); // above the root: Newton converges monotonically
        for (int i = 0; i < 30; ++i)
        {
            const double r = std::sqrt(airspeed * airspeed + (climb + vi) * (climb + vi));
            const double next = std::max(1e-6, vi - (vi * r - vh2) / (r + vi * (climb + vi) / r));
            const bool done = std::abs(next - vi) < 1e-6;
            vi = next;
            if (done)
            {
                break;
            }
        }
        const double mu = airspeed / p_.tip_speed; // advance ratio
        return thrust * (climb + p_.induced_power_factor * ground_effect(airspeed, density) * vi) + p_.profile_power * (density / kSeaLevelDensity) * (1.0 + 4.65 * mu * mu) + 0.5 * density * p_.flat_plate_area * airspeed * airspeed * airspeed;
    }

    void RotorcraftAgent::update_power_curve(double density)
    {
        const double available = power_available(density);
        const double thrust = p_.mass * kGravity;
        PowerCurve& c = power_;
        c.speed_step = std::max(p_.max_speed, 1.0) / PowerCurve::kSamples;
        double best = -1e18;
        for (int i = 0; i <= PowerCurve::kSamples; ++i)
        {
            const double v = c.speed_step * i;
            double climb = 0.0;
            const double level = power_required(v, 0.0, density);
            if (level >= available)
            {
                climb = -(level - available) / thrust; // sinks
            }
            else
            {
                double lo = 0.0;
                double hi = 60.0;
                for (int k = 0; k < 30; ++k)
                {
                    const double mid = 0.5 * (lo + hi);
                    (power_required(v, mid, density) <= available ? lo : hi) = mid;
                }
                climb = lo;
            }
            c.climb[i] = climb;
            if (climb > best)
            {
                best = climb;
                c.best_speed = v;
            }
        }
        // Highest speed with level flight (power curve crossing on the fast side).
        c.max_speed = c.best_speed;
        for (int i = PowerCurve::kSamples; i > 0; --i)
        {
            if (c.climb[i] >= 0.0)
            {
                c.max_speed = c.speed_step * i;
                break;
            }
            if (c.climb[i - 1] >= 0.0)
            {
                double lo = c.speed_step * (i - 1);
                double hi = c.speed_step * i;
                for (int k = 0; k < 30; ++k)
                {
                    const double mid = 0.5 * (lo + hi);
                    (power_required(mid, 0.0, density) <= available ? lo : hi) = mid;
                }
                c.max_speed = lo;
                break;
            }
        }
    }

    double RotorcraftAgent::max_climb_rate(double airspeed) const
    {
        const PowerCurve& c = power_;
        const double x = std::clamp(airspeed / c.speed_step, 0.0, double(PowerCurve::kSamples));
        const int i = std::min(static_cast<int>(x), PowerCurve::kSamples - 1);
        return lerp(c.climb[i], c.climb[i + 1], x - i);
    }

    void RotorcraftAgent::limit_by_power(Vec2& v_h, double& vz) const
    {
        // Power depends on the airspeed: work on the air-relative velocity.
        const Vec2 wind = wind_.xy();
        Vec2 air = v_h - wind;
        double airspeed = air.length();
        auto set_airspeed = [&](double v) {
            if (airspeed > 1e-6)
            {
                air = air * (v / airspeed);
            }
            airspeed = v;
            v_h = air + wind;
        };
        // No faster than level flight allows.
        if (airspeed > power_.max_speed)
        {
            set_airspeed(power_.max_speed);
        }
        // Climbing faster than the power allows at this speed: slow down towards the best
        // climb speed, like a pilot trading speed for climb.
        if (vz > max_climb_rate(airspeed) && airspeed > power_.best_speed)
        {
            // The fastest speed (down to the best climb speed) that still gives `vz`.
            double lo = power_.best_speed;
            double hi = airspeed;
            if (max_climb_rate(lo) > vz)
            {
                for (int i = 0; i < 20; ++i)
                {
                    const double mid = 0.5 * (lo + hi);
                    (max_climb_rate(mid) >= vz ? lo : hi) = mid;
                }
            }
            set_airspeed(lo);
        }
        vz = std::min(vz, max_climb_rate(airspeed));
    }

    double RotorcraftAgent::altitude_target_now() const
    {
        if (altitude_ref_ != AltitudeRef::AboveTerrain)
        {
            return altitude_target_;
        }
        const double ground = terrain_.valid() ? terrain_.extrapolate(velocity_.xy().length() * 2.0)
                                               : std::max(ground_reference_, 0.0);
        return ground + altitude_target_;
    }

} // namespace fm
