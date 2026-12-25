// Outputs every model derives the same way: accelerations and rates from consecutive
// steps, air data from the true airspeed.
#pragma once

#include "fm/atmosphere.hpp"
#include "fm/flight_state.hpp"

namespace fm
{

    // Fills acceleration, g_force and the attitude rates from the change over a step.
    class MotionTracker
    {
    public:
        // No rates across a jump (the host moved the vehicle).
        void reset()
        {
            valid_ = false;
        }
        void update(FlightState& s, double dt);

    private:
        bool valid_ = false;
        Vec3 velocity_ {};
        Attitude attitude_ {};
    };

    // Speed of the engines, propellers or rotors, as a share of the rated speed. An output; only
    // the takeoff of a helicopter waits for it.
    class EngineSpeed
    {
    public:
        // Running at `speed` or standing still, without starting or coasting down.
        void reset(bool running, double speed);
        // `speed`: where the engine settles when it runs, reached with the time constant `lag` (s).
        // From standstill to full speed in `start_time` s, back in `stop_time` s.
        void update(bool running, double speed, double lag, double start_time, double stop_time, double dt);
        double value() const
        {
            return spin_ * speed_;
        }

    private:
        double spin_ = 0.0; // 0 off .. 1 started
        double speed_ = 0.0;
    };

    // Calibrated / equivalent airspeed and dynamic pressure from s.airspeed.
    void set_air_data(FlightState& s, const AtmosphereSample& atm);
    // Sideslip (and the angle of attack when `with_alpha`) from the air-relative velocity and
    // the attitude; 0 below 1 m/s of airspeed.
    void set_air_angles(FlightState& s, const Vec3& air_velocity, bool with_alpha);

} // namespace fm
