// The flight module in one DLL, what gives it orders in another one: the functions of both.
#pragma once

#include <cstdint>

struct ecs_world_t;

namespace fm::ecs
{
    class Control;
} // namespace fm::ecs

#if defined(_WIN32)
#define TWO_DLLS_API extern "C" __declspec(dllexport)
#else
#define TWO_DLLS_API extern "C" __attribute__((visibility("default")))
#endif

struct Transform
{
    double latitude_deg, longitude_deg, alt_m, roll_deg, pitch_deg, yaw_deg;
};

using runtime_open_fn = const fm::ecs::Control* (*)(ecs_world_t*);
using runtime_close_fn = void (*)(ecs_world_t*);
using editor_open_fn = void (*)(const fm::ecs::Control*);
using editor_send_fn = void (*)(std::uint64_t aircraft, std::uint64_t other);
using editor_check_fn = int (*)(std::uint64_t aircraft); // the number of failed checks
using editor_close_fn = void (*)();
