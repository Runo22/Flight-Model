#include "api.hpp"

#include <chrono>
#include <cstdio>
#include <future>
#include <string>
#include <vector>

#include "fm/ecs/control.hpp"

namespace
{
    fm::ecs::Control ui;
    std::vector<std::future<fm::ecs::CommandResult>> answers;
} // namespace

TWO_DLLS_API void editor_open(const fm::ecs::Control* control)
{
    ui = *control;
}

TWO_DLLS_API void editor_send(std::uint64_t aircraft, std::uint64_t other)
{
    answers.push_back(ui.order(aircraft, { { "Land", { { "runway", "West" } } } }));
    answers.push_back(ui.then(aircraft, { { "Loiter", {} } }));
    answers.push_back(ui.cancel_orders(other));
    answers.push_back(ui.form_up(aircraft, { other }));
    answers.push_back(ui.enable_autopilot(other, "fast_jet"));
    answers.push_back(ui.disable_autopilot(other));
    answers.push_back(ui.pause(other, true));
    answers.push_back(ui.pause(other, false));
    answers.push_back(ui.pause_all(true));
    answers.push_back(ui.pause_all(false));
    answers.push_back(ui.command("viper 2 goto 40.5 32.7 5000"));
    answers.push_back(ui.identify(aircraft));
}

TWO_DLLS_API int editor_check(std::uint64_t aircraft)
{
    int failed = 0;
    for (std::future<fm::ecs::CommandResult>& answer : answers)
    {
        const bool ready = answer.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
        const fm::ecs::CommandResult result = ready ? answer.get() : fm::ecs::CommandResult { false, "no answer" };
        if (!result.ok)
        {
            std::printf("  FAILED: %s\n", result.text.c_str());
            ++failed;
        }
    }
    answers.clear();
    const fm::ecs::AircraftStatus* status = ui.status()->find(aircraft);
    if (!status || status->name != "Viper 1" || status->orders.size() != 2 || ui.runways().size() != 1 || ui.events().empty())
    {
        std::printf("  FAILED: the status is wrong\n");
        ++failed;
    }
    return failed;
}

TWO_DLLS_API void editor_close()
{
    answers.clear();
    ui = {};
}
