#pragma once

#include <cstddef>

struct Layout
{
    std::size_t takeoff;
    std::size_t status;
    std::size_t entity;
};
Layout layout_without_qt();
