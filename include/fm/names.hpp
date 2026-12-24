// Names typed by people: "Akıncı", "AKINCI" and "akinci" are the same place, "F-16" and "f16"
// the same aircraft.
#pragma once

#include <string>
#include <string_view>

namespace fm
{

    // `text` in lower case letters and digits only; Turkish letters (UTF-8) as their plain ones,
    // everything else (spaces, dashes ...) dropped. Two names are the same when this is.
    std::string normalized_name(std::string_view text);

} // namespace fm
