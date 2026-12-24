#include "fm/names.hpp"

#include <array>
#include <utility>

namespace fm
{

    std::string normalized_name(std::string_view text)
    {
        static constexpr std::array<std::pair<std::string_view, char>, 12> kTurkish = { {
            { "\xC4\xB1", 'i' }, // dotless i
            { "\xC4\xB0", 'i' }, // I with a dot
            { "\xC4\x9F", 'g' },
            { "\xC4\x9E", 'g' },
            { "\xC5\x9F", 's' },
            { "\xC5\x9E", 's' },
            { "\xC3\xBC", 'u' },
            { "\xC3\x9C", 'u' },
            { "\xC3\xB6", 'o' },
            { "\xC3\x96", 'o' },
            { "\xC3\xA7", 'c' },
            { "\xC3\x87", 'c' },
        } };
        std::string out;
        for (std::size_t i = 0; i < text.size(); ++i)
        {
            const char c = text[i];
            if (c >= 'A' && c <= 'Z')
            {
                out += static_cast<char>(c - 'A' + 'a');
            }
            else if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9'))
            {
                out += c;
            }
            else
            {
                for (const auto& [letter, plain] : kTurkish)
                {
                    if (text.substr(i, 2) == letter)
                    {
                        out += plain;
                        ++i;
                        break;
                    }
                }
            }
        }
        return out;
    }

} // namespace fm
