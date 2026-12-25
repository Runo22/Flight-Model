#include "text.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <QCoreApplication>

namespace fm::qt
{

    namespace
    {
        QString tr(const char* text)
        {
            return QCoreApplication::translate("fm::qt", text);
        }
    } // namespace

    QString text_of(const std::string& text)
    {
        return QString::fromStdString(text);
    }

    QString text_of(const ecs::OrderForm& form)
    {
        const ecs::OrderInfo* info = ecs::order_info(form.order);
        QString text = text_of(form.order);
        if (!info)
        {
            return text;
        }
        bool skipped = false;
        for (const ecs::ParameterInfo& p : info->parameters)
        {
            const auto value = form.values.find(p.name);
            if (value == form.values.end() || value->second.empty() || value->second == p.default_value)
            {
                skipped = true;
                continue;
            }
            text += QLatin1Char(' ') + (skipped ? text_of(p.name) + QLatin1Char('=') : QString()) + text_of(value->second);
        }
        return text;
    }

    QString number_of(qulonglong id)
    {
        return QLatin1Char('#') + QString::number(static_cast<std::uint32_t>(id));
    }

    QString name_of(const ecs::AircraftStatus& a)
    {
        return text_of(a.name) + (a.callsign.empty() ? QString() : QLatin1String(" (") + text_of(a.callsign) + QLatin1Char(')'));
    }

    QString title_of(const std::string& name)
    {
        QString title;
        for (const QChar c : text_of(name))
        {
            if (title.isEmpty())
            {
                title += c.toUpper();
            }
            else if (c.isUpper())
            {
                title += QLatin1Char(' ') + QString(c.toLower());
            }
            else
            {
                title += c == QLatin1Char('_') ? QLatin1Char(' ') : c;
            }
        }
        return title;
    }

    QString state_of(const ecs::AircraftStatus& a)
    {
        QString state;
        if (!a.flight_ai)
        {
            state = a.autopilot == ecs::AutopilotState::Off ? tr("No flight AI") : a.on_ground ? tr("Parked, autopilot ready")
                                                                                               : tr("Flown by the game, autopilot ready");
        }
        else
        {
            const bool starting = a.mode == FlightMode::Takeoff && a.phase == FlightPhase::Parked;
            state = starting ? tr("Rotor starting") : title_of(a.on_ground || a.phase == FlightPhase::TerrainContact ? to_string(a.phase) : to_string(a.mode));
            state += a.autopilot == ecs::AutopilotState::Engaged ? tr(" (autopilot)") : QString();
        }
        return a.paused ? state + tr(", paused") : state;
    }

    QString number(double value, int decimals, const char* unit)
    {
        if (!std::isfinite(value))
        {
            return QString(QLatin1Char('-'));
        }
        QString text = QString::number(value, 'f', decimals);
        if (text.startsWith(QLatin1Char('-')) && text.toDouble() == 0.0)
        {
            text.remove(0, 1);
        }
        return text + QString::fromUtf8(unit);
    }

    QString time_of(double seconds)
    {
        const qlonglong s = std::isfinite(seconds) ? static_cast<qlonglong>(seconds) : 0;
        const QLatin1Char zero('0');
        return QString(QLatin1String("%1:%2:%3")).arg(s / 3600).arg(s / 60 % 60, 2, 10, zero).arg(s % 60, 2, 10, zero);
    }

    bool in_order(const QString& a, const QString& b)
    {
        int i = 0;
        int j = 0;
        // The end of the digits, or of the text up to the next ones.
        const auto part = [](const QString& text, int from) {
            const bool digits = text.at(from).isDigit();
            int to = from;
            while (to < text.size() && text.at(to).isDigit() == digits)
            {
                ++to;
            }
            return to;
        };
        while (i < a.size() && j < b.size())
        {
            const int next_i = part(a, i);
            const int next_j = part(b, j);
            const QString x = a.mid(i, next_i - i);
            const QString y = b.mid(j, next_j - j);
            int order = 0;
            if (x.at(0).isDigit() && y.at(0).isDigit())
            {
                const qulonglong m = x.toULongLong();
                const qulonglong n = y.toULongLong();
                order = m < n ? -1 : m > n ? 1
                                           : 0;
            }
            else
            {
                order = QString::localeAwareCompare(x.toCaseFolded(), y.toCaseFolded());
            }
            if (order != 0)
            {
                return order < 0;
            }
            i = next_i;
            j = next_j;
        }
        return a.size() - i < b.size() - j;
    }

    QColor error_colour()
    {
        return { 0xdd, 0x4b, 0x4b };
    }

    std::vector<Airport> airports_of(const std::vector<ecs::NamedRunway>& runways)
    {
        std::vector<Airport> airports;
        for (const ecs::NamedRunway& r : runways)
        {
            const QString runway = text_of(r.name);
            const int space = static_cast<int>(runway.lastIndexOf(QLatin1Char(' ')));
            const bool numbered = space > 0 && runway.size() - space <= 4 && runway.at(space + 1).isDigit();
            const QString name = numbered ? runway.left(space) : runway;
            const auto found = std::find_if(airports.begin(), airports.end(), [&](const Airport& a) { return a.name == name; });
            Airport& airport = found != airports.end() ? *found : airports.emplace_back(Airport { name, {} });
            airport.runways += runway;
        }
        std::sort(airports.begin(), airports.end(), [](const Airport& a, const Airport& b) { return in_order(a.name, b.name); });
        return airports;
    }

    double distance(const GeoPoint& a, const GeoPoint& b)
    {
        const double north = (a.latitude - b.latitude) * 111132.0;
        const double east = (a.longitude - b.longitude) * 111320.0 * std::cos(deg2rad(a.latitude));
        return std::hypot(north, east);
    }

} // namespace fm::qt
