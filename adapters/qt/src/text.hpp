// How the widgets write things. No QStringLiteral in this folder: its text stays in the module,
// and Qt may keep a string longer than a plugin is loaded.
#pragma once

#include <string>
#include <vector>

#include <QColor>
#include <QString>
#include <QStringList>

#include "fm/ecs/control.hpp"

namespace fm::qt
{

    QString text_of(const std::string& text);
    // "GoTo 40.3 32.7 altitude=5000": what is filled in.
    QString text_of(const ecs::OrderForm& form);
    // "#612", as the text commands know it.
    QString number_of(qulonglong id);
    // "Viper-1 (v1)": with the call sign.
    QString name_of(const ecs::AircraftStatus& a);
    // "echelon_right" -> "Echelon right", "GoTo" -> "Go to".
    QString title_of(const std::string& name);
    // "Cruise", "Parked", "Flown by the game" ...
    QString state_of(const ecs::AircraftStatus& a);
    // "-" when it is not known.
    QString number(double value, int decimals = 0, const char* unit = "");
    // "0:12:34"
    QString time_of(double seconds);
    // Whether `a` comes first in a list: "Viper 2", "viper 3", "Viper 10". (QCollator knows numbers
    // on some platforms only.)
    bool in_order(const QString& a, const QString& b);
    // Errors, readable on light and dark backgrounds.
    QColor error_colour();

    // Runways by airport: "Izmir Adnan Menderes" with 34R, 16L ... One without a number is alone.
    struct Airport
    {
        QString name;
        QStringList runways; // whole names
    };
    std::vector<Airport> airports_of(const std::vector<ecs::NamedRunway>& runways);

    // Horizontal distance, m.
    double distance(const GeoPoint& a, const GeoPoint& b);

} // namespace fm::qt
