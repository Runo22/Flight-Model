// Class-representative parameter presets. They are starting points for game assets,
// derived from public, order-of-magnitude figures of each aircraft class.
#pragma once

#include <optional>
#include <string_view>
#include <vector>

#include "fm/vehicle_params.hpp"

namespace fm::presets
{

    FixedWingParams fast_jet();           // single-seat jet, afterburning engine
    FixedWingParams airliner_jet();       // narrow-body twin turbofan
    FixedWingParams regional_turboprop(); // twin turboprop passenger aircraft
    FixedWingParams light_propeller();    // single engine piston aircraft
    RotorcraftParams multirotor();        // small quadcopter

    // Fitted to published performance of a reference aircraft (docs/PRESETS.md).
    FixedWingParams single_engine_fighter();    // F-16C Block 50 class
    FixedWingParams twin_engine_fighter();      // F-15C class
    FixedWingParams stealth_fighter();          // TUSAS KAAN class, two engines
    FixedWingParams turboprop_trainer();        // TAI Hurkus class
    FixedWingParams jet_trainer();              // TUSAS Hurjet class supersonic jet trainer
    FixedWingParams jet_uav();                  // Bayraktar Kizilelma class jet UCAV
    FixedWingParams propeller_uav();            // TAI Anka-S class MALE UAV, one engine
    FixedWingParams twin_propeller_uav();       // TAI Aksungur class MALE UAV, two engines
    FixedWingParams light_uav();                // Bayraktar TB2 class tactical UAV
    FixedWingParams carrier_uav();              // Bayraktar TB3 class UAV
    FixedWingParams heavy_uav();                // Bayraktar Akinci class twin turboprop UCAV
    FixedWingParams tactical_airlifter();       // Airbus A400M class, four turboprops
    FixedWingParams medium_airlifter();         // Lockheed Martin C-130J class
    FixedWingParams tanker_jet();               // Boeing KC-135R class
    FixedWingParams business_jet();             // Bombardier Global 6000 class
    RotorcraftParams attack_helicopter();       // TAI T129 ATAK class
    RotorcraftParams heavy_attack_helicopter(); // Boeing AH-64D Apache class
    RotorcraftParams transport_helicopter();    // Boeing CH-47F Chinook class
    ShipParams carrier_ship();                  // TCG Anadolu class LHD (helicopter / UAV carrier)

    // A preset by its name above or the name of an aircraft it stands for: "tactical_airlifter",
    // "A400M", "F-16", "f16c", "TB2", "Akinci", "T129"... Upper / lower case, spaces, dashes and
    // Turkish letters do not matter. Empty when unknown.
    std::optional<VehicleParams> find(std::string_view name);
    // The preset names find() knows, in the order above.
    std::vector<std::string_view> names();
    // The names of aircraft find() knows for one of these, as normalized_name() writes them:
    // "tactical_airlifter" -> "a400", "a400m".
    std::vector<std::string_view> aircraft(std::string_view preset);

} // namespace fm::presets
