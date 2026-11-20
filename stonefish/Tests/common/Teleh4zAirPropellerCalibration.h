#ifndef __Teleh4zAirPropellerCalibration__
#define __Teleh4zAirPropellerCalibration__

#include <actuators/Propeller.h>

#include <memory>

// 24 V static bench data for the Teleh4z 2307.5 V3 (1960KV) motor with a
// GEMFAN 51466-3 propeller. Thrust values are converted from gram-force to N.
inline std::shared_ptr<const sf::AirPropellerCalibration>
MakeTeleh4zAirPropellerCalibration()
{
    static const auto calibration = std::make_shared<const sf::AirPropellerCalibration>(
        sf::AirPropellerCalibration{
            {0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0},
            {0.0, 5000.0, 9000.0, 12900.0, 16400.0, 19100.0,
             22200.0, 24900.0, 27100.0, 28700.0, 31200.0},
            {0.0, 0.44129925, 1.48080415, 3.20677455, 5.22694445,
             7.50208725, 9.93413645, 12.72903170, 15.50431365,
             17.79906975, 20.49589850},
            {0.0, 0.3, 1.1, 2.8, 5.3, 8.4, 13.1, 19.6, 25.9, 33.7, 43.2},
            {0.0, 7.2, 26.4, 67.2, 127.2, 201.6, 314.4, 470.4,
             621.6, 808.8, 1036.8}
        });
    return calibration;
}

#endif
