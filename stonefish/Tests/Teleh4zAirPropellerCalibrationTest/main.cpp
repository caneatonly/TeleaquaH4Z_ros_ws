#include "../common/Teleh4zAirPropellerCalibration.h"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace
{
void expectNear(double actual, double expected, double tolerance, const char* name)
{
    if (std::abs(actual - expected) > tolerance)
    {
        std::cerr << name << ": expected " << expected << ", got " << actual << std::endl;
        std::exit(EXIT_FAILURE);
    }
}
}

int main()
{
    const auto calibration = MakeTeleh4zAirPropellerCalibration();
    if (!calibration || !calibration->isValid())
    {
        std::cerr << "Teleh4z air calibration is invalid" << std::endl;
        return EXIT_FAILURE;
    }

    constexpr double kRpm[] = {
        0.0, 5000.0, 9000.0, 12900.0, 16400.0, 19100.0,
        22200.0, 24900.0, 27100.0, 28700.0, 31200.0
    };
    constexpr double kThrustN[] = {
        0.0, 0.44129925, 1.48080415, 3.20677455, 5.22694445,
        7.50208725, 9.93413645, 12.72903170, 15.50431365,
        17.79906975, 20.49589850
    };

    for (int i = 0; i <= 10; ++i)
    {
        const double throttle = static_cast<double>(i) / 10.0;
        expectNear(calibration->rpmForThrottle(throttle), kRpm[i], 1e-9,
                   "rpmForThrottle");
        expectNear(calibration->thrustForRpm(kRpm[i]), kThrustN[i], 1e-9,
                   "thrustForRpm");
    }

    expectNear(calibration->rpmForThrottle(-0.5), -19100.0, 1e-9,
               "reverse rpmForThrottle");
    expectNear(calibration->rpmForThrottle(2.0), 31200.0, 1e-9,
               "upper throttle clamp");
    expectNear(calibration->rpmForThrottle(-2.0), -31200.0, 1e-9,
               "lower throttle clamp");
    expectNear(calibration->thrustForRpm(40000.0), 20.49589850, 1e-9,
               "upper RPM clamp");

    std::cout << "Teleh4z air propeller calibration checks passed" << std::endl;
    return EXIT_SUCCESS;
}
