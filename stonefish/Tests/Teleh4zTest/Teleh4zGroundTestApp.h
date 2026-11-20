/*
    Teleh4zGroundTestApp.h
*/

#ifndef __Teleh4zGroundTestApp__
#define __Teleh4zGroundTestApp__

#include <core/GraphicalSimulationApp.h>
#include "Teleh4zGroundTestManager.h"
#include <array>
#include <cstdint>
#include <string>

class Teleh4zGroundTestApp : public sf::GraphicalSimulationApp
{
public:
    Teleh4zGroundTestApp(std::string dataDirPath,
                         sf::RenderSettings s,
                         sf::HelperSettings h,
                         Teleh4zGroundTestManager* sim);

    void DoHUD() override;
    void ProcessInputs() override;

private:
    Teleh4zGroundTestManager* manager_;
    bool gamepadConnected_;
    bool gamepadControlEnabled_;
    bool previousGamepadControlEnabled_;
    int gamepadAxisCount_;
    int gamepadButtonCount_;
    uint32_t lastGamepadTickMs_;
    std::string gamepadName_;
    std::array<sf::Scalar, 8> gamepadAxes_;
    std::array<bool, 12> gamepadButtons_;
    sf::Scalar gamepadForwardCmd_;
    sf::Scalar gamepadStrafeCmd_;
    sf::Scalar gamepadVerticalCmd_;
    sf::Scalar gamepadYawRateCmd_;
};

#endif
