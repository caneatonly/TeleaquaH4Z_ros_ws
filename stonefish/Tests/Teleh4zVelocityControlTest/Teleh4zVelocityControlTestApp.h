/*
    Teleh4zVelocityControlTestApp.h
*/

#ifndef __Teleh4zVelocityControlTestApp__
#define __Teleh4zVelocityControlTestApp__

#include <core/GraphicalSimulationApp.h>
#include "Teleh4zVelocityControlTestManager.h"
#include <array>
#include <cstdint>
#include <string>

class Teleh4zVelocityControlTestApp : public sf::GraphicalSimulationApp
{
public:
    Teleh4zVelocityControlTestApp(std::string dataDirPath,
                         sf::RenderSettings s,
                         sf::HelperSettings h,
                         Teleh4zVelocityControlTestManager* sim);

    void DoHUD() override;
    void ProcessInputs() override;

private:
    Teleh4zVelocityControlTestManager* manager_;
    bool gamepadConnected_;
    bool gamepadControlEnabled_;
    bool previousGamepadControlEnabled_;
    int gamepadAxisCount_;
    int gamepadButtonCount_;
    uint32_t lastGamepadTickMs_;
    std::string gamepadName_;
    std::array<sf::Scalar, 8> gamepadAxes_;
    std::array<bool, 12> gamepadButtons_;
    std::array<bool, 12> previousGamepadButtons_;
    sf::Scalar gamepadForwardCmd_;
    sf::Scalar gamepadStrafeCmd_;
    sf::Scalar gamepadVerticalCmd_;
    sf::Scalar gamepadYawRateCmd_;
};

#endif
