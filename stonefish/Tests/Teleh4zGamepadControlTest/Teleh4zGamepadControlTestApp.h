/*
    Teleh4zGamepadControlTestApp.h
*/

#ifndef __Teleh4zGamepadControlTestApp__
#define __Teleh4zGamepadControlTestApp__

#include <core/GraphicalSimulationApp.h>
#include "Teleh4zGamepadControlTestManager.h"
#include "../common/GamepadCommandMapper.h"

class Teleh4zGamepadControlTestApp : public sf::GraphicalSimulationApp
{
public:
    Teleh4zGamepadControlTestApp(std::string dataDirPath,
                                 sf::RenderSettings s,
                                 sf::HelperSettings h,
                                 Teleh4zGamepadControlTestManager* sim);

    void ProcessInputs() override;
    void DoHUD() override;

private:
    Teleh4zGamepadControlTestManager* manager_;
    GamepadCommandMapper mapper_;
    bool reportedMissingJoystick_;
    bool reportedJoystickReady_;
};

#endif
