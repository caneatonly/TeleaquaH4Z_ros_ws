/*
    Teleh4zTestManager.h
    Stonefish test manager for Teleh4z water-air cross-domain robot.

    This file implements a simulation manager for testing the Teleh4z robot,
    which features:
    - 4 water propellers for underwater operation
    - 4 air propellers for aerial flight
    - 2 folding arms (0-90 degrees) that deploy for flight mode
*/

#ifndef __Teleh4zTestManager__
#define __Teleh4zTestManager__

#include <core/SimulationManager.h>
#include <core/NED.h>
#include <core/FeatherstoneRobot.h>
#include <entities/solids/Compound.h>
#include <entities/solids/Polyhedron.h>
#include <actuators/HybridPropellerManager.h>
#include <sensors/scalar/IMU.h>
#include <sensors/scalar/Pressure.h>
#include <sensors/scalar/DVL.h>
#include <actuators/Servo.h>

class Teleh4zTestManager : public sf::SimulationManager
{
public:
    Teleh4zTestManager(sf::Scalar stepsPerSecond);
    ~Teleh4zTestManager();

    void BuildScenario() override;
    void SimulationStepCompleted(sf::Scalar dt) override;

    // Control methods
    void setArmAngle(bool leftArm, sf::Scalar angle);
    void setWaterPropeller(int index, sf::Scalar setpoint);
    void setAirPropeller(int index, sf::Scalar setpoint);

    // State queries
    sf::Transform getRobotPose() const;
    bool isInWater() const;

private:
    // Robot components
    sf::Compound* baseLink_;
    sf::FeatherstoneRobot* robot_;

    // Hybrid propellers (water-air)
    std::vector<sf::HybridPropellerManager*> waterProps_;  // 4 个混合推进器
    std::vector<sf::HybridPropellerManager*> airProps_;    // 保留（暂不使用）

    // Propeller parameters
    static constexpr sf::Scalar PROPELLER_DIAMETER = 0.1;
    static constexpr sf::Scalar MAX_SETPOINT_AIR = 1000.0;
    static constexpr sf::Scalar MAX_SETPOINT_WATER = 100.0;

    // Arm servos
    sf::Servo* armLeftServo_;
    sf::Servo* armRightServo_;

    // Sensors
    sf::IMU* imu_;
    sf::Pressure* pressure_;
    sf::DVL* dvl_;

    // State
    bool inWater_;
    int stepCounter_;

    // Helper methods
    sf::Vector3 quatToEuler(const sf::Quaternion& q);
    void updateEnvironmentDetection();
};

#endif