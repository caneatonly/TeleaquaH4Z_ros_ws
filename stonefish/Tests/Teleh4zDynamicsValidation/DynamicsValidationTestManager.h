/*
    DynamicsValidationTestManager.h
    Test manager for Teleh4z free-floating dynamics validation experiment.

    This manager records robot dynamics parameters under different sea conditions
    for comparison with real robot data to validate the Stonefish simulator.
*/

#ifndef __DynamicsValidationTestManager__
#define __DynamicsValidationTestManager__

#include <core/SimulationManager.h>
#include <core/NED.h>
#include <core/FeatherstoneRobot.h>
#include <entities/solids/Compound.h>
#include <entities/solids/Polyhedron.h>
#include <actuators/Servo.h>
#include <actuators/Thruster.h>
#include <sensors/scalar/IMU.h>
#include <sensors/scalar/Pressure.h>
#include <sensors/scalar/DVL.h>
#include "DynamicsLogger.h"
#include "SeaConditionConfig.h"

class DynamicsValidationTestManager : public sf::SimulationManager
{
public:
    DynamicsValidationTestManager(sf::Scalar stepsPerSecond,
                                   const SeaConditionConfig& config,
                                   const std::string& outputDir);
    ~DynamicsValidationTestManager();

    void BuildScenario() override;
    void SimulationStepCompleted(sf::Scalar dt) override;

    // Configuration
    void setLogDuration(sf::Scalar duration);
    void setSamplingRate(sf::Scalar hz);

    // State queries
    sf::Transform getRobotPose() const;
    bool isInWater() const;
    bool isLoggingComplete() const;
    int getDataPointCount() const;

private:
    // Robot components
    sf::Compound* baseLink_;
    sf::FeatherstoneRobot* robot_;
    sf::Servo* armLeftServo_;
    sf::Servo* armRightServo_;

    // Rear-bottom thrusters
    sf::Thruster* rearBottomThrusterLeft_;
    sf::Thruster* rearBottomThrusterRight_;

    // Sensors
    sf::IMU* imu_;
    sf::Pressure* pressure_;
    sf::DVL* dvl_;

    // Data logging
    DynamicsLogger* logger_;
    SeaConditionConfig seaConfig_;
    std::string outputDir_;

    // Timing
    sf::Scalar simulationTime_;
    sf::Scalar logDuration_;
    sf::Scalar samplingInterval_;
    sf::Scalar lastSampleTime_;
    int stepCounter_;

    // State
    bool inWater_;
    bool loggingComplete_;

    // Helper methods
    sf::Vector3 quatToEuler(const sf::Quaternion& q);
    void collectDataPoint();
    void buildRobot();
    void configureEnvironment();
};

#endif
