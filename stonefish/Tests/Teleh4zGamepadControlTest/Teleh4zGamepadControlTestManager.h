/*
    Teleh4zGamepadControlTestManager.h
    Test manager for Teleh4z gamepad control experiment.
*/

#ifndef __Teleh4zGamepadControlTestManager__
#define __Teleh4zGamepadControlTestManager__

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
#include "../Teleh4zDynamicsValidation/SeaConditionConfig.h"
#include <mutex>

class Teleh4zGamepadControlTestManager : public sf::SimulationManager
{
public:
    Teleh4zGamepadControlTestManager(sf::Scalar stepsPerSecond,
                                      const SeaConditionConfig& config);
    ~Teleh4zGamepadControlTestManager();

    void BuildScenario() override;
    void SimulationStepCompleted(sf::Scalar dt) override;

    void setManualCommand(sf::Scalar forward, sf::Scalar turn);

    sf::Transform getRobotPose() const;
    bool isInWater() const;
    sf::Scalar getSimulationTimeSeconds() const;
    sf::Scalar getLeftThrusterSetpoint() const;
    sf::Scalar getRightThrusterSetpoint() const;

private:
    sf::Compound* baseLink_;
    sf::FeatherstoneRobot* robot_;
    sf::Servo* armLeftServo_;
    sf::Servo* armRightServo_;
    sf::Thruster* rearBottomThrusterLeft_;
    sf::Thruster* rearBottomThrusterRight_;
    sf::IMU* imu_;
    sf::Pressure* pressure_;
    sf::DVL* dvl_;

    SeaConditionConfig seaConfig_;
    sf::Scalar simulationTime_;
    int stepCounter_;
    bool inWater_;
    sf::Scalar manualForward_;
    sf::Scalar manualTurn_;
    sf::Scalar leftSetpoint_;
    sf::Scalar rightSetpoint_;
    mutable std::mutex commandMutex_;

    sf::Vector3 quatToEuler(const sf::Quaternion& q);
    void applyManualCommand();
    void buildRobot();
    void configureEnvironment();
};

#endif
