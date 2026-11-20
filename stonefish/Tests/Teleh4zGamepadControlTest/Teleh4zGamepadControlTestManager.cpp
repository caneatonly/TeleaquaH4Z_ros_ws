/*
    Teleh4zGamepadControlTestManager.cpp
    Teleh4z free-floating gamepad control test.
*/

#include "Teleh4zGamepadControlTestManager.h"

#include <entities/solids/Polyhedron.h>
#include <entities/solids/Compound.h>
#include <entities/statics/Plane.h>
#include <entities/forcefields/Uniform.h>
#include <core/FeatherstoneRobot.h>
#include <actuators/Thruster.h>
#include <actuators/ActuatorDynamics.h>
#include <utils/SystemUtil.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

namespace
{
constexpr sf::Scalar kMinSetpoint = -1.0;
constexpr sf::Scalar kMaxSetpoint = 1.0;
constexpr sf::Scalar kRearBottomThrusterX = -0.115;
constexpr sf::Scalar kRearBottomThrusterY = 0.025;
constexpr sf::Scalar kRearBottomThrusterZ = -0.0325;
constexpr sf::Scalar kWaterThrusterTau = 0.01875;
constexpr sf::Scalar kWaterThrustCoefficient = 1.224e-6;

sf::Scalar clampSetpoint(sf::Scalar value)
{
    return std::max(kMinSetpoint, std::min(kMaxSetpoint, value));
}
}

Teleh4zGamepadControlTestManager::Teleh4zGamepadControlTestManager(
    sf::Scalar stepsPerSecond,
    const SeaConditionConfig& config)
    : SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI,
                        sf::CollisionFilteringType::COLLISION_EXCLUSIVE)
    , baseLink_(nullptr)
    , robot_(nullptr)
    , armLeftServo_(nullptr)
    , armRightServo_(nullptr)
    , rearBottomThrusterLeft_(nullptr)
    , rearBottomThrusterRight_(nullptr)
    , imu_(nullptr)
    , pressure_(nullptr)
    , dvl_(nullptr)
    , seaConfig_(config)
    , simulationTime_(0.0)
    , stepCounter_(0)
    , inWater_(false)
    , manualForward_(0.0)
    , manualTurn_(0.0)
    , leftSetpoint_(0.0)
    , rightSetpoint_(0.0)
{
}

Teleh4zGamepadControlTestManager::~Teleh4zGamepadControlTestManager()
{
}

sf::Vector3 Teleh4zGamepadControlTestManager::quatToEuler(const sf::Quaternion& q)
{
    sf::Scalar ysqr = q.y() * q.y();
    sf::Scalar t0 = 2.0 * (q.w() * q.x() + q.y() * q.z());
    sf::Scalar t1 = 1.0 - 2.0 * (q.x() * q.x() + ysqr);
    sf::Scalar roll = std::atan2(t0, t1);

    sf::Scalar t2 = 2.0 * (q.w() * q.y() - q.z() * q.x());
    t2 = std::max(sf::Scalar(-1.0), std::min(sf::Scalar(1.0), t2));
    sf::Scalar pitch = std::asin(t2);

    sf::Scalar t3 = 2.0 * (q.w() * q.z() + q.x() * q.y());
    sf::Scalar t4 = 1.0 - 2.0 * (ysqr + q.z() * q.z());
    sf::Scalar yaw = std::atan2(t3, t4);

    return sf::Vector3(roll, pitch, yaw);
}

void Teleh4zGamepadControlTestManager::BuildScenario()
{
    std::cout << "========================================" << std::endl;
    std::cout << "Building Teleh4z Gamepad Control Scenario" << std::endl;
    std::cout << "Condition: " << seaConfig_.getDescription() << std::endl;
    std::cout << "Wave Height: " << seaConfig_.waveHeight << " m" << std::endl;
    std::cout << "Current Velocity: " << seaConfig_.currentVelocity << " m/s" << std::endl;
    std::cout << "========================================" << std::endl;

    CreateMaterial("CarbonFiber", 800.0, 0.3);
    CreateMaterial("Plastic", 500.0, 0.5);
    CreateMaterial("Aluminium", 2700.0, 0.7);
    CreateMaterial("Neutral", 1000.0, 0.5);
    CreateMaterial("Ground", 1000.0, 1.0);

    SetMaterialsInteraction("CarbonFiber", "CarbonFiber", 0.5, 0.3);
    SetMaterialsInteraction("Plastic", "Plastic", 0.6, 0.4);
    SetMaterialsInteraction("Aluminium", "Aluminium", 0.4, 0.2);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);

    CreateLook("body_color", sf::Color::RGB(0.15f, 0.15f, 0.15f), 0.4f, 0.3f);
    CreateLook("buoyancy_shell", sf::Color::RGB(0.9f, 0.9f, 0.2f), 0.5f, 0.0f);
    CreateLook("arm_color", sf::Color::RGB(0.2f, 0.2f, 0.2f), 0.3f, 0.5f);
    CreateLook("propeller_water", sf::Color::RGB(0.1f, 0.1f, 0.1f), 0.2f, 0.8f);

    configureEnvironment();
    buildRobot();

    std::cout << "Solving initial conditions..." << std::endl;
    SolveICProblem();

    std::cout << "========================================" << std::endl;
    std::cout << "Scenario build complete. Use the Xbox left stick for forward/turn control." << std::endl;
    std::cout << "========================================" << std::endl;
}

void Teleh4zGamepadControlTestManager::configureEnvironment()
{
    EnableOcean(seaConfig_.waveHeight);
    getOcean()->setWaterType(0.25);

    if (seaConfig_.currentVelocity > 0.0) {
        sf::Vector3 currentDir(
            seaConfig_.getCurrentVx(),
            seaConfig_.getCurrentVy(),
            0.0
        );
        getOcean()->AddVelocityField(new sf::Uniform(currentDir));
        std::cout << "Added uniform current: (" << currentDir.x() << ", "
                  << currentDir.y() << ", 0) m/s" << std::endl;
    }

    getAtmosphere()->SetSunPosition(0.0, 60.0);
    getNED()->Init(41.77737, 3.03376, 0.0);

    sf::Plane* seabed = new sf::Plane("Seabed", 100.0, "Ground", "body_color");
    AddStaticEntity(seabed, sf::Transform(sf::IQ(), sf::Vector3(0, 0, 10.0)));
}

void Teleh4zGamepadControlTestManager::buildRobot()
{
    std::cout << "Building Teleh4z robot..." << std::endl;

    sf::BodyPhysicsSettings phy;
    phy.mode = sf::BodyPhysicsMode::FLOATING;
    phy.collisions = true;
    phy.buoyancy = true;

    sf::Polyhedron* bodyMain = new sf::Polyhedron(
        "body_main", phy,
        sf::GetDataPath() + "teleh4z_body.obj",
        sf::Scalar(1.0), sf::I4(),
        "CarbonFiber", "body_color"
    );

    sf::Polyhedron* buoyancyShell = new sf::Polyhedron(
        "buoyancy_shell", phy,
        sf::GetDataPath() + "teleh4z_buoyancy_shell.obj",
        sf::Scalar(1.0), sf::I4(),
        "Plastic", "buoyancy_shell"
    );

    baseLink_ = new sf::Compound("base_link", phy, bodyMain, sf::I4());
    baseLink_->AddExternalPart(buoyancyShell, sf::I4());

    sf::Polyhedron* armLeft = new sf::Polyhedron(
        "arm_left_link", phy,
        sf::GetDataPath() + "teleh4z_arm_left.obj",
        sf::Scalar(1.0), sf::I4(),
        "CarbonFiber", "arm_color"
    );

    sf::Polyhedron* armRight = new sf::Polyhedron(
        "arm_right_link", phy,
        sf::GetDataPath() + "teleh4z_arm_right.obj",
        sf::Scalar(1.0), sf::I4(),
        "CarbonFiber", "arm_color"
    );

    std::vector<sf::SolidEntity*> otherLinks;
    otherLinks.push_back(armLeft);
    otherLinks.push_back(armRight);

    robot_ = new sf::FeatherstoneRobot("teleh4z", false);
    robot_->DefineLinks(baseLink_, otherLinks, false);

    robot_->DefineRevoluteJoint(
        "arm_left_joint",
        "base_link", "arm_left_link",
        sf::Transform(sf::IQ(), sf::Vector3(0.0219, 0.0445, 0.0705)),
        sf::Vector3(1.0, 0.0, 0.0),
        std::make_pair(0.0, 1.5708)
    );

    robot_->DefineRevoluteJoint(
        "arm_right_joint",
        "base_link", "arm_right_link",
        sf::Transform(sf::IQ(), sf::Vector3(0.0219, -0.0445, 0.0705)),
        sf::Vector3(-1.0, 0.0, 0.0),
        std::make_pair(0.0, 1.5708)
    );

    robot_->BuildKinematicStructure();

    armLeftServo_ = new sf::Servo("arm_left_servo", 0.5, 0.5, 10.0);
    armRightServo_ = new sf::Servo("arm_right_servo", 0.5, 0.5, 10.0);

    robot_->AddJointActuator(armLeftServo_, "arm_left_joint");
    robot_->AddJointActuator(armRightServo_, "arm_right_joint");

    const sf::Scalar initialArmAngle = 0.0;
    armLeftServo_->setDesiredPosition(initialArmAngle);
    armRightServo_->setDesiredPosition(initialArmAngle);

    imu_ = new sf::IMU("imu");
    pressure_ = new sf::Pressure("pressure");
    dvl_ = new sf::DVL("dvl", 30.0, false);

    robot_->AddLinkSensor(imu_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));
    robot_->AddLinkSensor(pressure_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));
    robot_->AddLinkSensor(dvl_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));

    sf::BodyPhysicsSettings propPhy;
    propPhy.mode = sf::BodyPhysicsMode::SUBMERGED;
    propPhy.collisions = false;
    propPhy.buoyancy = false;

    std::shared_ptr<sf::Polyhedron> propeller = std::make_shared<sf::Polyhedron>(
        "rear_bottom_propeller", propPhy,
        sf::GetDataPath() + "teleh4z_waterprop.obj",
        sf::Scalar(1.0), sf::I4(),
        "Aluminium", "propeller_water"
    );

    std::shared_ptr<sf::FirstOrder> leftRotorModel =
        std::make_shared<sf::FirstOrder>(kWaterThrusterTau);
    std::shared_ptr<sf::FirstOrder> rightRotorModel =
        std::make_shared<sf::FirstOrder>(kWaterThrusterTau);
    std::shared_ptr<sf::QuadraticThrust> leftThrustModel =
        std::make_shared<sf::QuadraticThrust>(kWaterThrustCoefficient);
    std::shared_ptr<sf::QuadraticThrust> rightThrustModel =
        std::make_shared<sf::QuadraticThrust>(kWaterThrustCoefficient);

    rearBottomThrusterLeft_ = new sf::Thruster(
        "ThrusterRearBottomLeft",
        propeller,
        leftRotorModel,
        leftThrustModel,
        0.1,
        true,
        3500.0,
        false,
        true
    );

    rearBottomThrusterRight_ = new sf::Thruster(
        "ThrusterRearBottomRight",
        propeller,
        rightRotorModel,
        rightThrustModel,
        0.1,
        true,
        3500.0,
        false,
        true
    );

    sf::Transform leftOrigin(
        sf::IQ(),
        sf::Vector3(kRearBottomThrusterX, kRearBottomThrusterY, kRearBottomThrusterZ)
    );
    robot_->AddLinkActuator(rearBottomThrusterLeft_, "base_link", leftOrigin);

    sf::Transform rightOrigin(
        sf::IQ(),
        sf::Vector3(kRearBottomThrusterX, -kRearBottomThrusterY, kRearBottomThrusterZ)
    );
    robot_->AddLinkActuator(rearBottomThrusterRight_, "base_link", rightOrigin);

    std::cout << "Added 2 rear-bottom thrusters at positions:" << std::endl;
    std::cout << "  Left: (" << kRearBottomThrusterX << ", "
              << kRearBottomThrusterY << ", " << kRearBottomThrusterZ << ")" << std::endl;
    std::cout << "  Right: (" << kRearBottomThrusterX << ", "
              << -kRearBottomThrusterY << ", " << kRearBottomThrusterZ << ")" << std::endl;

    AddRobot(robot_, sf::Transform(sf::Quaternion(0.0, 0.0, M_PI), sf::Vector3(0.0, 0.0, 0.0)));

    std::cout << "Robot built successfully." << std::endl;
}

void Teleh4zGamepadControlTestManager::SimulationStepCompleted(sf::Scalar dt)
{
    if (!robot_) return;

    simulationTime_ += dt;

    sf::Transform pose = robot_->getTransform();
    sf::Vector3 pos = pose.getOrigin();
    inWater_ = (pos.z() > 0.0);

    applyManualCommand();

    if (stepCounter_ % 500 == 0) {
        std::cout << "[t=" << std::fixed << std::setprecision(2) << simulationTime_
                  << "s] Pos: (" << pos.x() << ", " << pos.y() << ", " << pos.z() << ") "
                  << "Setpoint: L=" << leftSetpoint_
                  << " R=" << rightSetpoint_
                  << " Thrust: L=" << (rearBottomThrusterLeft_ ? rearBottomThrusterLeft_->getThrust() : 0.0)
                  << "N R=" << (rearBottomThrusterRight_ ? rearBottomThrusterRight_->getThrust() : 0.0)
                  << "N" << std::endl;
    }

    stepCounter_++;
}

void Teleh4zGamepadControlTestManager::setManualCommand(sf::Scalar forward, sf::Scalar turn)
{
    std::lock_guard<std::mutex> lock(commandMutex_);
    manualForward_ = clampSetpoint(forward);
    manualTurn_ = clampSetpoint(turn);
}

void Teleh4zGamepadControlTestManager::applyManualCommand()
{
    sf::Scalar forward = 0.0;
    sf::Scalar turn = 0.0;
    {
        std::lock_guard<std::mutex> lock(commandMutex_);
        forward = manualForward_;
        turn = manualTurn_;
    }

    leftSetpoint_ = clampSetpoint(forward + turn);
    rightSetpoint_ = clampSetpoint(forward - turn);

    if (rearBottomThrusterLeft_) {
        rearBottomThrusterLeft_->setSetpoint(leftSetpoint_);
    }
    if (rearBottomThrusterRight_) {
        rearBottomThrusterRight_->setSetpoint(rightSetpoint_);
    }
}

sf::Transform Teleh4zGamepadControlTestManager::getRobotPose() const
{
    if (robot_) {
        return robot_->getTransform();
    }
    return sf::Transform::getIdentity();
}

bool Teleh4zGamepadControlTestManager::isInWater() const
{
    return inWater_;
}

sf::Scalar Teleh4zGamepadControlTestManager::getSimulationTimeSeconds() const
{
    return simulationTime_;
}

sf::Scalar Teleh4zGamepadControlTestManager::getLeftThrusterSetpoint() const
{
    return leftSetpoint_;
}

sf::Scalar Teleh4zGamepadControlTestManager::getRightThrusterSetpoint() const
{
    return rightSetpoint_;
}
