/*
    Teleh4zZAxisCrossDomainReverseTestManager.cpp
*/

#include "Teleh4zZAxisCrossDomainReverseTestManager.h"

#include <actuators/ActuatorDynamics.h>
#include <core/FeatherstoneRobot.h>
#include <core/NED.h>
#include <core/SimulationApp.h>
#include <entities/FeatherstoneEntity.h>
#include <entities/solids/Polyhedron.h>
#include <entities/statics/Plane.h>
#include <utils/SystemUtil.hpp>

#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>

Teleh4zZAxisCrossDomainReverseTestManager::Teleh4zZAxisCrossDomainReverseTestManager(sf::Scalar stepsPerSecond)
    : SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI, sf::CollisionFilteringType::COLLISION_EXCLUSIVE)
    , baseLink_(nullptr)
    , robot_(nullptr)
    , imu_(nullptr)
    , targetX_(0.0)
    , targetY_(0.0)
    , targetAlt_(-0.70)
    , targetRoll_(0.0)
    , targetPitch_(0.0)
    , targetYawRate_(M_PI)
    , minSp_(-1.0)
    , maxSp_(1.0)
    , maxSetpointAir_(150000.0)
    , maxSetpointWater_(700.0)
    , waterThrottleLimit_(0.6)
    , zWater_(1.0)
    , zAir_(-0.70)
    , airHoverDuration_(5.0)
    , waterHoldDuration_(8.0)
    , missionTimer_(0.0)
    , missionState_(ZAxisMissionState::AIR_HOVER)
    , lastInWater_(false)
    , firstModeUpdate_(true)
    , isKilled_(false)
    , autoTestEnabled_(false)
    , debugSinglePropEnabled_(false)
    , stepCounter_(0)
    , debugPropIndex_(-1)
    , simulationTime_(0.0)
    , autoTestDuration_(0.0)
    , lastThrottle_(0.0)
    , debugPropSetpoint_(-0.3)
    , lastLinearVelocity_(0.0, 0.0, 0.0)
{
    setAirPIDParams();

    if (const char* env = std::getenv("SF_ZAXIS_INITIAL_Z")) zAir_ = std::stod(env);
    if (const char* env = std::getenv("SF_ZAXIS_WATER_Z")) zWater_ = std::stod(env);
    if (const char* env = std::getenv("SF_AIR_HOVER_DURATION")) {
        airHoverDuration_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_WATER_HOLD_DURATION")) {
        waterHoldDuration_ = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_MAX_SETPOINT_AIR")) {
        maxSetpointAir_ = std::max(sf::Scalar(1.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_MAX_SETPOINT_WATER")) {
        maxSetpointWater_ = std::max(sf::Scalar(0.001), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_WATER_THROTTLE_LIMIT")) {
        waterThrottleLimit_ = clampScalar(sf::Scalar(std::stod(env)), sf::Scalar(0.05), sf::Scalar(1.0));
    }
    if (const char* env = std::getenv("SF_AUTOTEST_DURATION")) {
        autoTestDuration_ = std::stod(env);
        autoTestEnabled_ = autoTestDuration_ > 0.0;
    }
    if (const char* env = std::getenv("SF_DEBUG_PROP_INDEX")) {
        debugPropIndex_ = std::stoi(env);
        debugSinglePropEnabled_ = debugPropIndex_ >= 0 && debugPropIndex_ < 4;
    }
    if (const char* env = std::getenv("SF_DEBUG_PROP_SETPOINT")) {
        debugPropSetpoint_ = clampScalar(sf::Scalar(std::stod(env)), minSp_, maxSp_);
    }

    targetAlt_ = zAir_;
}

sf::Scalar Teleh4zZAxisCrossDomainReverseTestManager::clampScalar(sf::Scalar v, sf::Scalar lo, sf::Scalar hi)
{
    return std::max(lo, std::min(hi, v));
}

sf::Scalar Teleh4zZAxisCrossDomainReverseTestManager::wrapPi(sf::Scalar angle)
{
    while (angle > M_PI) angle -= sf::Scalar(2.0 * M_PI);
    while (angle < -M_PI) angle += sf::Scalar(2.0 * M_PI);
    return angle;
}

sf::Vector3 Teleh4zZAxisCrossDomainReverseTestManager::quatToEuler(const sf::Quaternion& q) const
{
    sf::Scalar ysqr = q.y() * q.y();
    sf::Scalar t0 = 2 * (q.w() * q.x() + q.y() * q.z());
    sf::Scalar t1 = 1 - 2 * (q.x() * q.x() + ysqr);
    sf::Scalar roll = std::atan2(t0, t1);
    sf::Scalar t2 = 2 * (q.w() * q.y() - q.z() * q.x());
    t2 = std::max(sf::Scalar(-1), std::min(sf::Scalar(1), t2));
    sf::Scalar pitch = std::asin(t2);
    sf::Scalar t3 = 2 * (q.w() * q.z() + q.x() * q.y());
    sf::Scalar t4 = 1 - 2 * (ysqr + q.z() * q.z());
    sf::Scalar yaw = std::atan2(t3, t4);
    return sf::Vector3(roll, pitch, yaw);
}

sf::Vector3 Teleh4zZAxisCrossDomainReverseTestManager::modelEulerToRobotEuler(const sf::Vector3& modelEuler) const
{
    return sf::Vector3(wrapPi(modelEuler.x() - sf::Scalar(M_PI)), modelEuler.y(), modelEuler.z());
}

void Teleh4zZAxisCrossDomainReverseTestManager::setAirPIDParams()
{
    pidPosX_ = PIDCtrl(0.08, 0.0, 0.18);
    pidPosY_ = PIDCtrl(0.08, 0.0, 0.18);
    pidAlt_ = PIDCtrl(0.5, 1.0, 0.5);
    pidRoll_ = PIDCtrl(0.2, 0.0, 0.1);
    pidPitch_ = PIDCtrl(0.2, 0.0, 0.1);
    pidYawRate_ = PIDCtrl(0.2, 0.0, 0.1);
}

void Teleh4zZAxisCrossDomainReverseTestManager::setWaterPIDParams()
{
    pidPosX_ = PIDCtrl(1.0, 0.0, 0.1);
    pidPosY_ = PIDCtrl(1.0, 0.0, 0.1);
    pidAlt_ = PIDCtrl(7.0, 3.5, 0.5);
    // 反向跨域（空中→水中）入水冲击更大，增大微分项以提供更强的姿态阻尼
    pidRoll_ = PIDCtrl(0.4, 0.0, 0.4);
    pidPitch_ = PIDCtrl(0.4, 0.0, 0.4);
    pidYawRate_ = PIDCtrl(0.0, 0.0, 0.3);
}

void Teleh4zZAxisCrossDomainReverseTestManager::resetAllPID()
{
    pidPosX_.reset();
    pidPosY_.reset();
    pidAlt_.reset();
    pidRoll_.reset();
    pidPitch_.reset();
    pidYawRate_.reset();
}

void Teleh4zZAxisCrossDomainReverseTestManager::applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd)
{
    const sf::Scalar kRoll = 1.2;
    const sf::Scalar kPitch = 1.0;
    const sf::Scalar kYaw = 1.8;
    const sf::Scalar frontCollectiveScale = 1.0;
    const sf::Scalar backCollectiveScale = 1.0;

    // Teleh4z X layout:
    // 0 left-front, 1 left-back, 2 right-front, 3 right-back.
    sf::Scalar thrust0 = frontCollectiveScale * th + kRoll * rollCmd - kPitch * pitchCmd - kYaw * yawCmd;
    sf::Scalar thrust1 = backCollectiveScale * th + kRoll * rollCmd + kPitch * pitchCmd + kYaw * yawCmd;
    sf::Scalar thrust2 = frontCollectiveScale * th - kRoll * rollCmd - kPitch * pitchCmd + kYaw * yawCmd;
    sf::Scalar thrust3 = backCollectiveScale * th - kRoll * rollCmd + kPitch * pitchCmd - kYaw * yawCmd;

    std::array<sf::Scalar, 4> sp{
        thrust0,
        thrust1,
        thrust2,
        thrust3
    };

    for (size_t i = 0; i < props_.size() && i < sp.size(); ++i) {
        if (!props_[i]) continue;
        props_[i]->setSetpoint(clampScalar(sp[i], minSp_, maxSp_));
    }
}

void Teleh4zZAxisCrossDomainReverseTestManager::applyDebugSingleProp()
{
    for (size_t i = 0; i < props_.size(); ++i) {
        if (!props_[i]) continue;
        const bool selected = static_cast<int>(i) == debugPropIndex_;
        props_[i]->setSetpoint(selected ? debugPropSetpoint_ : sf::Scalar(0.0));
    }
    lastThrottle_ = debugPropSetpoint_;
}

void Teleh4zZAxisCrossDomainReverseTestManager::logDebugSingleProp(const sf::Vector3& pos, const sf::Vector3& euler) const
{
    std::cout << "[DEBUG_PROP] t=" << simulationTime_
              << " index=" << debugPropIndex_
              << " cmd=" << debugPropSetpoint_
              << " pos=(" << pos.x() << ", " << pos.y() << ", " << pos.z() << ")"
              << " rpy=(" << euler.x() << ", " << euler.y() << ", " << euler.z() << ")";

    for (size_t i = 0; i < props_.size(); ++i) {
        const auto* prop = props_[i];
        if (!prop) continue;
        std::cout << " p" << i
                  << "{sp=" << prop->getSetpoint()
                  << ",om=" << prop->getOmega()
                  << ",T=" << prop->getThrust()
                  << ",Tw=" << prop->getThrusterThrust()
                  << ",Ta=" << prop->getPropellerThrust()
                  << ",sub=" << (prop->getCurrentInWater() ? 1 : 0)
                  << ",ratio=" << prop->getSubmergedRatioFiltered()
                  << "}";
    }
    std::cout << std::endl;
}

void Teleh4zZAxisCrossDomainReverseTestManager::BuildScenario()
{
    simulationTime_ = 0.0;
    stepCounter_ = 0;
    missionTimer_ = 0.0;
    missionState_ = ZAxisMissionState::AIR_HOVER;
    targetX_ = 0.0;
    targetY_ = 0.0;
    targetAlt_ = zAir_;
    targetYawRate_ = 0;
    isKilled_ = false;
    firstModeUpdate_ = true;
    lastInWater_ = false;
    lastThrottle_ = 0.0;
    lastLinearVelocity_ = sf::Vector3(0.0, 0.0, 0.0);
    resetAllPID();

    sf::Scalar erp, stopErp;
    getJointErp(erp, stopErp);
    sf::Scalar erp2 = getDynamicsWorld()->getSolverInfo().m_erp2;
    sf::Scalar globalDamping = getDynamicsWorld()->getSolverInfo().m_damping;
    sf::Scalar globalFriction = getDynamicsWorld()->getSolverInfo().m_friction;
    sf::Scalar linSleep, angSleep;
    getSleepingThresholds(linSleep, angSleep);
    globalDamping = 0.1;
    setSolverParams(erp, stopErp, erp2, globalDamping, globalFriction, linSleep, angSleep);
    setFluidDynamicsPrescaler(1);

    sf::Scalar waveHeight = 0.0;
    if (const char* env = std::getenv("SF_WAVE_HEIGHT")) {
        waveHeight = std::max(sf::Scalar(0.0), sf::Scalar(std::stod(env)));
    }
    EnableOcean(waveHeight);
    getOcean()->setWaterType(0.2);
    getOcean()->EnableCurrents();
    getAtmosphere()->SetSunPosition(0.0, 60.0);
    getNED()->Init(41.77737, 3.03376, 0.0);

    sf::Scalar carbonDensity = 950.0;
    sf::Scalar plasticDensity = 950.0;
    if (const char* env = std::getenv("SF_CARBON_DENSITY")) {
        carbonDensity = std::max(sf::Scalar(1.0), sf::Scalar(std::stod(env)));
    }
    if (const char* env = std::getenv("SF_PLASTIC_DENSITY")) {
        plasticDensity = std::max(sf::Scalar(1.0), sf::Scalar(std::stod(env)));
    }

    CreateMaterial("CarbonFiber", carbonDensity, 0.3);
    CreateMaterial("Plastic", plasticDensity, 0.5);
    CreateMaterial("Aluminium", 2700.0, 0.7);
    CreateMaterial("Fiberglass", 1500.0, 0.4);
    CreateMaterial("Ground", 1000.0, 1.0);

    SetMaterialsInteraction("CarbonFiber", "CarbonFiber", 0.5, 0.3);
    SetMaterialsInteraction("Plastic", "Plastic", 0.6, 0.4);
    SetMaterialsInteraction("Fiberglass", "Fiberglass", 0.5, 0.3);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);
    SetMaterialsInteraction("CarbonFiber", "Ground", 0.5, 0.3);

    CreateLook("body_color", sf::Color::RGB(0.15f, 0.15f, 0.15f), 0.4f, 0.3f);
    CreateLook("buoyancy_shell", sf::Color::RGB(0.9f, 0.9f, 0.2f), 0.5f, 0.0f);
    CreateLook("arm_color", sf::Color::RGB(0.2f, 0.2f, 0.2f), 0.3f, 0.5f);
    CreateLook("propeller_red", sf::Color::RGB(0.6f, 0.1f, 0.1f), 0.3f, 0.3f);
    CreateLook("propeller_blue", sf::Color::RGB(0.1f, 0.2f, 0.6f), 0.3f, 0.3f);
    CreateLook("ground_color", sf::Color::RGB(0.4f, 0.35f, 0.3f), 0.8f, 0.0f);

    sf::Plane* seabed = new sf::Plane("Seabed", 100.0, "Ground", "ground_color");
    AddStaticEntity(seabed, sf::Transform(sf::IQ(), sf::Vector3(0, 0, 10.0)));

    sf::BodyPhysicsSettings bodyPhy;
    bodyPhy.mode = sf::BodyPhysicsMode::FLOATING;
    bodyPhy.collisions = true;
    bodyPhy.buoyancy = true;

    sf::BodyPhysicsSettings armPhy = bodyPhy;

    const bool hasGraphics = sf::SimulationApp::getApp() && sf::SimulationApp::getApp()->hasGraphics();
    const std::string dataPath = sf::GetDataPath();
    auto makePolyhedron = [&](const std::string& name,
                              const sf::BodyPhysicsSettings& settings,
                              const std::string& mesh,
                              const std::string& material,
                              const std::string& look) {
        if (hasGraphics) {
            return new sf::Polyhedron(name, settings, mesh, sf::Scalar(1.0), sf::I4(),
                                      mesh, sf::Scalar(1.0), sf::I4(), material, look);
        }
        return new sf::Polyhedron(name, settings, mesh, sf::Scalar(1.0), sf::I4(), material, look);
    };

    sf::Polyhedron* bodyMain = makePolyhedron("body_main", bodyPhy, dataPath + "teleh4z_body.obj",
                                              "CarbonFiber", "body_color");
    sf::Polyhedron* buoyancyShell = makePolyhedron("buoyancy_shell", bodyPhy,
                                                   dataPath + "teleh4z_buoyancy_shell.obj",
                                                   "Plastic", "buoyancy_shell");

    baseLink_ = new sf::Compound("base_link", bodyPhy, bodyMain, sf::I4());
    baseLink_->AddExternalPart(buoyancyShell, sf::I4());

    sf::Polyhedron* armLeft = makePolyhedron("arm_left_link", armPhy, dataPath + "teleh4z_arm_left.obj",
                                             "CarbonFiber", "arm_color");
    sf::Polyhedron* armRight = makePolyhedron("arm_right_link", armPhy, dataPath + "teleh4z_arm_right.obj",
                                              "CarbonFiber", "arm_color");

    std::vector<sf::SolidEntity*> otherLinks{armLeft, armRight};
    robot_ = new sf::FeatherstoneRobot("teleh4z", false);
    robot_->DefineLinks(baseLink_, otherLinks, false);

    sf::Quaternion leftArmRot(sf::Vector3(1.0, 0.0, 0.0), M_PI_2);
    robot_->DefineFixedJoint(
        "arm_left_fixed_joint", "base_link", "arm_left_link",
        sf::Transform(leftArmRot, sf::Vector3(0.0219, 0.0445, 0.0705))
    );
    sf::Quaternion rightArmRot(sf::Vector3(-1.0, 0.0, 0.0), M_PI_2);
    robot_->DefineFixedJoint(
        "arm_right_fixed_joint", "base_link", "arm_right_link",
        sf::Transform(rightArmRot, sf::Vector3(0.0219, -0.0445, 0.0705))
    );
    robot_->BuildKinematicStructure();
    std::cout << "Teleh4z arms fixed at deployed angle." << std::endl;

    sf::BodyPhysicsSettings propPhy;
    propPhy.mode = sf::BodyPhysicsMode::SURFACE;
    propPhy.collisions = false;
    propPhy.buoyancy = false;

    const sf::Scalar propellerMeshScale = PROPELLER_DIAMETER / sf::Scalar(0.2);
    auto propellerMesh1 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_leftfront", propPhy, sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_red");
    auto propellerMesh2 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_leftback", propPhy, sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_blue");
    auto propellerMesh3 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_rightfront", propPhy, sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_blue");
    auto propellerMesh4 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_rightback", propPhy, sf::GetDataPath() + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_red");

    constexpr sf::Scalar kWaterRotorTau = 0.01875;
    auto rotorModel1 = std::make_shared<sf::FirstOrder>(kWaterRotorTau);
    auto rotorModel2 = std::make_shared<sf::FirstOrder>(kWaterRotorTau);
    auto rotorModel3 = std::make_shared<sf::FirstOrder>(kWaterRotorTau);
    auto rotorModel4 = std::make_shared<sf::FirstOrder>(kWaterRotorTau);
    auto thrustModel1 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 20.0);
    auto thrustModel2 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 20.0);
    auto thrustModel3 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 20.0);
    auto thrustModel4 = std::make_shared<sf::FDThrust>(PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 20.0);

    props_.resize(4, nullptr);
    constexpr bool kFaceDownForceDirection = false;
    props_[0] = new sf::HybridPropellerManager("HybridProp1", propellerMesh1, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir_, rotorModel1, thrustModel1, maxSetpointWater_, true, false, true,
        kFaceDownForceDirection);
    props_[1] = new sf::HybridPropellerManager("HybridProp2", propellerMesh2, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir_, rotorModel2, thrustModel2, maxSetpointWater_, false, false, true,
        kFaceDownForceDirection);
    props_[2] = new sf::HybridPropellerManager("HybridProp3", propellerMesh3, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir_, rotorModel3, thrustModel3, maxSetpointWater_, false, false, true,
        kFaceDownForceDirection);
    props_[3] = new sf::HybridPropellerManager("HybridProp4", propellerMesh4, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir_, rotorModel4, thrustModel4, maxSetpointWater_, true, false, true,
        kFaceDownForceDirection);

    sf::Quaternion propRotLeft(-M_PI_2, 0, 0);
    sf::Quaternion propRotRight(M_PI_2, 0, 0);
    robot_->AddLinkActuator(props_[0], "arm_left_link",
        sf::Transform(propRotLeft, sf::Vector3(0.078168, -0.01, -0.084774)));
    robot_->AddLinkActuator(props_[1], "arm_left_link",
        sf::Transform(propRotLeft, sf::Vector3(-0.113577, -0.01, -0.084774)));
    robot_->AddLinkActuator(props_[2], "arm_right_link",
        sf::Transform(propRotRight, sf::Vector3(0.078168, 0.01, -0.084774)));
    robot_->AddLinkActuator(props_[3], "arm_right_link",
        sf::Transform(propRotRight, sf::Vector3(-0.113577, 0.01, -0.084774)));

    for (auto* prop : props_) {
        if (prop) prop->setSetpoint(0.0);
    }

    imu_ = new sf::IMU("imu");
    robot_->AddLinkSensor(imu_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));

    // 机器人生成在空气中（zAir_ = -0.70，即水面上方）
    AddRobot(robot_, sf::Transform(sf::Quaternion(0.0, M_PI, 0.0), sf::Vector3(0.0, 0.0, zAir_)));

    SolveICProblem();

    std::cout << "Teleh4z Z-axis cross-domain REVERSE scenario built. "
              << "z_air=" << zAir_ << " z_water=" << zWater_
              << " maxSetpointAir=" << maxSetpointAir_
              << " maxSetpointWater=" << maxSetpointWater_;
    if (debugSinglePropEnabled_) {
        std::cout << " debugPropIndex=" << debugPropIndex_
                  << " debugPropSetpoint=" << debugPropSetpoint_;
    }
    std::cout << std::endl;
}

void Teleh4zZAxisCrossDomainReverseTestManager::updateMission(sf::Scalar dt)
{
    missionTimer_ += dt;
    switch (missionState_) {
        case ZAxisMissionState::AIR_HOVER:
            targetX_ = 0.0;
            targetY_ = 0.0;
            targetAlt_ = zAir_;
            if (missionTimer_ >= airHoverDuration_) {
                missionTimer_ = 0.0;
                missionState_ = ZAxisMissionState::DESCEND;
                targetAlt_ = zWater_;
                resetAllPID();
            }
            break;
        case ZAxisMissionState::DESCEND:
            targetX_ = 0.0;
            targetY_ = 0.0;
            targetAlt_ = zWater_;
            if (getRobotPose().getOrigin().z() >= zWater_ - sf::Scalar(0.10)) {
                // 捕获当前实际位置作为水中悬停目标，避免因下降漂移导致姿态突变
                const sf::Vector3 waterPos = getRobotPose().getOrigin();
                targetX_ = waterPos.x();
                targetY_ = waterPos.y();
                missionTimer_ = 0.0;
                missionState_ = ZAxisMissionState::WATER_HOLD;
                resetAllPID();
            }
            break;
        case ZAxisMissionState::WATER_HOLD:
            targetAlt_ = zWater_;
            break;
    }
}

void Teleh4zZAxisCrossDomainReverseTestManager::SimulationStepCompleted(sf::Scalar dt)
{
    if (!robot_) return;
    simulationTime_ += dt;

    if (autoTestEnabled_ && simulationTime_ >= autoTestDuration_) {
        std::cout << "[AUTOTEST] Completed at t=" << simulationTime_ << "s" << std::endl;
        StopSimulation();
        std::exit(0);
        return;
    }

    sf::SolidEntity* mainBody = static_cast<sf::SolidEntity*>(getEntity("base_link"));
    if (!mainBody) mainBody = baseLink_;
    if (!mainBody) return;

    sf::Transform pose = robot_->getTransform();
    sf::Vector3 pos = pose.getOrigin();
    sf::Vector3 euler = modelEulerToRobotEuler(quatToEuler(pose.getRotation()));
    sf::Vector3 linearVel = mainBody->getLinearVelocity();
    sf::Vector3 angularVel = mainBody->getAngularVelocity();

    if (sf::FeatherstoneEntity* dynamics = robot_->getDynamics()) {
        if (btMultiBody* multiBody = dynamics->getMultiBody()) {
            btVector3 baseVel = multiBody->getBaseVel();
            linearVel = sf::Vector3(baseVel.x(), baseVel.y(), baseVel.z());
            btVector3 omega = multiBody->getBaseOmega();
            angularVel = sf::Vector3(omega.x(), omega.y(), omega.z());
        }
    }
    lastLinearVelocity_ = linearVel;

    updateMission(dt);

    if (isKilled_) {
        applyMix(0, 0, 0, 0);
        return;
    }

    sf::Vector3 bodyZ = pose.getBasis().getColumn(2);
    sf::Scalar verticalAlignment = clampScalar(std::abs(bodyZ.z()), sf::Scalar(0.0), sf::Scalar(1.0));
    sf::Scalar tiltAngle = std::acos(verticalAlignment);
    if (simulationTime_ > sf::Scalar(0.5) && tiltAngle > sf::Scalar(80.0 * M_PI / 180.0)) {
        isKilled_ = true;
        applyMix(0, 0, 0, 0);
        std::cout << "[CTRL] Tilt protection. roll=" << euler.x()
                  << " pitch=" << euler.y()
                  << " tilt=" << tiltAngle * 180.0 / M_PI << " deg" << std::endl;
        return;
    }

    if (debugSinglePropEnabled_) {
        applyDebugSingleProp();
        if (stepCounter_ % 50 == 0) {
            logDebugSingleProp(pos, euler);
        }
        ++stepCounter_;
        return;
    }

    sf::Scalar propSubmergedRatio = 0.0;
    int propCount = 0;
    for (auto* prop : props_) {
        if (!prop) continue;
        propSubmergedRatio += prop->getCurrentInWater() ? sf::Scalar(1.0) : sf::Scalar(0.0);
        ++propCount;
    }
    if (propCount > 0) propSubmergedRatio /= sf::Scalar(propCount);
    const bool inWater = propSubmergedRatio >= sf::Scalar(1.0);

    if (firstModeUpdate_ || inWater != lastInWater_) {
        if (inWater) {
            std::cout << "[MODE] WATER propRatio=" << propSubmergedRatio << std::endl;
            setWaterPIDParams();
        } else {
            std::cout << "[MODE] AIR propRatio=" << propSubmergedRatio << std::endl;
            setAirPIDParams();
        }
        resetAllPID();
        lastInWater_ = inWater;
        firstModeUpdate_ = false;
    }

    sf::Scalar altErr = clampScalar(pos.z() - targetAlt_, sf::Scalar(-1.0), sf::Scalar(1.0));
    sf::Scalar altOut = pidAlt_.step(altErr, dt);
    const sf::Scalar altIntegLimit = inWater ? sf::Scalar(0.15) : sf::Scalar(0.45);
    pidAlt_.integ = clampScalar(pidAlt_.integ, -altIntegLimit, altIntegLimit);

    sf::Scalar throttle = -altOut;
    sf::Scalar dynamicThrottleMax = inWater
        ? waterThrottleLimit_
        : sf::Scalar(1.0) + sf::Scalar(5.0) * propSubmergedRatio;
    throttle = clampScalar(throttle, -dynamicThrottleMax, dynamicThrottleMax);
    lastThrottle_ = throttle;

    sf::Scalar xErr = targetX_ - pos.x();
    sf::Scalar yErr = targetY_ - pos.y();
    sf::Scalar desPitch = targetPitch_;
    sf::Scalar desRoll = targetRoll_;
    if (missionState_ == ZAxisMissionState::WATER_HOLD) {
        sf::Scalar xCmd = pidPosX_.step(xErr, dt);
        sf::Scalar yCmd = pidPosY_.step(yErr, dt);
        const sf::Scalar posIntegLimit = sf::Scalar(0.3);
        const sf::Scalar desTiltLimit = sf::Scalar(0.4);
        pidPosX_.integ = clampScalar(pidPosX_.integ, -posIntegLimit, posIntegLimit);
        pidPosY_.integ = clampScalar(pidPosY_.integ, -posIntegLimit, posIntegLimit);
        xCmd = clampScalar(xCmd, -desTiltLimit, desTiltLimit);
        yCmd = clampScalar(yCmd, -desTiltLimit, desTiltLimit);

        const sf::Scalar cosYaw = std::cos(euler.z());
        const sf::Scalar sinYaw = std::sin(euler.z());
        desPitch = xCmd * cosYaw - yCmd * sinYaw;
        desRoll = xCmd * sinYaw - yCmd * cosYaw;
        desPitch = clampScalar(desPitch, -desTiltLimit, desTiltLimit);
        desRoll = clampScalar(desRoll, -desTiltLimit, desTiltLimit);
    } else if (missionState_ == ZAxisMissionState::AIR_HOVER) {
        const sf::Scalar kAirPos = 0.05;
        const sf::Scalar kAirVel = 0.08;
        const sf::Scalar desTiltLimit = 0.05;
        sf::Scalar xCmd = kAirPos * xErr - kAirVel * linearVel.x();
        sf::Scalar yCmd = kAirPos * yErr - kAirVel * linearVel.y();
        xCmd = clampScalar(xCmd, -desTiltLimit, desTiltLimit);
        yCmd = clampScalar(yCmd, -desTiltLimit, desTiltLimit);

        const sf::Scalar cosYaw = std::cos(euler.z());
        const sf::Scalar sinYaw = std::sin(euler.z());
        desPitch = -(xCmd * cosYaw - yCmd * sinYaw);
        desRoll = -(xCmd * sinYaw - yCmd * cosYaw);
        desPitch = clampScalar(desPitch, -desTiltLimit, desTiltLimit);
        desRoll = clampScalar(desRoll, -desTiltLimit, desTiltLimit);

        pidPosX_.reset();
        pidPosY_.reset();
    } else {
        pidPosX_.reset();
        pidPosY_.reset();
    }

    sf::Scalar rollErr = desRoll - euler.x();
    sf::Scalar pitchErr = euler.y() - desPitch;
    sf::Scalar yawErr = wrapPi(targetYawRate_ - euler.z());

    sf::Scalar rollOut = pidRoll_.step(rollErr, dt);
    sf::Scalar pitchOut = pidPitch_.step(pitchErr, dt);
    sf::Scalar yawOut = pidYawRate_.step(yawErr, dt);

    rollOut = -rollOut;
    pitchOut = -pitchOut;
    yawOut = -yawOut;

    rollOut = clampScalar(rollOut, sf::Scalar(-0.35), sf::Scalar(0.35));
    pitchOut = clampScalar(pitchOut, sf::Scalar(-0.25), sf::Scalar(0.25));
    // yaw只在WATER_HOLD激活，入水后需要更大权限对抗位置控制器耦合出的寄生yaw力矩
    yawOut = clampScalar(yawOut, sf::Scalar(-0.35), sf::Scalar(0.35));
    if (missionState_ != ZAxisMissionState::WATER_HOLD) {
        yawOut = 0.0;
        pidYawRate_.reset();
    }

    applyMix(throttle, rollOut, pitchOut, yawOut);

    if (stepCounter_ % 100 == 0) {
        sf::Scalar totalThrust = 0.0;
        sf::Vector3 totalForce(0.0, 0.0, 0.0);
        for (auto* prop : props_) {
            if (!prop) continue;
            totalThrust += prop->getThrust();
            totalForce += prop->getWorldForceAxis() * prop->getThrust();
        }
        std::cout << "[Step " << stepCounter_ << "] state=" << getMissionStateName()
                  << " pos=(" << pos.x() << ", " << pos.y() << ", " << pos.z() << ")"
                  << " target=(" << targetX_ << ", " << targetY_ << ", " << targetAlt_ << ")"
                  << " rpy=(" << euler.x() << ", " << euler.y() << ", " << euler.z() << ")"
                  << " throttle=" << throttle
                  << " desRP=(" << desRoll << ", " << desPitch << ")"
                  << " ctrl=(" << rollOut << ", " << pitchOut << ", " << yawOut << ")"
                  << " propRatio=" << propSubmergedRatio
                  << " thrust=" << totalThrust
                  << " force=(" << totalForce.x() << ", " << totalForce.y() << ", " << totalForce.z() << ")"
                  << " props=";
        for (size_t i = 0; i < props_.size(); ++i) {
            const auto* prop = props_[i];
            if (!prop) continue;
            std::cout << "p" << i << "{sp=" << prop->getSetpoint()
                      << ",om=" << prop->getOmega()
                      << ",T=" << prop->getThrust() << "}";
        }
        std::cout << std::endl;
    }

    ++stepCounter_;
}

sf::Transform Teleh4zZAxisCrossDomainReverseTestManager::getRobotPose() const
{
    return robot_ ? robot_->getTransform() : sf::I4();
}

sf::Vector3 Teleh4zZAxisCrossDomainReverseTestManager::getRobotEuler() const
{
    return robot_ ? modelEulerToRobotEuler(quatToEuler(robot_->getTransform().getRotation())) : sf::Vector3(0, 0, 0);
}

sf::Vector3 Teleh4zZAxisCrossDomainReverseTestManager::getRobotLinearVelocity() const
{
    return lastLinearVelocity_;
}

const char* Teleh4zZAxisCrossDomainReverseTestManager::getMissionStateName() const
{
    switch (missionState_) {
        case ZAxisMissionState::AIR_HOVER: return "AIR_HOVER";
        case ZAxisMissionState::DESCEND: return "DESCEND";
        case ZAxisMissionState::WATER_HOLD: return "WATER_HOLD";
    }
    return "UNKNOWN";
}
