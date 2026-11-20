#include "Teleh4zStaticFreeSurfaceTestManager.h"

#include <actuators/ActuatorDynamics.h>
#include <core/NED.h>
#include <core/SimulationApp.h>
#include <entities/FeatherstoneEntity.h>
#include <entities/solids/Polyhedron.h>
#include <entities/statics/Plane.h>
#include <utils/SystemUtil.hpp>

#include <btBulletDynamicsCommon.h>
#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <sys/stat.h>

Teleh4zStaticFreeSurfaceTestManager::Teleh4zStaticFreeSurfaceTestManager(
    sf::Scalar stepsPerSecond, StaticSweepConfig config)
    : SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI,
                        sf::CollisionFilteringType::COLLISION_EXCLUSIVE),
      config_(std::move(config))
{
    if(config_.zStep <= sf::Scalar(0) || config_.zStop < config_.zStart)
        throw std::invalid_argument("Require z-step > 0 and z-stop >= z-start");
    if(config_.pitchDeg.empty() || config_.settleSteps == 0)
        throw std::invalid_argument("Pitch list and settle steps must be non-empty");
    zCount_ = static_cast<std::size_t>(
        std::floor((config_.zStop - config_.zStart) / config_.zStep
                   + sf::Scalar(0.5))) + 1;
}

Teleh4zStaticFreeSurfaceTestManager::~Teleh4zStaticFreeSurfaceTestManager()
{
    closeCsv();
}

std::size_t Teleh4zStaticFreeSurfaceTestManager::getTotalSamples() const
{
    return zCount_ * config_.pitchDeg.size();
}

sf::Scalar Teleh4zStaticFreeSurfaceTestManager::getCurrentZEnu() const
{
    return std::min(config_.zStop,
                    config_.zStart + sf::Scalar(zIndex_) * config_.zStep);
}

sf::Scalar Teleh4zStaticFreeSurfaceTestManager::getCurrentPitchDeg() const
{
    return config_.pitchDeg[std::min(pitchIndex_, config_.pitchDeg.size() - 1)];
}

sf::Transform Teleh4zStaticFreeSurfaceTestManager::desiredPose() const
{
    const sf::Scalar radians = sf::Scalar(M_PI / 180.0);
    const sf::Scalar roll = config_.rollDeg * radians;
    const sf::Scalar pitch = getCurrentPitchDeg() * radians;
    const sf::Scalar yaw = config_.yawDeg * radians;

    // Stonefish uses NED (positive Z down). The pi-pitch base rotation is the
    // established Teleh4z model-to-vehicle alignment used by the cross-domain test.
    const sf::Quaternion orientation(roll, sf::Scalar(M_PI) - pitch, yaw);
    return sf::Transform(orientation,
                         sf::Vector3(0, 0, -getCurrentZEnu()));
}

void Teleh4zStaticFreeSurfaceTestManager::forceCurrentPose()
{
    if(!robot_ || !baseLink_)
        return;
    for(auto* prop : props_)
        if(prop) prop->setSetpoint(sf::Scalar(0));

    sf::FeatherstoneEntity* dynamics = robot_->getDynamics();
    if(!dynamics)
        return;
    btMultiBody* multiBody = dynamics->getMultiBody();
    if(!multiBody)
        return;

    const sf::Transform baseTransform =
        desiredPose() * baseLink_->getCG2CTransform().inverse();
    multiBody->setBaseWorldTransform(baseTransform);
    multiBody->setBaseVel(sf::Vector3(0,0,0));
    multiBody->setBaseOmega(sf::Vector3(0,0,0));
    if(multiBody->getBaseCollider())
    {
        multiBody->getBaseCollider()->setWorldTransform(baseTransform);
        multiBody->getBaseCollider()->setInterpolationWorldTransform(baseTransform);
    }
}

void Teleh4zStaticFreeSurfaceTestManager::openCsv()
{
    if(config_.outputPath.empty())
    {
        const std::filesystem::path testsDirectory =
            std::filesystem::path(sf::GetDataPath()).parent_path().parent_path();
        const std::string directory =
            (testsDirectory / "Teleh4zStaticFreeSurfaceTest" / "csv").string();
        mkdir(directory.c_str(), 0775);
        const std::time_t now = std::time(nullptr);
        char stamp[32];
        std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S",
                      std::localtime(&now));
        config_.outputPath =
            directory + "/teleh4z_static_sweep_" + stamp + ".csv";
    }

    csv_.open(config_.outputPath, std::ios::out | std::ios::trunc);
    if(!csv_)
        throw std::runtime_error("Cannot open CSV: " + config_.outputPath);
    csv_ << "source,roll_deg,pitch_deg,yaw_deg,z_m,"
         << "submersion_ratio_body,"
         << "submersion_ratio_propeller_0,submersion_ratio_propeller_1,"
         << "submersion_ratio_propeller_2,submersion_ratio_propeller_3,"
         << "buoyancy_z_N,drag_z_N,gravity_z_N,net_force_z_N,"
         << "center_of_buoyancy_z\n";
    std::cout << "[STATIC_SWEEP] CSV: " << config_.outputPath << std::endl;
}

void Teleh4zStaticFreeSurfaceTestManager::closeCsv()
{
    if(csv_.is_open())
    {
        csv_.flush();
        csv_.close();
    }
}

void Teleh4zStaticFreeSurfaceTestManager::writeCurrentRow()
{
    const sf::Transform actualPose = baseLink_->getOTransform();
    const sf::Transform targetPose = desiredPose();
    const sf::Scalar positionError =
        actualPose.getOrigin().distance(targetPose.getOrigin());
    const sf::Scalar attitudeError =
        actualPose.getRotation().angleShortestPath(targetPose.getRotation());
    if(positionError > sf::Scalar(1e-4)
       || attitudeError > sf::Scalar(1e-3))
        throw std::runtime_error("Quasi-static pose constraint tolerance exceeded");
    for(const auto* prop : props_)
        if(prop && (std::abs(prop->getSetpoint()) > sf::Scalar(1e-9)
                    || std::abs(prop->getThrust()) > sf::Scalar(1e-6)))
            throw std::runtime_error("Propeller was not neutral during static sweep");

    sf::Scalar totalVolume = 0;
    sf::Scalar submergedVolume = 0;
    sf::Scalar totalMass = 0;
    sf::Vector3 buoyancy(0,0,0), formDrag(0,0,0), skinDrag(0,0,0);
    sf::Vector3 weightedCB(0,0,0);

    for(auto* body : buoyantBodies_)
    {
        if(!body) continue;
        sf::Vector3 Fb, Tb, Fd, Td, Ff, Tf;
        body->getHydrodynamicForces(Fb, Tb, Fd, Td, Ff, Tf);
        buoyancy += Fb;
        formDrag += Fd;
        skinDrag += Ff;
        totalVolume += body->getVolume();
        totalMass += body->getMass();
        const sf::Scalar volume = body->getSubmergedVolume();
        submergedVolume += volume;
        sf::Vector3 cb;
        if(volume > sf::Scalar(1e-9)
           && body->getInstantaneousCenterOfBuoyancy(cb))
            weightedCB += cb * volume;
    }

    const sf::Scalar ratio = totalVolume > sf::Scalar(1e-12)
        ? std::max(sf::Scalar(0), std::min(sf::Scalar(1),
                                          submergedVolume / totalVolume))
        : sf::Scalar(0);
    const sf::Scalar buoyancyZ = -buoyancy.z();
    const sf::Scalar dragZ = -(formDrag.z() + skinDrag.z());
    const sf::Scalar gravityZ = -totalMass * getGravity().z();
    const sf::Scalar netZ = buoyancyZ + dragZ + gravityZ;
    const sf::Scalar nan = std::numeric_limits<sf::Scalar>::quiet_NaN();
    const sf::Scalar cbZ = submergedVolume > sf::Scalar(1e-9)
        ? -weightedCB.z() / submergedVolume : nan;

    csv_ << std::fixed << std::setprecision(9)
         << "stonefish,"
         << config_.rollDeg << "," << getCurrentPitchDeg() << ","
         << config_.yawDeg << "," << getCurrentZEnu() << ","
         << ratio;
    for(std::size_t i = 0; i < 4; ++i)
        csv_ << "," << (i < props_.size() && props_[i]
                         ? props_[i]->getSubmergedRatioRaw() : sf::Scalar(0));
    csv_ << "," << buoyancyZ << "," << dragZ << "," << gravityZ << ","
         << netZ << "," << cbZ << "\n";
    csv_.flush();

    ++completedSamples_;
    std::cout << "[STATIC_SWEEP] " << completedSamples_ << "/"
              << getTotalSamples() << " pitch=" << getCurrentPitchDeg()
              << " z_ENU=" << getCurrentZEnu()
              << " ratio=" << ratio << std::endl;
}

void Teleh4zStaticFreeSurfaceTestManager::advancePoint()
{
    ++zIndex_;
    if(zIndex_ >= zCount_)
    {
        zIndex_ = 0;
        ++pitchIndex_;
    }
    settledSteps_ = 0;
    if(pitchIndex_ >= config_.pitchDeg.size())
    {
        finished_ = true;
        closeCsv();
        std::cout << "[STATIC_SWEEP] Completed " << completedSamples_
                  << " samples." << std::endl;
        StopSimulation();
        return;
    }
    forceCurrentPose();
}

void Teleh4zStaticFreeSurfaceTestManager::SimulationStepCompleted(
    [[maybe_unused]] sf::Scalar dt)
{
    if(finished_ || !robot_)
        return;

    // Restore the commanded quasi-static pose after every physics step.
    forceCurrentPose();
    ++settledSteps_;
    if(settledSteps_ >= config_.settleSteps)
    {
        writeCurrentRow();
        advancePoint();
    }
}

void Teleh4zStaticFreeSurfaceTestManager::BuildScenario()
{
    setFluidDynamicsPrescaler(1);
    EnableOcean(sf::Scalar(0));
    getOcean()->setWaterType(0.2);
    getAtmosphere()->SetSunPosition(0.0, 60.0);
    getNED()->Init(41.77737, 3.03376, 0.0);

    CreateMaterial("CarbonFiber", 950.0, 0.3);
    CreateMaterial("Plastic", 950.0, 0.5);
    CreateMaterial("Fiberglass", 1500.0, 0.4);
    CreateMaterial("Ground", 1000.0, 1.0);
    CreateLook("body_color", sf::Color::RGB(0.15f,0.15f,0.15f), 0.4f,0.3f);
    CreateLook("buoyancy_shell", sf::Color::RGB(0.9f,0.9f,0.2f), 0.5f,0.0f);
    CreateLook("arm_color", sf::Color::RGB(0.2f,0.2f,0.2f), 0.3f,0.5f);
    CreateLook("propeller_red", sf::Color::RGB(0.6f,0.1f,0.1f), 0.3f,0.3f);
    CreateLook("propeller_blue", sf::Color::RGB(0.1f,0.2f,0.6f), 0.3f,0.3f);
    CreateLook("ground_color", sf::Color::RGB(0.4f,0.35f,0.3f), 0.8f,0.0f);

    AddStaticEntity(new sf::Plane("Seabed", 100.0, "Ground", "ground_color"),
                    sf::Transform(sf::IQ(), sf::Vector3(0,0,10)));

    sf::BodyPhysicsSettings bodyPhy;
    bodyPhy.mode = sf::BodyPhysicsMode::FLOATING;
    bodyPhy.collisions = false;
    bodyPhy.buoyancy = true;
    const bool graphics =
        sf::SimulationApp::getApp() && sf::SimulationApp::getApp()->hasGraphics();
    const std::string dataPath = sf::GetDataPath();
    auto poly = [&](const std::string& name, const std::string& mesh,
                    const std::string& material, const std::string& look) {
        if(graphics)
            return new sf::Polyhedron(name, bodyPhy, mesh, sf::Scalar(1), sf::I4(),
                                      mesh, sf::Scalar(1), sf::I4(), material, look);
        return new sf::Polyhedron(name, bodyPhy, mesh, sf::Scalar(1), sf::I4(),
                                  material, look);
    };

    auto* bodyMain = poly("body_main", dataPath + "teleh4z_body.obj",
                          "CarbonFiber", "body_color");
    auto* shell = poly("buoyancy_shell",
                       dataPath + "teleh4z_buoyancy_shell.obj",
                       "Plastic", "buoyancy_shell");
    baseLink_ = new sf::Compound("base_link", bodyPhy, bodyMain, sf::I4());
    baseLink_->AddExternalPart(shell, sf::I4());
    armLeft_ = poly("arm_left_link", dataPath + "teleh4z_arm_left.obj",
                    "CarbonFiber", "arm_color");
    armRight_ = poly("arm_right_link", dataPath + "teleh4z_arm_right.obj",
                     "CarbonFiber", "arm_color");
    buoyantBodies_ = {baseLink_, armLeft_, armRight_};

    robot_ = new sf::FeatherstoneRobot("teleh4z_static_sweep", false);
    robot_->DefineLinks(baseLink_, {armLeft_, armRight_}, false);
    robot_->DefineFixedJoint(
        "arm_left_deployed", "base_link", "arm_left_link",
        sf::Transform(sf::Quaternion(sf::Vector3(1,0,0), M_PI_2),
                      sf::Vector3(0.0219,0.0445,0.0705)));
    robot_->DefineFixedJoint(
        "arm_right_deployed", "base_link", "arm_right_link",
        sf::Transform(sf::Quaternion(sf::Vector3(-1,0,0), M_PI_2),
                      sf::Vector3(0.0219,-0.0445,0.0705)));
    robot_->BuildKinematicStructure();

    sf::BodyPhysicsSettings propPhy;
    propPhy.mode = sf::BodyPhysicsMode::SURFACE;
    propPhy.collisions = false;
    propPhy.buoyancy = false;
    const sf::Scalar scale = PROPELLER_DIAMETER / sf::Scalar(0.2);
    auto makeProp = [&](const std::string& name, const std::string& look) {
        return std::make_shared<sf::Polyhedron>(
            name, propPhy, dataPath + "propeller_air.obj", scale, sf::I4(),
            "Fiberglass", look);
    };
    auto mesh0 = makeProp("propeller_mesh_leftfront", "propeller_red");
    auto mesh1 = makeProp("propeller_mesh_leftback", "propeller_blue");
    auto mesh2 = makeProp("propeller_mesh_rightfront", "propeller_blue");
    auto mesh3 = makeProp("propeller_mesh_rightback", "propeller_red");
    const sf::Scalar maxAir = 150000.0;
    const sf::Scalar maxWater = 700.0;
    for(std::size_t i = 0; i < 4; ++i)
    {
        auto rotor = std::make_shared<sf::FirstOrder>(0.01875);
        auto thrust = std::make_shared<sf::FDThrust>(
            PROPELLER_DIAMETER, 0.1, 0.1, 0.05, true, 20.0);
        const bool rightHand = i == 0 || i == 3;
        auto mesh = i == 0 ? mesh0 : i == 1 ? mesh1 : i == 2 ? mesh2 : mesh3;
        props_.push_back(new sf::HybridPropellerManager(
            "HybridProp" + std::to_string(i + 1), mesh, PROPELLER_DIAMETER,
            0.1, 0.01, maxAir, rotor, thrust, maxWater,
            rightHand, false, true, false));
    }

    const sf::Quaternion propRotLeft(-M_PI_2,0,0);
    const sf::Quaternion propRotRight(M_PI_2,0,0);
    robot_->AddLinkActuator(props_[0], "arm_left_link",
        sf::Transform(propRotLeft, sf::Vector3(0.078168,-0.01,-0.084774)));
    robot_->AddLinkActuator(props_[1], "arm_left_link",
        sf::Transform(propRotLeft, sf::Vector3(-0.113577,-0.01,-0.084774)));
    robot_->AddLinkActuator(props_[2], "arm_right_link",
        sf::Transform(propRotRight, sf::Vector3(0.078168,0.01,-0.084774)));
    robot_->AddLinkActuator(props_[3], "arm_right_link",
        sf::Transform(propRotRight, sf::Vector3(-0.113577,0.01,-0.084774)));

    openCsv();
    AddRobot(robot_, desiredPose());
    SolveICProblem();
    forceCurrentPose();
    std::cout << "[STATIC_SWEEP] Arms fixed deployed; motors disabled."
              << std::endl;
}
