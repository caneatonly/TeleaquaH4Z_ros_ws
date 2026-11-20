#include "Teleh4zZAxisOpenLoopThrustTestManager.h"
#include "../common/Teleh4zAirPropellerCalibration.h"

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

Teleh4zZAxisOpenLoopThrustTestManager::Teleh4zZAxisOpenLoopThrustTestManager(
    sf::Scalar stepsPerSecond, OpenLoopThrustConfig config)
    : SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI,
                        sf::CollisionFilteringType::COLLISION_EXCLUSIVE),
      config_(std::move(config))
{
    if(config_.duration <= sf::Scalar(0))
        throw std::invalid_argument("--duration must be positive");
    if(config_.targetThrustSum < sf::Scalar(0))
        throw std::invalid_argument("--t-sum must be non-negative");
    if(config_.zStop <= config_.z0)
        throw std::invalid_argument("--z-stop must be greater than --z0");
    if(config_.waveHeight < sf::Scalar(0))
        throw std::invalid_argument("--wave-height must be non-negative");

    lastCsvZ_ = config_.z0;
    collectiveSetpoint_ = config_.thrustMode == OpenLoopThrustMode::FIXED_SETPOINT
        ? config_.fixedSetpoint : sf::Scalar(0);
}

Teleh4zZAxisOpenLoopThrustTestManager::~Teleh4zZAxisOpenLoopThrustTestManager()
{
    closeCsv();
}

sf::Scalar Teleh4zZAxisOpenLoopThrustTestManager::clampScalar(
    sf::Scalar value, sf::Scalar lo, sf::Scalar hi)
{
    return std::max(lo, std::min(hi, value));
}

sf::Vector3 Teleh4zZAxisOpenLoopThrustTestManager::quatToEuler(
    const sf::Quaternion& q)
{
    const sf::Scalar sinr_cosp = sf::Scalar(2) * (q.getW() * q.getX() + q.getY() * q.getZ());
    const sf::Scalar cosr_cosp = sf::Scalar(1) - sf::Scalar(2) * (q.getX() * q.getX() + q.getY() * q.getY());
    const sf::Scalar roll = std::atan2(sinr_cosp, cosr_cosp);

    const sf::Scalar sinp = sf::Scalar(2) * (q.getW() * q.getY() - q.getZ() * q.getX());
    sf::Scalar pitch;
    if(std::abs(sinp) >= sf::Scalar(1))
        pitch = std::copysign(sf::Scalar(M_PI_2), sinp);
    else
        pitch = std::asin(sinp);

    const sf::Scalar siny_cosp = sf::Scalar(2) * (q.getW() * q.getZ() + q.getX() * q.getY());
    const sf::Scalar cosy_cosp = sf::Scalar(1) - sf::Scalar(2) * (q.getY() * q.getY() + q.getZ() * q.getZ());
    const sf::Scalar yaw = std::atan2(siny_cosp, cosy_cosp);
    return sf::Vector3(roll, pitch, yaw);
}

sf::Vector3 Teleh4zZAxisOpenLoopThrustTestManager::modelEulerToRobotEuler(
    const sf::Vector3& modelEuler) const
{
    sf::Scalar roll = modelEuler.x();
    sf::Scalar pitch = modelEuler.y();
    sf::Scalar yaw = modelEuler.z();
    pitch = pitch - sf::Scalar(M_PI);
    while(pitch > sf::Scalar(M_PI)) pitch -= sf::Scalar(2 * M_PI);
    while(pitch < -sf::Scalar(M_PI)) pitch += sf::Scalar(2 * M_PI);
    return sf::Vector3(roll, pitch, yaw);
}

sf::Transform Teleh4zZAxisOpenLoopThrustTestManager::lockedPoseForWorldZ(
    sf::Scalar worldZ) const
{
    return sf::Transform(sf::Quaternion(0.0, M_PI, 0.0),
                         sf::Vector3(0.0, 0.0, worldZ));
}

const char* Teleh4zZAxisOpenLoopThrustTestManager::getModeName() const
{
    return config_.thrustMode == OpenLoopThrustMode::ACTUAL_TSUM
        ? "actual_tsum" : "fixed_setpoint";
}

void Teleh4zZAxisOpenLoopThrustTestManager::openCsv()
{
    if(!config_.outputPath.empty())
        csvPath_ = config_.outputPath;
    else
    {
        const std::filesystem::path testsDirectory =
            std::filesystem::path(sf::GetDataPath()).parent_path().parent_path();
        const std::string directory =
            (testsDirectory / "Teleh4zZAxisOpenLoopThrustTest" / "csv").string();
        mkdir(directory.c_str(), 0775);

        const std::time_t now = std::time(nullptr);
        const std::time_t beijingNow = now + 8 * 60 * 60;
        std::tm tmNow;
        gmtime_r(&beijingNow, &tmNow);
        char stamp[32];
        std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tmNow);
        csvPath_ = directory + "/teleh4z_z_axis_open_loop_thrust_" + stamp + ".csv";
    }

    csv_.open(csvPath_, std::ios::out | std::ios::trunc);
    if(!csv_)
        throw std::runtime_error("Cannot open CSV: " + csvPath_);

    csv_ << "time_s,source,trial_id,condition,z_m,vz_mps,az_mps2,"
         << "roll_rad,pitch_rad,yaw_rad,"
         << "submersion_ratio_body,"
         << "submersion_ratio_propeller_0,submersion_ratio_propeller_1,"
         << "submersion_ratio_propeller_2,submersion_ratio_propeller_3,"
         << "T1,T2,T3,T4,T_sum,thrust_z_N,"
         << "buoyancy_z_N,drag_z_N,gravity_z_N,"
         << "passive_net_force_z_N,net_force_z_N,"
         << "domain_state,event_label,control_source,notes\n";
    std::cout << "[OPEN_LOOP_Z] CSV: " << csvPath_ << std::endl;
}

void Teleh4zZAxisOpenLoopThrustTestManager::closeCsv()
{
    if(csv_.is_open())
    {
        csv_.flush();
        csv_.close();
    }
}

void Teleh4zZAxisOpenLoopThrustTestManager::constrainToZAxis(
    sf::Transform& pose, sf::Vector3& linearVel)
{
    if(!robot_ || !baseLink_)
        return;

    const sf::Scalar worldZ = pose.getOrigin().z();
    pose = lockedPoseForWorldZ(worldZ);
    linearVel.setX(sf::Scalar(0));
    linearVel.setY(sf::Scalar(0));

    if(sf::FeatherstoneEntity* dynamics = robot_->getDynamics())
    {
        if(btMultiBody* multiBody = dynamics->getMultiBody())
        {
            const sf::Transform baseTransform =
                pose * baseLink_->getCG2CTransform().inverse();
            multiBody->setBaseWorldTransform(baseTransform);
            btVector3 baseVel = multiBody->getBaseVel();
            baseVel.setX(0.0);
            baseVel.setY(0.0);
            baseVel.setZ(linearVel.z());
            multiBody->setBaseVel(baseVel);
            multiBody->setBaseOmega(btVector3(0.0, 0.0, 0.0));
            if(multiBody->getBaseCollider())
            {
                multiBody->getBaseCollider()->setWorldTransform(baseTransform);
                multiBody->getBaseCollider()->setInterpolationWorldTransform(baseTransform);
            }
        }
    }
}

void Teleh4zZAxisOpenLoopThrustTestManager::updateOpenLoopCommand()
{
    if(config_.thrustMode == OpenLoopThrustMode::ACTUAL_TSUM)
    {
        collectiveSetpoint_ = sf::Scalar(0);
    }
    else
    {
        collectiveSetpoint_ = clampScalar(config_.fixedSetpoint, sf::Scalar(-1), sf::Scalar(1));
    }

    for(auto* prop : props_)
        if(prop)
            prop->setSetpoint(collectiveSetpoint_);
}

void Teleh4zZAxisOpenLoopThrustTestManager::logCsvRow(
    sf::Scalar dt,
    const sf::Vector3& pos,
    const sf::Vector3& euler,
    const sf::Vector3& linearVel,
    const sf::Vector3& angularVel)
{
    if(!csv_.is_open())
        return;

    sf::Scalar totalVolume = 0;
    sf::Scalar submergedVolume = 0;
    sf::Scalar totalMass = 0;
    sf::Vector3 buoyancy(0,0,0), formDrag(0,0,0), skinDrag(0,0,0);
    for(auto* body : buoyantBodies_)
    {
        if(!body) continue;
        sf::Vector3 Fb, Tb, Fd, Td, Ff, Tf;
        body->getHydrodynamicForces(Fb, Tb, Fd, Td, Ff, Tf);
        buoyancy += Fb;
        formDrag += Fd;
        skinDrag += Ff;
        totalVolume += body->getVolume();
        submergedVolume += body->getSubmergedVolume();
        totalMass += body->getMass();
    }

    const sf::Scalar bodyRatio = totalVolume > sf::Scalar(1e-12)
        ? clampScalar(submergedVolume / totalVolume, sf::Scalar(0), sf::Scalar(1))
        : sf::Scalar(0);

    sf::Scalar propT[4] = {0, 0, 0, 0};
    sf::Scalar propRatio[4] = {0, 0, 0, 0};
    sf::Scalar thrustSumAbs = 0;
    sf::Scalar thrustZ = 0;
    for(std::size_t i = 0; i < props_.size() && i < 4; ++i)
    {
        const auto* prop = props_[i];
        if(!prop) continue;
        propT[i] = config_.thrustMode == OpenLoopThrustMode::ACTUAL_TSUM
            ? config_.targetThrustSum / sf::Scalar(4)
            : prop->getThrust();
        propRatio[i] = prop->getSubmergedRatioRaw();
        thrustSumAbs += std::abs(propT[i]);
        thrustZ += config_.thrustMode == OpenLoopThrustMode::ACTUAL_TSUM
            ? config_.targetThrustSum / sf::Scalar(4)
            : -(prop->getWorldForceAxis().z() * propT[i]);
    }
    lastThrustZ_ = thrustZ;
    lastThrustSumAbs_ = thrustSumAbs;

    const sf::Scalar csvZ = -pos.z();
    const sf::Scalar vz = -linearVel.z();
    sf::Scalar az = 0;
    if(!firstLogSample_ && dt > sf::Scalar(0))
        az = (vz - (-lastLinearVelocity_.z())) / dt;
    firstLogSample_ = false;
    lastAz_ = az;
    lastCsvZ_ = csvZ;

    const sf::Scalar buoyancyZ = -buoyancy.z();
    const sf::Scalar dragZ = -(formDrag.z() + skinDrag.z());
    const sf::Scalar gravityZ = -totalMass * getGravity().z();
    const sf::Scalar passiveNetZ = buoyancyZ + dragZ + gravityZ;
    const sf::Scalar netZ = passiveNetZ + thrustZ;

    const char* domainState = "transition";
    if(bodyRatio >= sf::Scalar(0.999))
        domainState = "water";
    else if(bodyRatio <= sf::Scalar(0.001))
        domainState = "air";

    const char* eventLabel = "none";
    if(stepCounter_ == 0)
        eventLabel = "start";
    else if(bodyRatio > sf::Scalar(0.001) && bodyRatio < sf::Scalar(0.999))
        eventLabel = "contact_surface";
    else if(bodyRatio <= sf::Scalar(0.001))
        eventLabel = "fully_emerged";
    else if(bodyRatio >= sf::Scalar(0.999))
        eventLabel = "fully_submerged";

    csv_ << std::fixed << std::setprecision(9)
         << simulationTime_ << ",stonefish,0,open_loop_constant_thrust,"
         << csvZ << "," << vz << "," << az << ","
         << euler.x() << "," << euler.y() << "," << euler.z() << ","
         << bodyRatio << ","
         << propRatio[0] << "," << propRatio[1] << ","
         << propRatio[2] << "," << propRatio[3] << ","
         << propT[0] << "," << propT[1] << "," << propT[2] << ","
         << propT[3] << "," << thrustSumAbs << "," << thrustZ << ","
         << buoyancyZ << "," << dragZ << "," << gravityZ << ","
         << passiveNetZ << "," << netZ << ","
         << domainState << "," << eventLabel
         << ",open_loop_constant_thrust,"
         << "mode=" << getModeName()
         << "; target_T_sum_N=" << config_.targetThrustSum
         << "; collective_setpoint=" << collectiveSetpoint_
         << "; angular_vel=(" << angularVel.x() << "/" << angularVel.y()
         << "/" << angularVel.z() << ")"
         << "\n";

    lastLinearVelocity_ = linearVel;
    lastAngularVelocity_ = angularVel;
}

void Teleh4zZAxisOpenLoopThrustTestManager::stopExperiment(const char* reason)
{
    if(finished_)
        return;
    finished_ = true;
    for(auto* prop : props_)
        if(prop)
            prop->setSetpoint(sf::Scalar(0));
    closeCsv();
    std::cout << "[OPEN_LOOP_Z] Completed: " << reason
              << " t=" << simulationTime_
              << " z_m=" << lastCsvZ_
              << " Tz=" << lastThrustZ_ << std::endl;
    StopSimulation();
}

void Teleh4zZAxisOpenLoopThrustTestManager::SimulationStepCompleted(sf::Scalar dt)
{
    if(finished_ || !robot_ || !baseLink_)
        return;

    simulationTime_ += dt;

    sf::Transform pose = robot_->getTransform();
    sf::Vector3 pos = pose.getOrigin();
    sf::Vector3 linearVel = baseLink_->getLinearVelocity();
    sf::Vector3 angularVel = baseLink_->getAngularVelocity();

    if(sf::FeatherstoneEntity* dynamics = robot_->getDynamics())
    {
        if(btMultiBody* multiBody = dynamics->getMultiBody())
        {
            const btVector3 baseVel = multiBody->getBaseVel();
            const btVector3 omega = multiBody->getBaseOmega();
            linearVel = sf::Vector3(baseVel.x(), baseVel.y(), baseVel.z());
            angularVel = sf::Vector3(omega.x(), omega.y(), omega.z());
        }
    }

    if(config_.thrustMode == OpenLoopThrustMode::ACTUAL_TSUM)
    {
        sf::Scalar totalMass = 0;
        for(const auto* body : buoyantBodies_)
            if(body)
                totalMass += body->getMass();
        if(totalMass > sf::Scalar(1e-9))
            linearVel.setZ(linearVel.z() - config_.targetThrustSum / totalMass * dt);
    }

    constrainToZAxis(pose, linearVel);
    pose = robot_->getTransform();
    pos = pose.getOrigin();
    sf::Vector3 euler(0, 0, 0);

    logCsvRow(dt, pos, euler, linearVel, angularVel);
    updateOpenLoopCommand();

    if(stepCounter_ % 100 == 0)
    {
        std::cout << "[OPEN_LOOP_Z] step=" << stepCounter_
                  << " t=" << simulationTime_
                  << " z_m=" << lastCsvZ_
                  << " vz=" << -linearVel.z()
                  << " Tz=" << lastThrustZ_
                  << " sp=" << collectiveSetpoint_
                  << std::endl;
    }

    ++stepCounter_;

    if(lastCsvZ_ >= config_.zStop)
        stopExperiment("z_stop reached");
    else if(simulationTime_ >= config_.duration)
        stopExperiment("duration reached");
}

void Teleh4zZAxisOpenLoopThrustTestManager::BuildScenario()
{
    simulationTime_ = 0.0;
    stepCounter_ = 0;
    finished_ = false;
    firstLogSample_ = true;
    lastLinearVelocity_ = sf::Vector3(0.0, 0.0, 0.0);
    lastAngularVelocity_ = sf::Vector3(0.0, 0.0, 0.0);
    lastCsvZ_ = config_.z0;
    lastThrustSumAbs_ = 0.0;
    lastThrustZ_ = 0.0;
    lastAz_ = 0.0;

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
    EnableOcean(config_.waveHeight);
    getOcean()->setWaterType(0.2);
    getAtmosphere()->SetSunPosition(0.0, 60.0);
    getNED()->Init(41.77737, 3.03376, 0.0);

    CreateMaterial("CarbonFiber", 950.0, 0.3);
    CreateMaterial("Plastic", 950.0, 0.5);
    CreateMaterial("Aluminium", 2700.0, 0.7);
    CreateMaterial("Fiberglass", 1500.0, 0.4);
    CreateMaterial("Ground", 1000.0, 1.0);

    SetMaterialsInteraction("CarbonFiber", "CarbonFiber", 0.5, 0.3);
    SetMaterialsInteraction("Plastic", "Plastic", 0.6, 0.4);
    SetMaterialsInteraction("Fiberglass", "Fiberglass", 0.5, 0.3);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);
    SetMaterialsInteraction("CarbonFiber", "Ground", 0.5, 0.3);

    CreateLook("body_color", sf::Color::RGB(0.15f,0.15f,0.15f), 0.4f,0.3f);
    CreateLook("buoyancy_shell", sf::Color::RGB(0.9f,0.9f,0.2f), 0.5f,0.0f);
    CreateLook("arm_color", sf::Color::RGB(0.2f,0.2f,0.2f), 0.3f,0.5f);
    CreateLook("propeller_red", sf::Color::RGB(0.6f,0.1f,0.1f), 0.3f,0.3f);
    CreateLook("propeller_blue", sf::Color::RGB(0.1f,0.2f,0.6f), 0.3f,0.3f);
    CreateLook("ground_color", sf::Color::RGB(0.4f,0.35f,0.3f), 0.8f,0.0f);

    AddStaticEntity(new sf::Plane("Seabed", 100.0, "Ground", "ground_color"),
                    sf::Transform(sf::IQ(), sf::Vector3(0,0,10.0)));

    sf::BodyPhysicsSettings bodyPhy;
    bodyPhy.mode = sf::BodyPhysicsMode::FLOATING;
    bodyPhy.collisions = true;
    bodyPhy.buoyancy = true;
    sf::BodyPhysicsSettings armPhy = bodyPhy;

    const bool graphics =
        sf::SimulationApp::getApp() && sf::SimulationApp::getApp()->hasGraphics();
    const std::string dataPath = sf::GetDataPath();
    auto makePolyhedron = [&](const std::string& name,
                              const sf::BodyPhysicsSettings& settings,
                              const std::string& mesh,
                              const std::string& material,
                              const std::string& look) {
        if(graphics)
            return new sf::Polyhedron(name, settings, mesh, sf::Scalar(1), sf::I4(),
                                      mesh, sf::Scalar(1), sf::I4(), material, look);
        return new sf::Polyhedron(name, settings, mesh, sf::Scalar(1), sf::I4(),
                                  material, look);
    };

    sf::Polyhedron* bodyMain = makePolyhedron("body_main", bodyPhy,
        dataPath + "teleh4z_body.obj", "CarbonFiber", "body_color");
    sf::Polyhedron* buoyancyShell = makePolyhedron("buoyancy_shell", bodyPhy,
        dataPath + "teleh4z_buoyancy_shell.obj", "Plastic", "buoyancy_shell");

    baseLink_ = new sf::Compound("base_link", bodyPhy, bodyMain, sf::I4());
    baseLink_->AddExternalPart(buoyancyShell, sf::I4());
    buoyantBodies_.push_back(baseLink_);

    armLeft_ = makePolyhedron("arm_left_link", armPhy,
        dataPath + "teleh4z_arm_left.obj", "CarbonFiber", "arm_color");
    armRight_ = makePolyhedron("arm_right_link", armPhy,
        dataPath + "teleh4z_arm_right.obj", "CarbonFiber", "arm_color");
    buoyantBodies_.push_back(armLeft_);
    buoyantBodies_.push_back(armRight_);

    std::vector<sf::SolidEntity*> otherLinks{armLeft_, armRight_};
    robot_ = new sf::FeatherstoneRobot("teleh4z", false);
    robot_->DefineLinks(baseLink_, otherLinks, false);

    sf::Quaternion leftArmRot(sf::Vector3(1.0, 0.0, 0.0), M_PI_2);
    robot_->DefineFixedJoint("arm_left_fixed_joint", "base_link", "arm_left_link",
        sf::Transform(leftArmRot, sf::Vector3(0.0219, 0.0445, 0.0705)));
    sf::Quaternion rightArmRot(sf::Vector3(-1.0, 0.0, 0.0), M_PI_2);
    robot_->DefineFixedJoint("arm_right_fixed_joint", "base_link", "arm_right_link",
        sf::Transform(rightArmRot, sf::Vector3(0.0219, -0.0445, 0.0705)));
    robot_->BuildKinematicStructure();

    sf::BodyPhysicsSettings propPhy;
    propPhy.mode = sf::BodyPhysicsMode::SURFACE;
    propPhy.collisions = false;
    propPhy.buoyancy = false;

    const sf::Scalar propellerMeshScale = PROPELLER_DIAMETER / sf::Scalar(0.2);
    auto propellerMesh1 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_leftfront", propPhy, dataPath + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_red");
    auto propellerMesh2 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_leftback", propPhy, dataPath + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_blue");
    auto propellerMesh3 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_rightfront", propPhy, dataPath + "propeller_air.obj",
        propellerMeshScale, sf::I4(), "Fiberglass", "propeller_blue");
    auto propellerMesh4 = std::make_shared<sf::Polyhedron>(
        "propeller_mesh_rightback", propPhy, dataPath + "propeller_air.obj",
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
    const auto airCalibration = MakeTeleh4zAirPropellerCalibration();

    constexpr sf::Scalar maxSetpointAir = 31200.0;
    constexpr sf::Scalar maxSetpointWater = 700.0;
    constexpr bool kFaceDownForceDirection = false;
    props_.resize(4, nullptr);
    props_[0] = new sf::HybridPropellerManager("HybridProp1", propellerMesh1, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir, rotorModel1, thrustModel1, maxSetpointWater, true, false, true,
        kFaceDownForceDirection, airCalibration);
    props_[1] = new sf::HybridPropellerManager("HybridProp2", propellerMesh2, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir, rotorModel2, thrustModel2, maxSetpointWater, false, false, true,
        kFaceDownForceDirection, airCalibration);
    props_[2] = new sf::HybridPropellerManager("HybridProp3", propellerMesh3, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir, rotorModel3, thrustModel3, maxSetpointWater, false, false, true,
        kFaceDownForceDirection, airCalibration);
    props_[3] = new sf::HybridPropellerManager("HybridProp4", propellerMesh4, PROPELLER_DIAMETER,
        0.1, 0.01, maxSetpointAir, rotorModel4, thrustModel4, maxSetpointWater, true, false, true,
        kFaceDownForceDirection, airCalibration);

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

    for(auto* prop : props_)
        if(prop)
            prop->setSetpoint(collectiveSetpoint_);

    openCsv();

    AddRobot(robot_, lockedPoseForWorldZ(-config_.z0));
    SolveICProblem();

    std::cout << "[OPEN_LOOP_Z] Scenario built. z0=" << config_.z0
              << " z_stop=" << config_.zStop
              << " duration=" << config_.duration
              << " target_T_sum=" << config_.targetThrustSum
              << " mode=" << getModeName()
              << " waveHeight=" << config_.waveHeight
              << std::endl;
}

sf::Transform Teleh4zZAxisOpenLoopThrustTestManager::getRobotPose() const
{
    return robot_ ? robot_->getTransform() : sf::I4();
}

sf::Vector3 Teleh4zZAxisOpenLoopThrustTestManager::getRobotEuler() const
{
    return sf::Vector3(0, 0, 0);
}
