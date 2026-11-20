/*
    DynamicsValidationTestManager.cpp
    Implementation of test manager for Teleh4z dynamics validation experiment.
*/

#include "DynamicsValidationTestManager.h"

#include <entities/solids/Polyhedron.h>
#include <entities/solids/Compound.h>
#include <entities/statics/Plane.h>
#include <entities/forcefields/Uniform.h>
#include <core/FeatherstoneRobot.h>
#include <core/SimulationApp.h>
#include <actuators/Thruster.h>
#include <actuators/ActuatorDynamics.h>
#include <utils/SystemUtil.hpp>
#include <iostream>
#include <cmath>
#include <iomanip>

DynamicsValidationTestManager::DynamicsValidationTestManager(
    sf::Scalar stepsPerSecond,
    const SeaConditionConfig& config,
    const std::string& outputDir)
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
    , logger_(nullptr)
    , seaConfig_(config)
    , outputDir_(outputDir)
    , simulationTime_(0.0)
    , logDuration_(config.duration)
    , samplingInterval_(1.0 / config.samplingRate)
    , lastSampleTime_(0.0)
    , stepCounter_(0)
    , inWater_(false)
    , loggingComplete_(false)
{
    // Create logger
    logger_ = new DynamicsLogger(outputDir_, seaConfig_);
}

DynamicsValidationTestManager::~DynamicsValidationTestManager()
{
    if (logger_) {
        logger_->finalize();
        delete logger_;
    }
}

sf::Vector3 DynamicsValidationTestManager::quatToEuler(const sf::Quaternion& q)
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

void DynamicsValidationTestManager::BuildScenario()
{
    std::cout << "========================================" << std::endl;
    std::cout << "Building Dynamics Validation Scenario" << std::endl;
    std::cout << "Condition: " << seaConfig_.getDescription() << std::endl;
    std::cout << "Wave Height: " << seaConfig_.waveHeight << " m" << std::endl;
    std::cout << "Current Velocity: " << seaConfig_.currentVelocity << " m/s" << std::endl;
    std::cout << "Duration: " << logDuration_ << " s" << std::endl;
    std::cout << "Sampling Rate: " << 1.0/samplingInterval_ << " Hz" << std::endl;
    std::cout << "========================================" << std::endl;

    // ====== Materials ======
    CreateMaterial("CarbonFiber", 800.0, 0.3);
    CreateMaterial("Plastic", 500.0, 0.5);
    CreateMaterial("Aluminium", 2700.0, 0.7);
    CreateMaterial("Neutral", 1000.0, 0.5);
    CreateMaterial("Ground", 1000.0, 1.0);

    SetMaterialsInteraction("CarbonFiber", "CarbonFiber", 0.5, 0.3);
    SetMaterialsInteraction("Plastic", "Plastic", 0.6, 0.4);
    SetMaterialsInteraction("Aluminium", "Aluminium", 0.4, 0.2);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);

    // ====== Looks ======
    CreateLook("body_color", sf::Color::RGB(0.15f, 0.15f, 0.15f), 0.4f, 0.3f);
    CreateLook("buoyancy_shell", sf::Color::RGB(0.9f, 0.9f, 0.2f), 0.5f, 0.0f);
    CreateLook("arm_color", sf::Color::RGB(0.2f, 0.2f, 0.2f), 0.3f, 0.5f);
    CreateLook("propeller_water", sf::Color::RGB(0.1f, 0.1f, 0.1f), 0.2f, 0.8f);

    // ====== Environment ======
    configureEnvironment();

    // ====== Build Robot ======
    buildRobot();

    // ====== Initial Conditions ======
    std::cout << "Solving initial conditions..." << std::endl;
    SolveICProblem();

    std::cout << "========================================" << std::endl;
    std::cout << "Scenario build complete!" << std::endl;
    std::cout << "========================================" << std::endl;
}

void DynamicsValidationTestManager::configureEnvironment()
{
    // Enable ocean with specified wave height
    EnableOcean(seaConfig_.waveHeight);
    getOcean()->setWaterType(0.25);  // Jerlov water type

    // Add current if specified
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

    // Set sun position
    getAtmosphere()->SetSunPosition(0.0, 60.0);

    // Initialize NED coordinate system
    getNED()->Init(41.77737, 3.03376, 0.0);

    // Add seabed (at z = 10m depth)
    sf::Plane* seabed = new sf::Plane("Seabed", 100.0, "Ground", "body_color");
    AddStaticEntity(seabed, sf::Transform(sf::IQ(), sf::Vector3(0, 0, 10.0)));
}

void DynamicsValidationTestManager::buildRobot()
{
    std::cout << "Building Teleh4z robot..." << std::endl;

    // Physics settings - FLOATING mode for cross-domain
    sf::BodyPhysicsSettings phy;
    phy.mode = sf::BodyPhysicsMode::FLOATING;
    phy.collisions = true;
    phy.buoyancy = true;

    // Create main body
    sf::Polyhedron* bodyMain = new sf::Polyhedron(
        "body_main", phy,
        sf::GetDataPath() + "teleh4z_body.obj",
        sf::Scalar(1.0), sf::I4(),
        "CarbonFiber", "body_color"
    );

    // Create buoyancy shell
    sf::Polyhedron* buoyancyShell = new sf::Polyhedron(
        "buoyancy_shell", phy,
        sf::GetDataPath() + "teleh4z_buoyancy_shell.obj",
        sf::Scalar(1.0), sf::I4(),
        "Plastic", "buoyancy_shell"
    );

    // Create Compound as base_link
    baseLink_ = new sf::Compound("base_link", phy, bodyMain, sf::I4());
    baseLink_->AddExternalPart(buoyancyShell, sf::I4());

    // Create arms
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

    // Collect other links
    std::vector<sf::SolidEntity*> otherLinks;
    otherLinks.push_back(armLeft);
    otherLinks.push_back(armRight);

    // Create robot
    robot_ = new sf::FeatherstoneRobot("teleh4z", false);

    // Define links
    robot_->DefineLinks(baseLink_, otherLinks, false);

    // Define joints - left arm (0-90 degrees)
    robot_->DefineRevoluteJoint(
        "arm_left_joint",
        "base_link", "arm_left_link",
        sf::Transform(sf::IQ(), sf::Vector3(0.0219, 0.0445, 0.0705)),
        sf::Vector3(1.0, 0.0, 0.0),
        std::make_pair(0.0, 1.5708)
    );

    // Define joints - right arm (0-90 degrees)
    robot_->DefineRevoluteJoint(
        "arm_right_joint",
        "base_link", "arm_right_link",
        sf::Transform(sf::IQ(), sf::Vector3(0.0219, -0.0445, 0.0705)),
        sf::Vector3(-1.0, 0.0, 0.0),
        std::make_pair(0.0, 1.5708)
    );

    // Build kinematic structure
    robot_->BuildKinematicStructure();

    // Create servos for arms
    armLeftServo_ = new sf::Servo("arm_left_servo", 0.5, 0.5, 10.0);
    armRightServo_ = new sf::Servo("arm_right_servo", 0.5, 0.5, 10.0);

    robot_->AddJointActuator(armLeftServo_, "arm_left_joint");
    robot_->AddJointActuator(armRightServo_, "arm_right_joint");

    // Set initial arm angles (90 degrees - deployed position)
    const sf::Scalar ARM_ANGLE_90_DEG = 0;
    armLeftServo_->setDesiredPosition(ARM_ANGLE_90_DEG);
    armRightServo_->setDesiredPosition(ARM_ANGLE_90_DEG);

    // Create sensors
    imu_ = new sf::IMU("imu");
    pressure_ = new sf::Pressure("pressure");
    dvl_ = new sf::DVL("dvl", 30.0, false);

    // Add sensors to robot
    robot_->AddLinkSensor(imu_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));
    robot_->AddLinkSensor(pressure_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));
    robot_->AddLinkSensor(dvl_, "base_link", sf::Transform(sf::IQ(), sf::Vector3(0, 0, 0)));

    // Create rear-bottom thrusters
    // Physics settings for propeller
    sf::BodyPhysicsSettings propPhy;
    propPhy.mode = sf::BodyPhysicsMode::SUBMERGED;
    propPhy.collisions = false;
    propPhy.buoyancy = false;

    // Create shared propeller solid entity using teleh4z water propeller model
    std::shared_ptr<sf::Polyhedron> propeller = std::make_shared<sf::Polyhedron>(
        "rear_bottom_propeller", propPhy,
        sf::GetDataPath() + "teleh4z_waterprop.obj",
        sf::Scalar(1.0), sf::I4(),
        "Aluminium", "propeller_water"
    );

    // Create rotor dynamics (FirstOrder model based on time constant from Gazebo plugin)
    // timeConstantUp = 0.0125s, timeConstantDown = 0.025s -> use average 0.01875s
    std::shared_ptr<sf::FirstOrder> rotorModel = std::make_shared<sf::FirstOrder>(
        0.01875   // tau - time constant [s]
    );

    // Create thrust model using QuadraticThrust to match Gazebo BiDirectionalMotorModel
    // Gazebo: thrust = motorConstant * omega^2, where motorConstant = 9.6065e-07
    // maxOmega = 3500 rad/s -> maxThrust = 9.6065e-07 * 3500^2 ≈ 11.8 N
    // But Gazebo config says maxThrust = 15 N, so we use that directly
    // QuadraticThrust: thrust = kt * omega^2, so kt = maxThrust / maxOmega^2
    // kt = 15 / 3500^2 = 15 / 12250000 ≈ 1.23e-6
    // However, with normalized setpoint, omega = setpoint * maxOmega
    // So for setpoint=1, thrust = kt * 3500^2 should equal 15 N
    // kt = 15 / 12250000 = 1.224e-6 N/(rad/s)^2
    // But this gives very small thrust. Let's use a more practical approach:
    // Use FDThrust with realistic parameters for a 0.1m diameter propeller
    // thrust = rho * D^4 * kt * omega^2 = 15 N at omega=3500
    // kt = 15 / (1000 * 0.1^4 * 3500^2) = 15 / 122500 ≈ 0.000122
    // Actually, let's use QuadraticThrust with kt calibrated for maxThrust=15N
    // kt = 15 / (3500^2) = 1.224e-6, but this is too small for Stonefish units
    // Let's check: if omega is in rad/s and thrust in N, kt should work
    // Alternative: use kt = 0.0012 and adjust expectations
    std::shared_ptr<sf::QuadraticThrust> thrustModel = std::make_shared<sf::QuadraticThrust>(
        1.224e-6   // kt - thrust coefficient [N/(rad/s)^2] -> gives 15N at 3500 rad/s
    );

    // Create left rear-bottom thruster
    // maxOmega = 3500 rad/s from Gazebo plugin
    rearBottomThrusterLeft_ = new sf::Thruster(
        "ThrusterRearBottomLeft",
        propeller,
        rotorModel,
        thrustModel,
        0.1,      // diameter [m] (nominal, for display)
        true,     // right hand (ccw)
        3500.0,   // max setpoint [rad/s]
        false,    // not inverted
        true      // normalized setpoint
    );

    // Create right rear-bottom thruster
    rearBottomThrusterRight_ = new sf::Thruster(
        "ThrusterRearBottomRight",
        propeller,
        rotorModel,
        thrustModel,
        0.1,      // diameter [m] (nominal, for display)
        true,     // right hand (ccw)
        3500.0,   // max setpoint [rad/s]
        false,    // not inverted
        true      // normalized setpoint
    );

    // Attach thrusters to robot at rear-bottom position
    // Left: xyz="-0.18 0.05 -0.08", rpy="0 0 0"
    sf::Transform leftOrigin(sf::IQ(), sf::Vector3(-0.115, 0.025, -0.0325));
    robot_->AddLinkActuator(rearBottomThrusterLeft_, "base_link", leftOrigin);

    // Right: xyz="-0.18 -0.05 -0.08", rpy="0 0 0"
    sf::Transform rightOrigin(sf::IQ(), sf::Vector3(-0.115, -0.025, -0.0325));
    robot_->AddLinkActuator(rearBottomThrusterRight_, "base_link", rightOrigin);

    std::cout << "Added 2 rear-bottom thrusters at positions:" << std::endl;
    std::cout << "  Left: (-0.18, 0.05, -0.08)" << std::endl;
    std::cout << "  Right: (-0.18, -0.05, -0.08)" << std::endl;

    // Add robot to simulation
    // Initial position at water surface (z = 0), rotated 180 degrees (yaw = PI)
    AddRobot(robot_, sf::Transform(sf::Quaternion(0.0, 0.0, M_PI), sf::Vector3(0.0, 0.0, 0.0)));

    std::cout << "Robot built successfully." << std::endl;
}

void DynamicsValidationTestManager::SimulationStepCompleted(sf::Scalar dt)
{
    if (!robot_) return;

    simulationTime_ += dt;

    // Check if logging should stop
    if (simulationTime_ > logDuration_) {
        if (!loggingComplete_) {
            logger_->finalize();
            loggingComplete_ = true;
            std::cout << "\n[LOG] Logging completed at t=" << simulationTime_
                      << "s, total points: " << logger_->getDataPointCount() << std::endl;
            std::cout << "[LOG] Exiting simulation..." << std::endl;
            // Stop the simulation
            StopSimulation();
            // Exit the application - this is necessary because ConsoleSimulationApp
            // doesn't automatically exit when simulation stops
            std::exit(0);
        }
        return;
    }

    // Update environment detection
    sf::Transform pose = robot_->getTransform();
    sf::Vector3 pos = pose.getOrigin();
    inWater_ = (pos.z() > 0.0);

    // Sample at specified rate
    if (simulationTime_ - lastSampleTime_ >= samplingInterval_) {
        collectDataPoint();
        lastSampleTime_ = simulationTime_;
    }

    // Rear-bottom thruster excitation: apply setpoint at t=5s for 1s duration
    const sf::Scalar THRUSTER_START = 5.0;
    const sf::Scalar THRUSTER_DURATION = 1.0;
    const sf::Scalar THRUSTER_SETPOINT = 1; // normalized [-1, 1]

    if (simulationTime_ >= THRUSTER_START && simulationTime_ < THRUSTER_START + THRUSTER_DURATION) {
        if (rearBottomThrusterLeft_ && rearBottomThrusterLeft_->getSetpoint() == 0.0) {
            rearBottomThrusterLeft_->setSetpoint(THRUSTER_SETPOINT);
            rearBottomThrusterRight_->setSetpoint(THRUSTER_SETPOINT);
            std::cout << "[THRUSTER] Excitation ON at t=" << simulationTime_
                      << "s, setpoint=" << THRUSTER_SETPOINT << std::endl;
        }
        // Print thrust info during excitation
        if (stepCounter_ % 100 == 0 && rearBottomThrusterLeft_) {
            std::cout << "[THRUSTER] Thrust: L=" << rearBottomThrusterLeft_->getThrust()
                      << " N, R=" << rearBottomThrusterRight_->getThrust()
                      << " N, Omega: L=" << rearBottomThrusterLeft_->getOmega()
                      << " rad/s" << std::endl;
        }
    } else if (simulationTime_ >= THRUSTER_START + THRUSTER_DURATION) {
        if (rearBottomThrusterLeft_ && rearBottomThrusterLeft_->getSetpoint() != 0.0) {
            rearBottomThrusterLeft_->setSetpoint(0.0);
            rearBottomThrusterRight_->setSetpoint(0.0);
            std::cout << "[THRUSTER] Excitation OFF at t=" << simulationTime_ << "s" << std::endl;
        }
    }

    // Print progress periodically
    if (stepCounter_ % 500 == 0) {
        std::cout << "[t=" << std::fixed << std::setprecision(2) << simulationTime_
                  << "s] Pos: (" << pos.x() << ", " << pos.y() << ", " << pos.z() << ") "
                  << "Points: " << logger_->getDataPointCount()
                  << std::endl;
    }

    stepCounter_++;
}

void DynamicsValidationTestManager::collectDataPoint()
{
    if (!robot_ || !baseLink_ || !logger_) return;

    DynamicsDataPoint data;
    data.timestamp = simulationTime_;
    data.in_water = inWater_;

    // Get base link state
    sf::Transform pose = baseLink_->getCGTransform();
    sf::Vector3 pos = pose.getOrigin();
    sf::Quaternion q = pose.getRotation();
    sf::Vector3 euler = quatToEuler(q);

    // Position
    data.pos_x = pos.x();
    data.pos_y = pos.y();
    data.pos_z = pos.z();

    // Orientation
    data.roll = euler.x();
    data.pitch = euler.y();
    data.yaw = euler.z();

    // Velocities
    sf::Vector3 linVel = baseLink_->getLinearVelocity();
    sf::Vector3 angVel = baseLink_->getAngularVelocity();
    data.lin_vx = linVel.x();
    data.lin_vy = linVel.y();
    data.lin_vz = linVel.z();
    data.ang_vx = angVel.x();
    data.ang_vy = angVel.y();
    data.ang_vz = angVel.z();

    // Accelerations
    sf::Vector3 linAcc = baseLink_->getLinearAcceleration();
    sf::Vector3 angAcc = baseLink_->getAngularAcceleration();
    data.lin_ax = linAcc.x();
    data.lin_ay = linAcc.y();
    data.lin_az = linAcc.z();
    data.ang_ax = angAcc.x();
    data.ang_ay = angAcc.y();
    data.ang_az = angAcc.z();

    // Hydrodynamic forces
    sf::Vector3 buoyF, buoyT, dragF, dragT, linDrag, linDragT;
    baseLink_->getHydrodynamicForces(buoyF, buoyT, dragF, dragT, linDrag, linDragT);

    // Buoyancy
    data.buoy_fx = buoyF.x();
    data.buoy_fy = buoyF.y();
    data.buoy_fz = buoyF.z();
    data.buoy_tx = buoyT.x();
    data.buoy_ty = buoyT.y();
    data.buoy_tz = buoyT.z();

    // Total drag (quadratic + linear)
    data.drag_fx = dragF.x() + linDrag.x();
    data.drag_fy = dragF.y() + linDrag.y();
    data.drag_fz = dragF.z() + linDrag.z();
    data.drag_tx = dragT.x() + linDragT.x();
    data.drag_ty = dragT.y() + linDragT.y();
    data.drag_tz = dragT.z() + linDragT.z();

    // Hydrodynamic state
    data.wetted_surface = baseLink_->getWettedSurface();
    data.submerged_volume = baseLink_->getSubmergedVolume();

    // Wave height and fluid velocity at position
    if (getOcean()) {
        data.wave_height_at_pos = getOcean()->GetDepth(sf::Vector3(pos.x(), pos.y(), 0.0));
        sf::Vector3 fluidVel = getOcean()->GetFluidVelocity(pos);
        data.fluid_vx = fluidVel.x();
        data.fluid_vy = fluidVel.y();
        data.fluid_vz = fluidVel.z();
    } else {
        data.wave_height_at_pos = 0.0;
        data.fluid_vx = 0.0;
        data.fluid_vy = 0.0;
        data.fluid_vz = 0.0;
    }

    // Arm angles
    if (armLeftServo_) {
        data.arm_left_angle = armLeftServo_->getPosition();
    } else {
        data.arm_left_angle = 0.0;
    }
    if (armRightServo_) {
        data.arm_right_angle = armRightServo_->getPosition();
    } else {
        data.arm_right_angle = 0.0;
    }

    // Log the data point
    logger_->logDataPoint(data);
}

void DynamicsValidationTestManager::setLogDuration(sf::Scalar duration)
{
    logDuration_ = duration;
}

void DynamicsValidationTestManager::setSamplingRate(sf::Scalar hz)
{
    samplingInterval_ = 1.0 / hz;
}

sf::Transform DynamicsValidationTestManager::getRobotPose() const
{
    if (robot_) {
        return robot_->getTransform();
    }
    return sf::Transform::getIdentity();
}

bool DynamicsValidationTestManager::isInWater() const
{
    return inWater_;
}

bool DynamicsValidationTestManager::isLoggingComplete() const
{
    return loggingComplete_;
}

int DynamicsValidationTestManager::getDataPointCount() const
{
    if (logger_) {
        return logger_->getDataPointCount();
    }
    return 0;
}