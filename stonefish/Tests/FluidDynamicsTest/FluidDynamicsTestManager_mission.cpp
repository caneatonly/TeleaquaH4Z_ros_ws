#include "FluidDynamicsTestManager.h"
#include <entities/solids/Box.h>
#include <entities/solids/Compound.h> 
#include <actuators/HybridPropellerManager.h>
#include <actuators/ActuatorDynamics.h>
#include <sensors/scalar/Odometry.h>
#include <core/FeatherstoneRobot.h>
#include <graphics/OpenGLTrackball.h>
#include <utils/SystemUtil.hpp>
#include <utils/UnitSystem.h>
#include <core/NED.h>
#include <btBulletDynamicsCommon.h> 
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <thread>
#include <mutex>
#include <entities/solids/Polyhedron.h>
#include <entities/forcefields/Jet.h>
#include <entities/forcefields/Uniform.h>

// 将 FlyingTestManager 中的欧拉角转换函数拷贝过来
sf::Vector3 FluidDynamicsTestManager::quatToEuler(const sf::Quaternion& q)
{
    sf::Scalar ysqr = q.y()*q.y();
    sf::Scalar t0 = 2*(q.w()*q.x() + q.y()*q.z());
    sf::Scalar t1 = 1 - 2*(q.x()*q.x() + ysqr);
    sf::Scalar roll = std::atan2(t0, t1);
    sf::Scalar t2 = 2*(q.w()*q.y() - q.z()*q.x());
    t2 = std::max(sf::Scalar(-1), std::min(sf::Scalar(1), t2));
    sf::Scalar pitch = std::asin(t2);
    sf::Scalar t3 = 2*(q.w()*q.z() + q.x()*q.y());
    sf::Scalar t4 = 1 - 2*(ysqr + q.z()*q.z());
    sf::Scalar yaw = std::atan2(t3, t4);
    return sf::Vector3(roll, pitch, yaw);
}

// 与 FlyingTestManager 相同的 PID 参数
void FluidDynamicsTestManager::setAirPIDParams(){
    // Fiberglass
    pidPosX = PIDCtrl(0.4, 0.0, 0.2);
    pidPosY = PIDCtrl(0.4, 0.0, 0.2);
    pidAlt = PIDCtrl(0.5, 1.0, 0.5);
    pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    pidYawRate = PIDCtrl(0.2, 0.0, 0.1);

    // WaterLike
    // pidAlt = PIDCtrl(1.0, 1.0, 1);
    // pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    // pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    // pidYawRate = PIDCtrl(0.2, 0.0, 0.1);

    // Foam
    // pidAlt = PIDCtrl(1.0, 0.5, 0.5);
    // pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    // pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    // pidYawRate = PIDCtrl(0.2, 0.0, 0.1);

    // Fiberglass_z2_to_z1
    // pidAlt = PIDCtrl(0.1, 0.0, 0.5);
    // pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    // pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    // pidYawRate = PIDCtrl(0.2, 0.0, 0.1);
}

void FluidDynamicsTestManager::setWaterPIDParams(){
    pidPosX = PIDCtrl(1.0, 1.0, 0.5);
    pidPosY = PIDCtrl(1.0, 1.0, 0.5);
    pidAlt = PIDCtrl(5.0, 4.5, 0.5);
    pidRoll = PIDCtrl(0.2, 0.0, 0.1);
    pidPitch = PIDCtrl(0.2, 0.0, 0.1);
    pidYawRate = PIDCtrl(0.2,0.0, 0.1);
}

void FluidDynamicsTestManager::applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd)
{
    sf::Scalar kRoll  = 0.2;
    sf::Scalar kPitch = 0.2;
    sf::Scalar kYaw   = 1.8;

    sf::Scalar thrust1 = th - kPitch*pitchCmd - kYaw*yawCmd; // Front
    sf::Scalar thrust2 = th + kPitch*pitchCmd - kYaw*yawCmd; // Back
    sf::Scalar thrust3 = th + kRoll*rollCmd   + kYaw*yawCmd; // Right
    sf::Scalar thrust4 = th - kRoll*rollCmd   + kYaw*yawCmd; // Left

    auto clamp = [&](sf::Scalar v) {
        if(v > maxSp) v = maxSp;
        if(v < minSp) v = minSp;
        return v;
    };

    bool inWater = false;
    if (thruster1_ && thruster1_->getCurrentInWater()) inWater = true;
    else if (thruster2_ && thruster2_->getCurrentInWater()) inWater = true;
    else if (thruster3_ && thruster3_->getCurrentInWater()) inWater = true;
    else if (thruster4_ && thruster4_->getCurrentInWater()) inWater = true;

    if(thruster1_) thruster1_->setSetpoint(clamp(thrust1));
    if(thruster2_) thruster2_->setSetpoint(clamp(thrust2));
    if(thruster3_) thruster3_->setSetpoint(clamp(thrust3));
    if(thruster4_) thruster4_->setSetpoint(clamp(thrust4));
}

FluidDynamicsTestManager::FluidDynamicsTestManager(sf::Scalar stepsPerSecond)
    : SimulationManager(stepsPerSecond, sf::SolverType::SOLVER_SI, sf::CollisionFilteringType::COLLISION_EXCLUSIVE), 
      node_(rclcpp::Node::make_shared("fluid_dynamics_test")), simulation_time_(0.0) {
    rclcpp::QoS qos(rclcpp::KeepLast(10));
    qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);

    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", qos,
        std::bind(&FluidDynamicsTestManager::cmdCallback, this, std::placeholders::_1));
    total_force_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/box/total_force", 10);
    buoyancy_force_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/box/buoyancy_force", 10);
    linear_velocity_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/box/linear_velocity", 10);
    submerged_volume_pub_ = node_->create_publisher<std_msgs::msg::Float64>("/box/submerged_volume", 10);
    position_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/box/position", 10);
    
    // 简化的螺旋桨状态发布器
    thruster1_state_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/thruster1/state", 10);
    thruster2_state_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/thruster2/state", 10);
    thruster3_state_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/thruster3/state", 10);
    thruster4_state_pub_ = node_->create_publisher<geometry_msgs::msg::Vector3>("/thruster4/state", 10);
    
    thruster1_ = nullptr;
    thruster2_ = nullptr;
    thruster3_ = nullptr;
    thruster4_ = nullptr;

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    spin_thread_ = std::thread([this](){
        executor_->spin();
    });

    fuselage = nullptr;
    initialized = false;
    stepCounter = 0;

    minSp = -1.0;   // 可以在水下允许 0
    maxSp = 1.0;
    maxSetpointAir = 15000;
    maxSetpointWater = 1000;


    z1 = -1.0;  //机体完全在空中
    z2 = 1.0;   //机体完全在水中
    z3 = -0.15;  //机体部分在水中，但旋翼在空中

    targetX = 0.0;
    targetY = 0.0;
    targetAlt     = z1;
    initAlt       = z2;
    targetRoll    = 0.0;
    targetPitch   = 0.0;
    targetYawRate = 0.0;
    centerBodyMaterial = "Fiberglass";   //Fiberglass, WaterLike, Foam

    wave_height = 0.0;  // 设置海浪高度

    //Fiberglass_z1_to_z2, Fiberglass_z2_to_z1, Fiberglass_z1_to_z3
    //WaterLike_z1_to_z2, WaterLike_z2_to_z1, WaterLike_z1_to_z3
    //Foam_z1_to_z2, Foam_z2_to_z1, Foam_z1_to_z3
    //z1_to_z2 5.0s
    //z1_to_z3 15.0s
    //z2_to_z1 2.0s
    //HybridPropeller_z2_z1_original
    //HybridPropeller_z2_z1_submergedRatio
    //HybridPropeller_z2_z1_submergedRatioFiltered
    log_file_name = "long_mission_log2.csv";
    log_duration = 60.0;

    long_mission_enabled_ = true;   // 长程实验 true；单程测试 false
}

void FluidDynamicsTestManager::cmdCallback(
        const geometry_msgs::msg::Twist::SharedPtr msg)
{
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    pending_setpoint_ = msg->linear.x;
}

void FluidDynamicsTestManager::BuildScenario()
{
    ///////求解器///////////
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

    // === 海洋环境设置 ===
    EnableOcean(wave_height); // 启用海洋，海平面高度为0
    getOcean()->setWaterType(0.2); // 设置水体类型
    getAtmosphere()->SetSunPosition(0.0, 60.0); // 设置太阳位置

    // getOcean()->AddVelocityField(new sf::Jet(sf::Vector3(0,0,1.0), sf::VY(), 0.3, 5.0));   // 垂直向上的喷流
    //getOcean()->AddVelocityField(new sf::Uniform(sf::Vector3(0.7071,-0.7071,0.0)));// auto-updated
    getOcean()->EnableCurrents();   //  启用水流
    //getNED()->Init(41.77737, 3.03376, 0.0); // 初始化NED坐标系（经纬度）

    // 1. 材料和外观
    CreateMaterial("Fiberglass", sf::UnitSystem::Density(sf::CGS, sf::MKS, 1.5), 0.3);  //玻璃纤维 > 水
    CreateMaterial("Foam", sf::UnitSystem::Density(sf::CGS, sf::MKS, 0.5), 0.3);        //泡沫 < 水
    CreateMaterial("WaterLike",  sf::UnitSystem::Density(sf::CGS, sf::MKS, 1.0), 0.3);  //类水材料 ~ 水
    CreateMaterial("Ground", 1000.0, 1.0);

    SetMaterialsInteraction("Fiberglass", "Fiberglass", 0.5, 0.2);
    SetMaterialsInteraction("Fiberglass", "Ground", 0.7, 0.4);
    SetMaterialsInteraction("Ground", "Ground", 0.9, 0.7);

    CreateLook("grid", sf::Color::Gray(1.f), 0.8f, 0.f, 0.f, sf::GetShaderPath() + "grid.png");
    CreateLook("white", sf::Color::Gray(1.f), 0.9f, 0.0f, 0.f);
    CreateLook("propeller", sf::Color::RGB(1.f, 0.f, 0.f), 0.3f, 0.f, 0.f);

    // 3. 机身和螺旋桨
    sf::BodyPhysicsSettings phy;
    phy.mode = sf::BodyPhysicsMode::FLOATING;
    phy.collisions = true;
    phy.buoyancy = true;

    sf::Box* arm1 = new sf::Box("Arm1", phy, sf::Vector3(1.0,0.01,0.01), sf::I4(), "Fiberglass", "white");
    sf::Box* arm2 = new sf::Box("Arm2", phy, sf::Vector3(0.01,1.0,0.01), sf::I4(), "Fiberglass", "white");
    // === 新增：中间竖直长方体机身（沿 Z 轴） ===
    sf::Box* centerBody = new sf::Box("CenterBody", phy,sf::Vector3(0.1, 0.1, 0.5), sf::I4(), centerBodyMaterial, "white");

    sf::Compound* fuselage = new sf::Compound("Fuselage", phy, arm1, sf::I4());
    fuselage->AddExternalPart(arm2, sf::I4());
    // 把竖直长方块加在机体中心（局部坐标 (0,0,0)，无旋转）
    fuselage->AddExternalPart(centerBody, sf::I4());

    AddSolidEntity(fuselage, sf::Transform(sf::IQ(), sf::Vector3(0,0,initAlt)));

    // 把局部变量赋给成员（如果成员同名可去掉 sf::Compound*）
    this->fuselage = fuselage;

    // 螺旋桨3D模型
    std::shared_ptr<sf::Polyhedron> propeller = std::make_shared<sf::Polyhedron>(
        "Propeller1", phy, sf::GetDataPath() + "propeller_air.obj", sf::Scalar(1), sf::I4(), "Fiberglass", "propeller");

    auto thrustModel = std::make_shared<sf::FDThrust>(0.2, 0.1, 0.1, 0.05, true, 20.0);
    auto rotorModel = std::make_shared<sf::MechanicalPI>(0.01, 8.0, 3.0, 2.0);

    // 创建四个Hybrid推进器
    thruster1_ = new sf::HybridPropellerManager(
        "HybridProp1", propeller, 0.2,
        0.1, 0.01, maxSetpointAir,
        rotorModel, thrustModel, maxSetpointWater,
        true,  false, true
    );
    thruster2_ = new sf::HybridPropellerManager(
        "HybridProp2", propeller, 0.2,
        0.1, 0.01, maxSetpointAir,
        rotorModel, thrustModel, maxSetpointWater,
        true,  false, true
    );
    thruster3_ = new sf::HybridPropellerManager(
        "HybridProp3", propeller, 0.2,
        0.1, 0.01, maxSetpointAir,
        rotorModel, thrustModel, maxSetpointWater,
        false, false, true
    );
    thruster4_ = new sf::HybridPropellerManager(
        "HybridProp4", propeller, 0.2,
        0.1, 0.01, maxSetpointAir,
        rotorModel, thrustModel, maxSetpointWater,
        false, false, true
    );

    // 挂载到机身四角
    thruster1_->AttachToSolid(fuselage, sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(0.5,0.0,-0.02)));
    thruster2_->AttachToSolid(fuselage, sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(-0.5,0.0,-0.02)));
    thruster3_->AttachToSolid(fuselage, sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(0.0,0.5,-0.02)));
    thruster4_->AttachToSolid(fuselage, sf::Transform(sf::Quaternion(0,M_PI_2,0), sf::Vector3(0.0,-0.5,-0.02)));
    AddActuator(thruster1_);
    AddActuator(thruster2_);
    AddActuator(thruster3_);
    AddActuator(thruster4_);


    // 初始设定点可以先全部 0，由 PID 控制
    thruster1_->setSetpoint(0);
    thruster2_->setSetpoint(0);
    thruster3_->setSetpoint(0);
    thruster4_->setSetpoint(0);

    initial_pos_ = fuselage->getCGTransform().getOrigin();
    initialized = true;

    std::cout << "[BuildScenario] Fuselage phy.mode = "
              << (int)fuselage->getBodyPhysicsMode()   // ← 用 fuselage，而不是 main_body
              << std::endl;
}

void FluidDynamicsTestManager::SimulationStepCompleted(sf::Scalar timeStep)
{
    simulation_time_ += timeStep;

    // std::cout << "----------------------------------------------------" << std::endl;
    // std::cout << "当前工作目录: " << std::filesystem::current_path() << std::endl;

    // 获取机身实体
    sf::SolidEntity* main_body = (sf::SolidEntity*)getEntity("Fuselage");
    if (main_body == nullptr) {
        std::cout << "错误: 未找到机身实体!" << std::endl;
        return;
    }
    // 打印机身质量
    // std::cout << "机身质量: " << main_body->getMass() << " kg" << std::endl;
    // std::cout << "机身重力: " << main_body->getMass() * 9.8 << " N" << std::endl;

    // 只允许z轴平移，禁止x、y方向移动，禁止旋转
    main_body->getRigidBody()->setLinearFactor(btVector3(1, 1, 1));
    main_body->getRigidBody()->setAngularFactor(btVector3(1, 1, 1));

    // 获取螺旋桨状态
    sf::HybridPropellerManager* thruster1 = (sf::HybridPropellerManager*)getActuator("HybridProp1");
    sf::HybridPropellerManager* thruster2 = (sf::HybridPropellerManager*)getActuator("HybridProp2");
    sf::HybridPropellerManager* thruster3 = (sf::HybridPropellerManager*)getActuator("HybridProp3");
    sf::HybridPropellerManager* thruster4 = (sf::HybridPropellerManager*)getActuator("HybridProp4");


    /*
    // 统一打印四个推进器的过渡时间
    if (thruster1 && thruster2 && thruster3 && thruster4) {
        std::cout << "推进器穿越水面过渡时间(s): "
                  << thruster1->getCurrentTransitionTime() << ", "
                  << thruster2->getCurrentTransitionTime() << ", "
                  << thruster3->getCurrentTransitionTime() << ", "
                  << thruster4->getCurrentTransitionTime() << std::endl;
    }
    */

    // 获取机身位置和速度
    sf::Vector3 position, linearVelocity, angularVelocity;
    sf::Vector3 buoyancyForce, buoyancyTorque, totalForce, quadraticDrag, quadraticDragTorque, linearDrag, linearDragTorque;
    sf::Scalar Swet = 0, submergedVolume = 0;
    sf::Vector3 current_pos, constrained_pos; 

    // === 新增：计算当前位置(x,y)的海面高度 ===
    sf::Scalar wave_z = 0.0;

    if (main_body) {
        main_body->getHydrodynamicForces(
            buoyancyForce, buoyancyTorque,
            quadraticDrag, quadraticDragTorque,
            linearDrag, linearDragTorque
        );
        totalForce = main_body->getAppliedForce();
        position = main_body->getCGTransform().getOrigin();
        linearVelocity = main_body->getLinearVelocity();
        angularVelocity = main_body->getAngularVelocity();
        Swet = main_body->getWettedSurface();
        submergedVolume = main_body->getSubmergedVolume();
        current_pos = position;
        constrained_pos = sf::Vector3(current_pos.x(), current_pos.y(), current_pos.z());

        if (getOcean()) {
            wave_z = getOcean()->GetDepth(sf::Vector3(position.x(), position.y(), 0.0));
        }
    } else {
        position = linearVelocity = angularVelocity = buoyancyForce = buoyancyTorque = totalForce = quadraticDrag = quadraticDragTorque = linearDrag = linearDragTorque = sf::Vector3(0,0,0);
        Swet = submergedVolume = 0;
        current_pos = constrained_pos = sf::Vector3(0,0,0);
    }
    double current_z = position.z();

    // 获取湿表面和阻力系数
    sf::Vector3 Cd, Cf;
    if (main_body) main_body->getHydrodynamicCoefficients(Cd, Cf);
    sf::Vector3 fluidVel = getOcean()->GetFluidVelocity(position);

    if (!fuselage) {
        return;
    }

    // 使用机身的世界变换
    sf::Transform WT = fuselage->getGTransform();
    sf::Quaternion q  = WT.getRotation();
    sf::Vector3   pos = WT.getOrigin();
    sf::Vector3   euler = quatToEuler(q);

    // ====== 1. 计算线/角加速度（差分近似） ======
    static sf::Vector3 lastLinearVel(0, 0, 0);
    static sf::Vector3 lastAngularVel(0, 0, 0);

    sf::Vector3 linearAccel(0, 0, 0);
    sf::Vector3 angularAccel(0, 0, 0);
    if (timeStep > 0) {
        linearAccel  = (linearVelocity  - lastLinearVel)  / timeStep;
        angularAccel = (angularVelocity - lastAngularVel) / timeStep;
    }
    lastLinearVel  = linearVelocity;
    lastAngularVel = angularVelocity;

    // ====== 2. 获取各推进器推力 ======
    double T1 = (thruster1 ? thruster1->getThrust() : 0.0);
    double T2 = (thruster2 ? thruster2->getThrust() : 0.0);
    double T3 = (thruster3 ? thruster3->getThrust() : 0.0);
    double T4 = (thruster4 ? thruster4->getThrust() : 0.0);
    double Tsum = T1 + T2 + T3 + T4;

    // 姿态欧拉角（注意：这里用前面算好的 euler）
    double roll  = euler.x();
    double pitch = euler.y();
    double yaw   = euler.z();

    // ====== 3. 写入 CSV（限制记录时长） ======
    static bool headerWritten    = false;
    static bool loggingFinished  = false;
    const double LOG_DURATION    = log_duration;

    // 超过 10 秒后，不再记录，只提示一次
    if (simulation_time_ > LOG_DURATION) {
        if (!loggingFinished) {
            std::cout << "[LOG] Logging stopped at t=" 
                      << simulation_time_ << " s (>" << LOG_DURATION << " s)" 
                      << std::endl;
            loggingFinished = true;
        }
        // 后面照常做控制，不再写 CSV
    } else {
        // 正常写 CSV
        const std::string log_dir  = "/home/clj/stonefish_base/Tests/FluidDynamicsTest/experiment_log/OCEANS/EXP1";
        const std::string log_file = log_dir + "/" + log_file_name + ".csv";

        std::error_code ec;
        std::filesystem::create_directories(log_dir, ec);
        if (ec) {
            std::cerr << "创建日志目录失败: " << log_dir
                    << " err=" << ec.message() << std::endl;
        }

        std::ofstream out(log_file, std::ios::app);
        if (!out.is_open()) {
            std::cerr << "无法打开 " << log_file << std::endl;
        } else {
            if (!headerWritten) {
                out << "t,"
                    << "pos_x,pos_y,pos_z,"
                    << "roll,pitch,yaw,"
                    << "lin_vx,lin_vy,lin_vz,"
                    << "ang_vx,ang_vy,ang_vz,"
                    << "lin_ax,lin_ay,lin_az,"
                    << "ang_ax,ang_ay,ang_az,"
                    << "buoy_x,buoy_y,buoy_z,"
                    << "Swet,"
                    << "wave_z,"
                    << "T1,T2,T3,T4,T_sum"
                    << std::endl;
                headerWritten = true;
            }

            out << std::fixed << std::setprecision(6);
            out << simulation_time_ << ","
                // 位置（世界坐标）
                << position.x() << "," << position.y() << "," << position.z() << ","
                // 姿态欧拉角
                << roll << "," << pitch << "," << yaw << ","
                // 线速度
                << linearVelocity.x() << "," << linearVelocity.y() << "," << linearVelocity.z() << ","
                // 角速度
                << angularVelocity.x() << "," << angularVelocity.y() << "," << angularVelocity.z() << ","
                // 线加速度
                << linearAccel.x() << "," << linearAccel.y() << "," << linearAccel.z() << ","
                // 角加速度
                << angularAccel.x() << "," << angularAccel.y() << "," << angularAccel.z() << ","
                // 浮力
                << buoyancyForce.x() << "," << buoyancyForce.y() << "," << buoyancyForce.z() << ","
                // 湿表面
                << Swet << ","
                // 波面高度
                << wave_z << ","
                // 四个推进器推力及总和
                << T1 << "," << T2 << "," << T3 << "," << T4 << "," << Tsum
                << std::endl;
        }
    }

    // ====== 目标与长程过程状态机 ======
    // 自定义参数（按需改）
    if (long_mission_enabled_) {
        const sf::Scalar move_dist = 5.0;   // 行进距离（米）
        const sf::Scalar hold_time = 1.5;   // 稳定判定需保持时间（秒）
        const sf::Scalar pos_tol   = 0.15;  // 位置误差阈值（米）
        const sf::Scalar vel_tol   = 0.08;  // 速度阈值（m/s）

        // 过程状态
        enum class MissionState {
            ASCEND_TO_AIR,    // 水下 -> 空中定点
            MOVE_POS_X,       // +X
            DIVE_TO_WATER,    // 下潜
            MOVE_POS_Y,       // +Y
            ASCEND_TO_AIR_2,  // 再次上浮
            MOVE_NEG_X,       // -X
            DIVE_TO_WATER_2,  // 再次下潜
            MOVE_NEG_Y,       // -Y 回原点
            ASCEND_TO_AIR_3   // 最后上浮回初始高度
        };

        static MissionState state = MissionState::ASCEND_TO_AIR;
        static sf::Scalar   hold_timer = 0.0;

        auto stateName = [](MissionState s) {
            switch (s) {
            case MissionState::ASCEND_TO_AIR:   return "ASCEND_TO_AIR";
            case MissionState::MOVE_POS_X:      return "MOVE_POS_X";
            case MissionState::DIVE_TO_WATER:   return "DIVE_TO_WATER";
            case MissionState::MOVE_POS_Y:      return "MOVE_POS_Y";
            case MissionState::ASCEND_TO_AIR_2: return "ASCEND_TO_AIR_2";
            case MissionState::MOVE_NEG_X:      return "MOVE_NEG_X";
            case MissionState::DIVE_TO_WATER_2: return "DIVE_TO_WATER_2";
            case MissionState::MOVE_NEG_Y:      return "MOVE_NEG_Y";
            case MissionState::ASCEND_TO_AIR_3: return "ASCEND_TO_AIR_3";
            default:                            return "UNKNOWN";
            }
        };

        if (stepCounter % 50 == 0) {
            std::cout << "[STATE] " << stateName(state)
                      << " target=(" << targetX << "," << targetY << "," << targetAlt << ")"
                      << " pos=(" << pos.x() << "," << pos.y() << "," << pos.z() << ")"
                      << std::endl;
        }

        // 初始参考点（以首次进入为准）
        static bool ref_init = false;
        static sf::Scalar x0 = 0.0, y0 = 0.0;
        if (!ref_init && fuselage) {
            x0 = pos.x();
            y0 = pos.y();
            ref_init = true;
        }

        auto stable = [&](sf::Scalar tx, sf::Scalar ty, sf::Scalar tz, bool onlyZVel) {
            sf::Scalar dx = pos.x() - tx;
            sf::Scalar dy = pos.y() - ty;
            sf::Scalar dz = pos.z() - tz;

            bool pos_ok = (std::abs(dx) < pos_tol &&
                           std::abs(dy) < pos_tol &&
                           std::abs(dz) < pos_tol);

            bool vel_ok = false;
            if (onlyZVel) {
                vel_ok = (std::abs(linearVelocity.z()) < vel_tol);
            } else {
                vel_ok = (std::abs(linearVelocity.x()) < vel_tol &&
                          std::abs(linearVelocity.y()) < vel_tol &&
                          std::abs(linearVelocity.z()) < vel_tol);
            }

            if (pos_ok && vel_ok) hold_timer += timeStep;
            else hold_timer = 0.0;

            return hold_timer >= hold_time;
        };
// ...existing code...
        switch (state) {
        case MissionState::ASCEND_TO_AIR:
            targetX = x0; targetY = y0; targetAlt = z1;
            if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::MOVE_POS_X; }
            break;
        case MissionState::MOVE_POS_X:
            targetX = x0 + move_dist; targetY = y0; targetAlt = z1;
            if (stable(targetX, targetY, targetAlt, false)) { hold_timer = 0.0; state = MissionState::DIVE_TO_WATER; }
            break;
        case MissionState::DIVE_TO_WATER:
            targetX = x0 + move_dist; targetY = y0; targetAlt = z2;
            if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::MOVE_POS_Y; }
            break;
        case MissionState::MOVE_POS_Y:
            targetX = x0 + move_dist; targetY = y0 + move_dist; targetAlt = z2;
            if (stable(targetX, targetY, targetAlt, false)) { hold_timer = 0.0; state = MissionState::ASCEND_TO_AIR_2; }
            break;
        case MissionState::ASCEND_TO_AIR_2:
            targetX = x0 + move_dist; targetY = y0 + move_dist; targetAlt = z1;
            if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::MOVE_NEG_X; }
            break;
        case MissionState::MOVE_NEG_X:
            targetX = x0; targetY = y0 + move_dist; targetAlt = z1;
            if (stable(targetX, targetY, targetAlt, false)) { hold_timer = 0.0; state = MissionState::DIVE_TO_WATER_2; }
            break;
        case MissionState::DIVE_TO_WATER_2:
            targetX = x0; targetY = y0 + move_dist; targetAlt = z2;
            if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::MOVE_NEG_Y; }
            break;
        case MissionState::MOVE_NEG_Y:
            targetX = x0; targetY = y0; targetAlt = z2;
            if (stable(targetX, targetY, targetAlt, true)) { hold_timer = 0.0; state = MissionState::ASCEND_TO_AIR_3; }
            break;
        case MissionState::ASCEND_TO_AIR_3:
            targetX = x0; targetY = y0; targetAlt = z1;
            break;
        }
    }

    // ========= 新 PID 控制（采用 FlyingTestManager 思路） =========

    // *** 修改：带锁定的倾角保护 ***
    // 1.1 如果已经被杀掉，直接停转并返回，不再判断角度
    if (isKilled) {
        applyMix(0, 0, 0, 0);
        if(stepCounter % 50 == 0) std::cout << "[CTRL] KILLED (Tilt Protection)" << std::endl;
        return;
    }
    // 1.2 检查是否触发保护
    if(std::abs(euler.x()) > 2.0 || std::abs(euler.y()) > 2.0) {
        isKilled = true; // 永久锁定
        applyMix(0, 0, 0, 0);
        std::cout << "[CTRL] TRIGGERED TILT PROTECTION! MOTORS OFF." << std::endl;
        return;
    }

    // --- 环境检测与 PID 切换（完全复制 FlyingTest 逻辑） ---
    sf::Scalar immersed = 0;
    if (thruster1_) immersed += thruster1_->getCurrentInWater() ? 1 : 0;
    if (thruster2_) immersed += thruster2_->getCurrentInWater() ? 1 : 0;
    if (thruster3_) immersed += thruster3_->getCurrentInWater() ? 1 : 0;
    if (thruster4_) immersed += thruster4_->getCurrentInWater() ? 1 : 0;

    // 至少 3 个在水下才认为整体在水中；1~2 个则视为 crossing，转向空气参数
    bool inWater = immersed >= 3;

    static bool wasInWater = false;
    static bool isFirstRun = true;
    static sf::Scalar modeSwitchTimer = 0.0;  // 记录模式切换后经过的时间

    if (inWater != wasInWater || isFirstRun) {
        modeSwitchTimer = 0.0;  // 重新计时

        if (inWater) {
            std::cout << "[MODE] Switching to WATER Mode" << std::endl;
            setWaterPIDParams();
        } else {
            std::cout << "[MODE] Switching to AIR Mode" << std::endl;
            setAirPIDParams();
        }
        wasInWater = inWater;
        isFirstRun = false;

        // 切换时把所有 PID 的积分清零，避免积累误差爆冲
        pidPosX.integ = 0;
        pidPosY.integ = 0;
        pidAlt.integ   = 0;
        pidRoll.integ  = 0;
        pidPitch.integ = 0;
        pidYawRate.integ = 0;
    } else {
        modeSwitchTimer += timeStep;
    }

    // --- 高度 PID ---
    sf::Scalar altErr = pos.z() - targetAlt;
    altErr = std::max(sf::Scalar(-1.0), std::min(sf::Scalar(1.0), altErr));

    sf::Scalar altOut = pidAlt.step(altErr, timeStep);

    pidAlt.integ = std::max(sf::Scalar(-0.15), std::min(sf::Scalar(0.15), pidAlt.integ));

    // 水下给一个油门偏置（用于对抗洋流时保持推力）
    sf::Scalar throttle = altOut;
    if (inWater) {
        const sf::Scalar baseThrottleWater = 1.6; // 可调 0.3~1.5
        throttle += baseThrottleWater;
    }

    // --- 根据环境限幅油门 ---
    if (inWater) {
        // 水下：允许更大推力
        if (throttle >  6.0) throttle = 6.0;
        if (throttle < -6.0) throttle = -6.0;
    } else {
        // 空气中：推力限制更小
        if (throttle > 1.0) throttle = 1.0;
        if (throttle < -1.0) throttle = -1.0;
    }

    // --- 位置环 PID（XY -> 期望 roll/pitch） ---
    sf::Scalar xErr = targetX - pos.x();
    sf::Scalar yErr = targetY - pos.y();

    sf::Scalar desPitch = -pidPosX.step(xErr, timeStep); // +x => pitch forward
    sf::Scalar desRoll  = pidPosY.step(yErr, timeStep); // +y => roll right

    // 积分限幅
    pidPosX.integ = std::max(sf::Scalar(-0.3), std::min(sf::Scalar(0.3), pidPosX.integ));
    pidPosY.integ = std::max(sf::Scalar(-0.3), std::min(sf::Scalar(0.3), pidPosY.integ));

    // 最大倾角限制（约 20°）
    sf::Scalar maxTilt = 0.5;
    if (desPitch >  maxTilt) desPitch =  maxTilt;
    if (desPitch < -maxTilt) desPitch = -maxTilt;
    if (desRoll  >  maxTilt) desRoll  =  maxTilt;
    if (desRoll  < -maxTilt) desRoll  = -maxTilt;

    // --- 姿态 PID ---
    sf::Scalar rollOut  = 0;
    sf::Scalar pitchOut = 0;
    sf::Scalar yawOut   = 0;

    if (1) {
        sf::Scalar rollErr  = desRoll  - euler.x();
        sf::Scalar pitchErr = desPitch - euler.y();
        sf::Scalar yawErr   = targetYawRate - euler.z();

        while(yawErr >  M_PI) yawErr -= 2.0 * M_PI;
        while(yawErr < -M_PI) yawErr += 2.0 * M_PI;

        rollOut  = pidRoll.step(rollErr, timeStep);
        pitchOut = pidPitch.step(pitchErr, timeStep);
        yawOut   = pidYawRate.step(yawErr, timeStep);

        rollOut  = -rollOut;
        pitchOut = -pitchOut;
        yawOut   = -yawOut;

        sf::Scalar maxAtt = 0.1;
        sf::Scalar maxYaw = 0.15;

        if(rollOut  > maxAtt) rollOut  = maxAtt;  if(rollOut  < -maxAtt)  rollOut  = -maxAtt;
        if(pitchOut > maxAtt) pitchOut = maxAtt;  if(pitchOut < -maxAtt)  pitchOut = -maxAtt;
        if(yawOut   > maxYaw) yawOut   = maxYaw;  if(yawOut   < -maxYaw)  yawOut   = -maxYaw;
    }

    applyMix(throttle, rollOut, pitchOut, yawOut);

    // std::cout << "[CTRL] z=" << pos.z()
    //         << " x=" << pos.x()
    //         << " y=" << pos.y()
    //         << " yErr=" << yErr
    //         << " th=" << throttle
    //         << " r="  << euler.x()
    //         << " p="  << euler.y()
    //         << " y="  << euler.z()
    //         << (inWater ? " [WATER]" : " [AIR]") 
    //         << std::endl;

    stepCounter++;
}

FluidDynamicsTestManager::~FluidDynamicsTestManager(){
    if (executor_) executor_->cancel();
    if (spin_thread_.joinable()) spin_thread_.join();
}
