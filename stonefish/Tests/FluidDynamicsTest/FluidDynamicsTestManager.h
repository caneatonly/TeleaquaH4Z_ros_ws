#ifndef FLUID_DYNAMICS_TEST_MANAGER_H
#define FLUID_DYNAMICS_TEST_MANAGER_H

#include <core/SimulationManager.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <std_msgs/msg/float64.hpp>
#include <actuators/HybridPropellerManager.h>
#include <mutex>
#include <thread>
#include <sensors/scalar/IMU.h>
#include <entities/solids/Compound.h>

struct PIDCtrl {
    sf::Scalar kp, ki, kd;
    sf::Scalar integ = 0;
    sf::Scalar prev = 0;
    PIDCtrl(sf::Scalar p=0,sf::Scalar i=0,sf::Scalar d=0):kp(p),ki(i),kd(d){}
    sf::Scalar step(sf::Scalar e, sf::Scalar dt){
        integ += e*dt;
        sf::Scalar der = (e - prev)/dt;
        prev = e;
        return kp*e + ki*integ + kd*der;
    }
    void reset(){ integ=0; prev=0; }
};

class FluidDynamicsTestManager : public sf::SimulationManager
{
public:
    FluidDynamicsTestManager(sf::Scalar stepsPerSecond);
    ~FluidDynamicsTestManager();

    void BuildScenario() override;
    void SimulationStepCompleted(sf::Scalar timeStep) override;

private:
    // ROS2 相关成员
    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread spin_thread_;
    
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr total_force_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr buoyancy_force_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr linear_velocity_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr submerged_volume_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr position_pub_;
    
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr thruster1_state_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr thruster2_state_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr thruster3_state_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr thruster4_state_pub_;

    // 仿真对象成员
    sf::HybridPropellerManager* thruster1_;
    sf::HybridPropellerManager* thruster2_;
    sf::HybridPropellerManager* thruster3_;
    sf::HybridPropellerManager* thruster4_;

    sf::Compound* fuselage = nullptr;

    sf::Scalar simulation_time_;
    sf::Vector3 initial_pos_;
    
    std::mutex cmd_mtx_;
    double pending_setpoint_;

    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

    sf::IMU* imu = nullptr;

    // // *** 修改：使用具体的 ColorCamera 类型 ***
    // sf::ColorCamera* camera = nullptr;

    sf::Scalar targetX;
    sf::Scalar targetY;
    sf::Scalar targetAlt;// 目标高度
    sf::Scalar initAlt;// 初始高度
    sf::Scalar targetRoll;
    sf::Scalar targetPitch;
    sf::Scalar targetYawRate;
    sf::Scalar maxSp;
    sf::Scalar minSp;
    sf::Scalar maxSetpointAir;
    sf::Scalar maxSetpointWater;
    sf::Scalar propRadius;
    sf::Scalar thrustCoeffAir; // 空气推力系数（与maxSetpointAir适配）
    sf::Scalar torqueCoeffAir;    // 空气扭矩系数

    sf::Scalar z1;
    sf::Scalar z2;
    sf::Scalar z3;

    // 边框中心坐标数组（顺时针顺序：四边形、二十四边形、五边形）
    static constexpr int NUM_RINGS = 3;
    sf::Vector3 ringCenters[NUM_RINGS];

    sf::Scalar wave_height;

    sf::Scalar log_duration;
    std::string log_file_name;
    std::string log_dir_path;
    std::string centerBodyMaterial;

    PIDCtrl pidPosX;
    PIDCtrl pidPosY;
    PIDCtrl pidAlt; 
    PIDCtrl pidRoll;
    PIDCtrl pidPitch;
    PIDCtrl pidYawRate;

    int warmupSteps = 200;
    int stepCounter = 0;
    int fuselageLinkIndex = -1;
    bool initialized = false;
    bool long_mission_enabled_;
    bool log_csv_enabled_;

    // *** 新增：保护锁 ***
    bool isKilled = false; 

    sf::Vector3 quatToEuler(const sf::Quaternion& q);

    void setAirPIDParams();
    void setWaterPIDParams();
    void setTransitionPIDParams();
    void applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd);
};

#endif // FLUID_DYNAMICS_TEST_MANAGER_H