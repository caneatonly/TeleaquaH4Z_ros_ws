/*    
    This file is a part of Stonefish.

    Stonefish is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    Stonefish is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

//
//  FlyingTestManager.h
//  Stonefish
//
//  Created by Patryk Cieslak on 06/05/2019.
//  Copyright (c) 2019 Patryk Cieslak. All rights reserved.
//

#ifndef __Stonefish__FlyingTestManager__
#define __Stonefish__FlyingTestManager__

#include <core/SimulationManager.h>
#include <actuators/HybridPropellerManager.h> 
#include <core/FeatherstoneRobot.h>
#include <actuators/Propeller.h>
#include <sensors/scalar/IMU.h>
#include <entities/solids/Compound.h>
#include <sensors/vision/ColorCamera.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <std_msgs/msg/float64.hpp>

namespace sf { class FeatherstoneEntity; }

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

class FlyingTestManager : public sf::SimulationManager
{
public:
    FlyingTestManager(sf::Scalar stepsPerSecond);
    void BuildScenario() override;
protected:
    void SimulationStepCompleted(sf::Scalar timeStep) override; // 闭环回调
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

    sf::Scalar simulation_time_;
    sf::Vector3 initial_pos_;
    
    std::mutex cmd_mtx_;
    double pending_setpoint_;
    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

    sf::FeatherstoneRobot* quadCopter = nullptr;
    sf::Compound* fuselage = nullptr;
    sf::Propeller* prop1 = nullptr;
    sf::Propeller* prop2 = nullptr;
    sf::Propeller* prop3 = nullptr;
    sf::Propeller* prop4 = nullptr;
    sf::IMU* imu = nullptr;

    // // *** 修改：使用具体的 ColorCamera 类型 ***
    // sf::ColorCamera* camera = nullptr;

    sf::Scalar targetAlt   = -1;// 目标高度
    sf::Scalar targetRoll  = 0.0;
    sf::Scalar targetPitch = 0.0;
    sf::Scalar targetYawRate = 0.0;

    PIDCtrl pidAlt; 
    PIDCtrl pidRoll;
    PIDCtrl pidPitch;
    PIDCtrl pidYawRate;

    void setAirPIDParams();
    void setWaterPIDParams();

    sf::Scalar baseThrottle = 0.4;//悬停油门
    sf::Scalar maxSp = 1.0;
    sf::Scalar minSp = 0.0;

    int warmupSteps = 200;
    int stepCounter = 0;
    int fuselageLinkIndex = -1;
    bool initialized = false;

    // *** 新增：保护锁 ***
    bool isKilled = false; 

    sf::Vector3 quatToEuler(const sf::Quaternion& q);
    void applyMix(sf::Scalar th, sf::Scalar rollCmd, sf::Scalar pitchCmd, sf::Scalar yawCmd);
};

#endif
