// FluidDynamicsTestManager.h
// 位于 stonefish/Tests/FluidDynamicsTest/FluidDynamicsTestManager.h

#ifndef FLUID_DYNAMICS_TEST_MANAGER_H
#define FLUID_DYNAMICS_TEST_MANAGER_H

#include <core/SimulationManager.h>    // 对应 Library/include/core/SimulationManager.h
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <actuators/SimpleThruster.h>


class FluidDynamicsTestManager : public sf::SimulationManager
{
public:
    FluidDynamicsTestManager(sf::Scalar stepsPerSecond);

    void BuildScenario() override;
    void SimulationStepCompleted(sf::Scalar timeStep) override;

private:
    std::shared_ptr<rclcpp::Node> ros_node_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    sf::SimpleThruster* thruster1_;
    sf::SimpleThruster* thruster2_;

    void cmdCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
};

#endif // FLUID_DYNAMICS_TEST_MANAGER_H

