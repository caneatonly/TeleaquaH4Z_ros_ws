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
//  Thruster.cpp
//  Stonefish
//
//  Created by Roger Pi on 03/06/2024
//  Modified by Patryk Cieslak on 30/06/2024
//  Copyright (c) 2024-2025 Roger Pi and Patryk Cieslak. All rights reserved.
//

#include "actuators/Thruster.h"

#include "core/SimulationApp.h"
#include "core/SimulationManager.h"
#include "graphics/GLSLShader.h"
#include "graphics/OpenGLContent.h"
#include "entities/SolidEntity.h"
#include <iostream>

namespace sf
{

Thruster::Thruster(std::string uniqueName,  std::shared_ptr<SolidEntity> propeller,
                                            std::shared_ptr<RotorDynamics> rotorDynamics,
                                            std::shared_ptr<ThrustModel> thrustConversion,
                                            Scalar diameter, bool rightHand, Scalar maxSetpoint,
                                            bool invertedSetpoint, bool normalizedSetpoint)
    : LinkActuator(uniqueName), RH(rightHand), D(diameter),
      theta(Scalar(0)), omega(Scalar(0)), thrust(Scalar(0)), torque(Scalar(0)),
      setpoint(Scalar(0)), setpointLimit(maxSetpoint), inv(invertedSetpoint), normalized(normalizedSetpoint),
      applyForces_(true),
      rotorModel(rotorDynamics), thrustModel(thrustConversion)
{
    setSetpointLimit(maxSetpoint);
    propeller_ = propeller;
    propeller_->BuildGraphicalObject();
}

ActuatorType Thruster::getType() const
{
    return ActuatorType::THRUSTER;
}

void Thruster::setSetpoint(Scalar s)
{
    if (normalized)
        setpoint = btClamped(s, Scalar(-1), Scalar(1)) * setpointLimit;
    else
        setpoint = btClamped(s, -setpointLimit, setpointLimit);
    if (inv) setpoint *= Scalar(-1);
    ResetWatchdog();
}

void Thruster::setSetpointLimit(Scalar limit)
{
    setpointLimit = btFabs(limit);
    rotorModel->setOutputLimit(setpointLimit*2); // Protect against uncontrolled behavior
}

Scalar Thruster::getSetpointLimit()
{
    return setpointLimit;
}

Scalar Thruster::getSetpoint() const
{
    return inv ? -setpoint : setpoint;
}

Scalar Thruster::getAngle() const
{
    return theta;
}

Scalar Thruster::getOmega() const
{
    return omega;
}

void Thruster::ForceStop()
{
    setpoint = Scalar(0);
    theta = Scalar(0);
    omega = Scalar(0);
    thrust = Scalar(0);
    torque = Scalar(0);
    if (rotorModel) {
        rotorModel->Reset();
    }
    ResetWatchdog();
}

Scalar Thruster::getThrust() const
{
    return thrust;
}

Scalar Thruster::getTorque() const
{
    return torque;
}

bool Thruster::isPropellerRight() const
{
    return RH;
}

Scalar Thruster::getPropellerDiameter() const
{
    return D;
}

void Thruster::setApplyForces(bool enabled)
{
    applyForces_ = enabled;
}

bool Thruster::getApplyForces() const
{
    return applyForces_;
}

void Thruster::Update(Scalar dt)
{
    Actuator::Update(dt);

    if (attach == nullptr)
        return; // No attachment, no action

    // Update rotation & angular velocity
    if (rotorModel->getType() == RotorDynamicsType::MECHANICAL_PI)
        std::static_pointer_cast<MechanicalPI>(rotorModel)->setDampingTorque(btFabs(torque));
    omega = rotorModel->Update(dt, setpoint);
    theta += omega * dt; // Just for animation

    // Check if thruster is sumberged and compute thrust model
    Transform solidTrans = attach->getCGTransform();
    Transform thrustTrans = attach->getOTransform() * o2a;
    Ocean *ocn = SimulationApp::getApp()->getSimulationManager()->getOcean();

    //std::cout << "[Thruster] attach=" << (attach ? "yes" : "no") << " thrustTrans=" << thrustTrans.getOrigin().x() << "," << thrustTrans.getOrigin().y() << "," << thrustTrans.getOrigin().z() << std::endl;
    //if (ocn != nullptr)
    //    std::cout << "[Thruster] IsInsideFluid=" << ocn->IsInsideFluid(thrustTrans.getOrigin()) << std::endl;

    // 修改：移除 IsInsideFluid() 的二元判断，允许在跨域过程中继续计算推力
    // HybridPropellerManager 会处理混合逻辑，Thruster 应始终执行推力计算
    // 这样动态密度更新才能在跨域过程中生效
    if (ocn != nullptr)
    {
        // Update Thrust
        if (thrustModel->getType() == ThrustModelType::FD)
        {
            Vector3 relPos = thrustTrans.getOrigin() - solidTrans.getOrigin();
            Vector3 velocity = attach->getLinearVelocityInLocalPoint(relPos);
            Scalar u = -thrustTrans.getBasis().getColumn(0).dot(ocn->GetFluidVelocity(thrustTrans.getOrigin()) - velocity);
            std::static_pointer_cast<FDThrust>(thrustModel)->setIncomingFluidVelocity(u);
        }
        //std::cout << "[Thruster] setpoint=" << setpoint << " omega=" << omega << std::endl;
        auto out = thrustModel->Update(omega);
        //std::cout << "[Thruster] thrustModel->Update(omega): thrust=" << out.first << " torque=" << out.second << std::endl;
        thrust = out.first;
        torque = out.second;

        // Account for handedness of the propeller
        if (!RH && thrustModel->getType() != ThrustModelType::FD)
            thrust = -thrust;
    
        if (applyForces_)
        {
            Vector3 thrustV(thrust, 0, 0);
            Vector3 torqueV(torque, 0, 0);
            attach->ApplyCentralForce(thrustTrans.getBasis() * thrustV);
            attach->ApplyTorque((thrustTrans.getOrigin() - solidTrans.getOrigin()).cross(thrustTrans.getBasis() * thrustV));
            attach->ApplyTorque(thrustTrans.getBasis() * torqueV);
        }
    }
    else
    {
        // 没有海洋环境时，仍然计算推力（使用当前密度设置）
        auto out = thrustModel->Update(omega);
        thrust = out.first;
        torque = out.second;

        if (!RH && thrustModel->getType() != ThrustModelType::FD)
            thrust = -thrust;
    }
}

std::vector<Renderable> Thruster::Render()
{
    Transform thrustTrans = Transform::getIdentity();
    if (attach != nullptr)
        thrustTrans = attach->getOTransform() * o2a;
    else
        LinkActuator::Render();

    // Rotate propeller
    thrustTrans *= Transform(Quaternion(0, 0, theta), Vector3(0, 0, 0));

    // Add renderable
    std::vector<Renderable> items(0);
    Renderable item;
    item.type = RenderableType::SOLID;
    item.materialName = propeller_->getMaterial().name;
    item.objectId = propeller_->getGraphicalObject();
    item.lookId = dm == DisplayMode::GRAPHICAL ? propeller_->getLook() : -1;
    item.model = glMatrixFromTransform(thrustTrans);
    items.push_back(item);

    item.type = RenderableType::ACTUATOR_LINES;
    item.points.push_back(glm::vec3(0, 0, 0));
    item.points.push_back(glm::vec3(0.1f * thrust, 0, 0));
    items.push_back(item);

    return items;
}

void Thruster::WatchdogTimeout()
{
    setSetpoint(Scalar(0));
}

} // namespace sf
