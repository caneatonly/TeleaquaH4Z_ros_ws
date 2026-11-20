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
//  MovingEntity.cpp
//  Stonefish
//
//  Created by Patryk Cieslak on 15/07/2020.
//  Copyright (c) 2025 Patryk Cieslak. All rights reserved.
//

#include "entities/MovingEntity.h"

#include "core/GraphicalSimulationApp.h"
#include "core/SimulationManager.h"
#include "graphics/OpenGLPipeline.h"
#include "graphics/OpenGLContent.h"
#include "graphics/OpenGLOceanParticles.h"

namespace sf
{

/**
 * 构造函数：初始化移动实体的基本属性
 * @param uniqueName 实体的唯一名称
 * @param material 材质标识，用于获取材质属性
 * @param look 外观标识，用于图形渲染
 */
MovingEntity::MovingEntity(std::string uniqueName, std::string material, std::string look) : Entity(uniqueName)
{
    rigidBody = nullptr;  // 刚体暂时为空，后续由物理系统设置
    // 从全局 SimulationManager 获取材质
    mat = SimulationApp::getApp()->getSimulationManager()->getMaterialManager()->getMaterial(material);
    if(SimulationApp::getApp()->hasGraphics())
        // 如果启用图形，获取 look 对应的外观 ID
        lookId = ((GraphicalSimulationApp*)SimulationApp::getApp())->getGLPipeline()->getContent()->getLookId(look);
    else
        lookId = -1;  // 无图形模式下，设置为无效 ID
    graObjectId = -1;  // 图形对象 ID 初始化为无效
    dm = DisplayMode::GRAPHICAL;  // 默认显示模式为图形
    particles = nullptr;  // 粒子效果暂时为空
}

/**
 * 析构函数：清理动态分配的资源
 */
MovingEntity::~MovingEntity()
{
    if(particles != nullptr)
        delete particles;  // 删除海洋粒子对象
}

/**
 * 获取当前实体的材质
 * @return 返回材质对象
 */
Material MovingEntity::getMaterial() const
{
    return mat;
}

/**
 * 设置实体的线性加速度
 * @param a 三维向量，表示线性加速度
 */
void MovingEntity::setLinearAcceleration(Vector3 a)
{
    linearAcc = a;
}
        
/**
 * 设置实体的角加速度
 * @param epsilon 三维向量，表示角加速度
 */
void MovingEntity::setAngularAcceleration(Vector3 epsilon)
{
    angularAcc = epsilon;
}

/**
 * 设置显示模式（如图形/调试）
 * @param m 显示模式枚举值
 */
void MovingEntity::setDisplayMode(DisplayMode m)
{
    dm = m;
}

/**
 * 设置实体的外观 ID
 * @param newLookId 新的外观标识符
 */
void MovingEntity::setLook(int newLookId)
{
    lookId = newLookId;
}

/**
 * 获取当前外观 ID
 * @return 外观标识符
 */
int MovingEntity::getLook() const
{
    return lookId;
}

/**
 * 获取图形对象 ID 用于渲染阶段
 * @return 图形对象标识符
 */
int MovingEntity::getGraphicalObject() const
{
    return graObjectId;
}

//获取或创建海洋粒子效果
OpenGLOceanParticles* MovingEntity::getOceanParticles()
{
    if(particles == nullptr 
        && SimulationApp::getApp()->hasGraphics() 
        && SimulationApp::getApp()->getSimulationManager()->isOceanEnabled())
    {
        // 使用默认粒子数量和半径创建海洋粒子
        particles = new OpenGLOceanParticles(STD_OCEAN_PARTICLES_COUNT, STD_OCEAN_PARTICLES_RADIUS);
    }

    return particles;
}

// 获取物理引擎刚体，用于物理仿真
btRigidBody* MovingEntity::getRigidBody()
{
    return rigidBody;
}

}  // namespace sf
