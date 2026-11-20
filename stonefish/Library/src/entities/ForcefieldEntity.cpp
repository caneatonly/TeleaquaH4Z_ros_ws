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
//  ForcefieldEntity.cpp
//
//
//  Created by Patryk Cieslak on 1/3/13.
//  Copyright (c) 2017-2020 Patryk Cieslak. All rights reserved.
//

#include "entities/ForcefieldEntity.h"

#include "core/SimulationManager.h"
#include "graphics/OpenGLContent.h"

namespace sf
{

/**
 * 构造函数：创建一个力场实体
 * @param uniqueName 实体的唯一名称
 */
ForcefieldEntity::ForcefieldEntity(std::string uniqueName) : Entity(uniqueName)
{
    // 创建一个用于感知碰撞的幽灵对象
    ghost = new btPairCachingGhostObject();
    // 设置幽灵对象为无碰撞响应（仅检测重叠，不产生物理响应）
    ghost->setCollisionFlags(btCollisionObject::CF_NO_CONTACT_RESPONSE);
}

/**
 * 析构函数：清理动态分配的资源
 */
ForcefieldEntity::~ForcefieldEntity()
{
    // ghost 由基类或场景管理器释放，无需此处处理
}

/**
 * 获取实体类型
 * @return 返回枚举值 EntityType::FORCEFIELD
 */
EntityType ForcefieldEntity::getType() const
{
    return EntityType::FORCEFIELD;
}

/**
 * 获取幽灵碰撞对象
 * @return 返回 btPairCachingGhostObject 指针
 */
btPairCachingGhostObject* ForcefieldEntity::getGhost()
{
    return ghost;
}

/**
 * 将力场实体添加到仿真环境
 * @param sm 仿真管理器指针
 */
void ForcefieldEntity::AddToSimulation(SimulationManager* sm)
{
    // 添加幽灵对象到物理世界，使用特定碰撞掩码
    sm->getDynamicsWorld()->addCollisionObject(
        ghost,
        MASK_GHOST,    // 幽灵对象碰撞组
        MASK_DYNAMIC   // 与动态物体发生碰撞检测
    );
}

/**
 * 渲染接口：力场实体不产生可渲染对象
 * @return 空的渲染列表
 */
std::vector<Renderable> ForcefieldEntity::Render()
{
    return std::vector<Renderable>(0);
}

/**
 * 获取轴对齐包围盒AABB此处返回无效范围
 * @param min 输出最小角点
 * @param max 输出最大角点
 */
void ForcefieldEntity::getAABB(Vector3& min, Vector3& max)
{
    // 设置为极大值和极小值，以表示无固定包围盒
    min.setValue(BT_LARGE_FLOAT, BT_LARGE_FLOAT, BT_LARGE_FLOAT);
    max.setValue(-BT_LARGE_FLOAT, -BT_LARGE_FLOAT, -BT_LARGE_FLOAT);
}

}  // namespace sf
