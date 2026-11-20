MovingEntity.cpp

    定义了一个通用的“可运动实体”基类。
    管理刚体（Bullet RigidBody）、材质（Material）、外观（lookId）和可选的海洋粒子效果。
    提供设置线性／角加速度、显示模式、外观切换等接口，适合作为所有动态物体的共同父类。

ForcefieldEntity.cpp

    实现了一种“力场实体”——本质上是一个不产生物理响应的幽灵碰撞体（Ghost Object）。
    可用于检测与动态物体的重叠（比如触发器、区域效应），但不会对它们施加阻挡或反作用力。

FeatherstoneEntity.cpp

    基于 Bullet 的 btMultiBody，实现 Featherstone 算法的多体刚体链（articulated rigid-body）。
    支持添加 Revolute／Prismatic／Fixed 关节、限位、马达、自碰撞开关等，适合机器人、机械臂、骨骼系统等多关节系统的仿真。

AnimatedEntity.cpp

    定义了“动画实体”，其运动由预先计算好的轨迹（Trajectory）驱动，而非受物理力直接影响。
    可选带碰撞体（球、圆柱、盒子或自定义凸包）用于检测，与图形系统（OpenGL）集成，用于展示按动画轨迹运动的物体。
