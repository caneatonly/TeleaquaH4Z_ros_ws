1. btDiscreteDynamicsWorld 是 Bullet 引擎中用于管理和推进“刚体动力学”仿真的核心类，它把碰撞检测、连续碰撞、约束求解、重力、积分与同步等步骤串联起来，形成一个完整的、可配置的物理仿真管线。用户只需将刚体和约束添加进这个“世界”中，然后调用 stepSimulation()，就能获得符合真实物理行为的运动。
	碰撞检测与连续碰撞检测（CCD）
	    调用 createPredictiveContacts 与 performDiscreteCollisionDetection()，检测物体间的接触和可能的穿透。
	    在高速运动时，通过凸体扫掠（convex sweep）方法预判并限制“穿透”距离。
	岛（Island）划分与约束排序
	    使用 btSimulationIslandManager 将相互作用的刚体分成“岛”（islands），以便局部求解。
	    对关节和碰撞约束按照岛 ID 排序，保证每个岛内部的约束能正确、高效地批量处理。
	约束求解
	    在 solveConstraints() 中，调用底层的 btConstraintSolver（如 btSequentialImpulseConstraintSolver）来解决接触反冲、关节限制、马达驱动等约束。
	    支持可配置的最小批量大小、陀螺效应、拘束迭代次数等。
	运动积分与同步
	    integrateTransforms() 根据求解结果和连续碰撞检测，更新各刚体的变换（位置/旋转）。
	    synchronizeMotionStates() 将物理变换写回用户的 btMotionState，以便渲染或游戏逻辑使用。
	重力与阻尼
	    applyGravity() 对所有非静态、非休眠刚体施加重力。
	    刚体内部根据线性和角阻尼自动衰减速度。
	管理生命周期
	    构造／析构时分配并释放约束求解器、岛管理器等核心组件。
	    提供添加／移除刚体、碰撞物、约束（addRigidBody、addConstraint 等）和动作（addAction）的接口。
	调试绘制
	    debugDrawWorld() 和 debugDrawConstraint() 支持在调试模式下以线框、法线、约束可视化等方式呈现物理世界状态。
	序列化
	    提供将世界状态（刚体、约束、碰撞清单等）写入二进制流的能力，以便保存／加载仿真场景。
	    
	    
	    
2. btRigidBody.cpp 是 Bullet 物理引擎中“刚体”这一概念的具体实现文件，它的主要职责包括：
    质量与惯性计算
        存储和管理刚体的质量（mass）、中心质心位置、以及根据所附碰撞形状计算得到的惯性张量（local inertia）。
    运动状态（MotionState）同步
        通过 btMotionState 接口，将物理仿真中的局部／世界变换（位置与旋转）同步到用户的渲染或游戏对象上，并在每步仿真开始时从外部世界状态读取初始变换。
    动力学积分
        管理当前的线性速度（linear velocity）、角速度（angular velocity）、受力（force）和受力矩（torque），并在每次子步仿真里由上层世界（btDiscreteDynamicsWorld）调用 		predictIntegratedTransform、applyDamping、proceedToTransform 等函数更新刚体的运动状态。
    碰撞属性与过滤
        设置和查询碰撞标志（collision flags，例如是否为静态、运动学或是否忽略碰撞响应），以及指定碰撞分组和掩码，用于在宽相阶段进行过滤。
    激活／休眠管理
        根据受力和速度情况，自动将刚体置为“休眠”（sleeping）状态以节省计算，或在受力后“唤醒”以继续参与仿真。
    接口暴露
        提供添加线性力（applyCentralForce）、力矩（applyTorque）、冲量（applyImpulse）等接口，让用户可以在仿真中动态施加各种作用。
    与约束系统配合
        持有自身的 btRigidBodyConstructionInfo，并在加入世界后自动纳入约束求解流程，支持铰链、点对点、滑动等多种约束类型。
        
        
        
 3.btSimulationIslandManagerMt.cpp 是 Bullet 引擎中多线程“仿真岛管理器”（Simulation Island Manager）的实现文件。仿真岛（Simulation Island）指的是通过碰撞或约束互相连接的一组刚体——它们只在彼此之间有交互，可以作为一个“子系统”独立地并行求解。这个文件的主要作用包括：
    并行岛划分
        在宽相和窄相碰撞检测之后，它扫描所有的碰撞对和关节，使用并行算法（如并行的并查集/Union-Find）将刚体分配到各自的岛中。
        通过多线程加速“岛 ID”标签的传播和合并，提升大场景下岛划分的性能。
    岛内数据组织
        为每个岛维护一组体（bodies）、接触流形（manifolds）、约束（constraints）的索引或指针列表。
        这些列表随后用于并行地分发到各个求解线程。
    并行回调接口
        提供线程安全的回调机制，让上层的 InplaceSolverIslandCallback 或类似组件，可以在每个岛上并行调用求解函数（solveGroup）。
        确保每个线程仅操作自己岛内的数据，避免锁竞争。
    与主 world 协作
        与 btDiscreteDynamicsWorldMt 或其他多线程世界类配合使用，从世界调度器接收碰撞和约束信息，然后快速完成岛划分并触发并行求解。
