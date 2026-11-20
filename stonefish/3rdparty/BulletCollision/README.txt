BroadphaseCollision（粗相碰撞）
    作用：在仿真世界里会有成百上千个物体，如果每对物体都去做精确碰撞检测，开销会非常大。Broadphase 阶段就是用来快速筛选出“可能相撞”的物体对（potential pairs）。
    典型算法：动态 AABB 树（Dynamic AABB Tree）、Sweep-and-Prune、格子（Uniform Grid）等。
    Bullet 实现：btBroadphaseInterface 及其派生类（btDbvtBroadphase、btAxisSweep3、btSimpleBroadphase 等）会维护各刚体的包围盒（AABB），并高效检测出哪些包围盒有重叠，交给后续窄相进一步精确检测。

CollisionShapes（碰撞形状）
    作用：定义所有可用于碰撞检测的几何形状，包括基本几何体（球体、盒体、圆柱、胶囊）、凸包（Convex Hull）、网格（Triangle Mesh）、高度场（Heightfield）等。
    Bullet 实现：一系列继承自 btCollisionShape 的类，比如 btSphereShape、btBoxShape、btConvexHullShape、btBvhTriangleMeshShape 等。每个形状类都提供计算其 AABB、支持点查询、顶点访问等接口，供窄相算法使用。

CollisionDispatch（碰撞分发）
    作用：在粗相筛选出一对可能相撞的对象后，需要根据它们各自的形状类型，选择合适的精确检测算法。这个“分发”工作由 CollisionDispatch 负责。
    Bullet 实现：btCollisionDispatcher 会维护一个 “形状类型对 → 窄相算法” 的映射表（collision algorithm create func），当接到一对碰撞对象时，查表实例化对应的 btCollisionAlgorithm（如 GJK+EPA、球-球算法、盒-盒算法），然后调用它来生成联系点（contact manifold）。

NarrowPhaseCollision（窄相碰撞）

    作用：对粗相阶段筛出的每对候选物体，进行精确的几何检测，计算它们的最近距离或碰撞点、法线、穿透深度等信息。
    Bullet 实现：在 BulletCollision/NarrowPhaseCollision 目录下，你会看到实现 GJK（Gilbert–Johnson–Keerthi 最近点算法）、EPA（Expanding Polytope Algorithm）、Persistent Manifold（持久接触点缓存）、ConvexCast（凸体扫掠测试）等核心类。这些算法直接使用 CollisionShapes 提供的数据，逐对生成 btManifoldPoint，最后交给 ConstraintSolver 去解决物理反弹。
