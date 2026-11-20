actuators/
    作用：封装“执行器”逻辑——也就是那些能对物理或机械系统施加力、扭矩、速度指令的组件。
    典型内容：电机模型（PID 控制、电流/力矩限制）、液压缸模拟、舵机／步进马达接口、运动指令队列等。

comms/
    作用：处理通信相关的功能，用于在分布式仿真、多机器人系统或 GUI 监控界面之间传输数据。
    典型内容：网络套接字包装（TCP/UDP）、消息序列化（JSON/Protocol Buffers）、发布/订阅（Publish/Subscribe）框架、遥测（telemetry）协议等。

core/
    作用：整个库的“骨架”层，负责构建和管理仿真应用的主循环，协调物理、渲染、输入、日志等各部分。
    典型内容：SimulationApp / GraphicalSimulationApp（应用入口）、SimulationManager（物理世界步进、实体注册）、全局配置、场景加载、定时器、生命周期管理。

entities/
    作用：定义“仿真世界中的对象”——从静态几何体到多关节机器人、粒子系统、触发器、动画物体都在这里。
    典型内容：StaticEntity、MovingEntity、FeatherstoneEntity、ForcefieldEntity、AnimatedEntity 等；每个类都实现了物理初始化、渲染描述、生命周期接口。

graphics/
    作用：渲染管线和资源管理——把实体的状态转换为具体的 OpenGL/Vulkan/DirectX 绘制命令。
    典型内容：OpenGLPipeline（帧缓冲、着色器管理）、OpenGLContent（Mesh/Texture/Shader 加载和缓存）、Renderable 定义、调试可视化（坐标系、法线、关节坐标）。

joints/
    作用：关节模型封装——提供 Revolute（铰链）、Prismatic（滑动）、Fixed（固定）、通用 6 自由度、弹簧关节等接口，并管理它们在 Bullet 中的创建和求解。
    典型内容：关节参数结构、关节限制和马达控制、关节反馈（力/扭矩读取）、关节工厂或注册管理。

sensors/
    作用：虚拟传感器抽象——在仿真中模拟各种传感器（位置、速度、加速度、力/扭矩、相机、深度、激光雷达等），并统一数据采集接口。
    典型内容：IMUSensor、ForceTorqueSensor、CameraSensor、LidarSensor 等；数据噪声模型、采样周期、时延仿真、回调或消息发布。

utils/
    作用：通用工具集，供全库复用的小组件和辅助函数。
    典型内容：文件系统遍历、路径处理、日志打印、时间戳／性能计时器、字符串／配置解析、随机数助手、错误断言宏。
