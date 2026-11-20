# Tests/CMakeLists.txt

# 假设 DATA_DIR_PATH 的定义保持不变
  add_definitions(-DDATA_DIR_PATH=\"${CMAKE_CURRENT_SOURCE_DIR}/Data/\")

# 定义一个变量，指向核心库 target 名。如果你已有 Stonefish_test 作为核心库 target，可直接用它，不必再定义变量
set(CORE_LIB Stonefish_test)  # 如果你现有库 target 叫 Stonefish_test，就改为 Stonefish_test

# 如果 CORE_LIB target 已经在它的 CMakeLists 中做了 target_include_directories(... PUBLIC include)，下面 link 即可继承 include
# 否则需要在这里显式加 include 目录
# target_include_directories(<test target> PRIVATE ${CMAKE_SOURCE_DIR}/Library/include)

# 需要 ROS2 依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)

# ConsoleTest
add_executable(ConsoleTest
    ConsoleTest/main.cpp
    ConsoleTest/ConsoleTestApp.cpp
    ConsoleTest/ConsoleTestManager.cpp
)
target_link_libraries(ConsoleTest PRIVATE ${CORE_LIB})
# 如果 ConsoleTest 也需要 ROS2，可同理添加 rclcpp::rclcpp 等

# CameraTest
add_executable(CameraTest
    CameraTest/main.cpp
    CameraTest/CameraTestManager.cpp
)
target_link_libraries(CameraTest PRIVATE ${CORE_LIB})

# FallingTest
add_executable(FallingTest
    FallingTest/main.cpp
    FallingTest/FallingTestApp.cpp
    FallingTest/FallingTestManager.cpp
)
target_link_libraries(FallingTest PRIVATE ${CORE_LIB})

# FloatingTest
add_executable(FloatingTest
    FloatingTest/main.cpp
    FloatingTest/FloatingTestManager.cpp
)
target_link_libraries(FloatingTest PRIVATE ${CORE_LIB})

# FlyingTest
add_executable(FlyingTest
    FlyingTest/main.cpp
    FlyingTest/FlyingTestManager.cpp
)
ament_target_dependencies(FlyingTest
    rclcpp
    geometry_msgs
    std_msgs
)
target_link_libraries(FlyingTest  ${CORE_LIB})

# JointsTest
add_executable(JointsTest
    JointsTest/main.cpp
    JointsTest/JointsTestManager.cpp
    JointsTest/JointsTestApp.cpp
)
target_link_libraries(JointsTest PRIVATE ${CORE_LIB})


# UnderwaterTest
add_executable(UnderwaterTest
    UnderwaterTest/main.cpp
    UnderwaterTest/UnderwaterTestApp.cpp
    UnderwaterTest/UnderwaterTestManager.cpp
)
target_link_libraries(UnderwaterTest PRIVATE ${CORE_LIB})


add_executable(FluidDynamicsTest
    FluidDynamicsTest/main.cpp
    FluidDynamicsTest/FluidDynamicsTestApp.cpp
    FluidDynamicsTest/FluidDynamicsTestManager.cpp
)
ament_target_dependencies(FluidDynamicsTest
    rclcpp
    geometry_msgs
    rosidl_typesupport_cpp
)
target_link_libraries(FluidDynamicsTest
    ${CORE_LIB}
)

install(TARGETS FluidDynamicsTest
    DESTINATION lib/${PROJECT_NAME}
)

# LearningTest
add_executable(LearningTest
    LearningTest/main.cpp
    LearningTest/LearningTestManager.cpp
)
target_link_libraries(LearningTest PRIVATE ${CORE_LIB})

# Teleh4zTest - Water-Air Cross-Domain Robot Test
add_executable(Teleh4zTest
    Teleh4zTest/main.cpp
    Teleh4zTest/Teleh4zTestManager.cpp
)
ament_target_dependencies(Teleh4zTest
    rclcpp
    geometry_msgs
    std_msgs
)
target_link_libraries(Teleh4zTest ${CORE_LIB})

# Teleh4zGroundTest - Simple Ground Test Demo (no ocean)
add_executable(Teleh4zGroundTest
    Teleh4zTest/main_ground.cpp
    Teleh4zTest/Teleh4zGroundTestApp.cpp
    Teleh4zTest/Teleh4zGroundTestManager.cpp
)
target_link_libraries(Teleh4zGroundTest ${CORE_LIB})

# Teleh4zVelocityControlTest - velocity-command flight control experiment
add_executable(Teleh4zVelocityControlTest
    Teleh4zVelocityControlTest/main.cpp
    Teleh4zVelocityControlTest/Teleh4zVelocityControlTestApp.cpp
    Teleh4zVelocityControlTest/Teleh4zVelocityControlTestManager.cpp
)
target_link_libraries(Teleh4zVelocityControlTest ${CORE_LIB})
set_target_properties(Teleh4zVelocityControlTest PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:${CORE_LIB}>"
)

# Teleh4zOceanVelocityControlTest - sea-surface gamepad deployment and takeoff
add_executable(Teleh4zOceanVelocityControlTest
    Teleh4zOceanVelocityControlTest/main.cpp
    Teleh4zOceanVelocityControlTest/Teleh4zOceanVelocityControlTestApp.cpp
    Teleh4zOceanVelocityControlTest/Teleh4zOceanVelocityControlTestManager.cpp
)
target_link_libraries(Teleh4zOceanVelocityControlTest ${CORE_LIB})
set_target_properties(Teleh4zOceanVelocityControlTest PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:${CORE_LIB}>"
)

# Teleh4zZAxisCrossDomainTest - scripted underwater hold, surface crossing, and air hover
add_executable(Teleh4zZAxisCrossDomainTest
    Teleh4zZAxisCrossDomainTest/main.cpp
    Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestApp.cpp
    Teleh4zZAxisCrossDomainTest/Teleh4zZAxisCrossDomainTestManager.cpp
)
target_link_libraries(Teleh4zZAxisCrossDomainTest ${CORE_LIB})
set_target_properties(Teleh4zZAxisCrossDomainTest PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:${CORE_LIB}>"
)

# Teleh4zAirPropellerCalibrationTest - deterministic 24 V air-propeller map checks
add_executable(Teleh4zAirPropellerCalibrationTest
    Teleh4zAirPropellerCalibrationTest/main.cpp
)
target_link_libraries(Teleh4zAirPropellerCalibrationTest ${CORE_LIB})
set_target_properties(Teleh4zAirPropellerCalibrationTest PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:${CORE_LIB}>"
)

# Teleh4zStaticFreeSurfaceTest - controller-free quasi-static Z sweep
add_executable(Teleh4zStaticFreeSurfaceTest
    Teleh4zStaticFreeSurfaceTest/main.cpp
    Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestApp.cpp
    Teleh4zStaticFreeSurfaceTest/Teleh4zStaticFreeSurfaceTestManager.cpp
)
target_link_libraries(Teleh4zStaticFreeSurfaceTest ${CORE_LIB})
set_target_properties(Teleh4zStaticFreeSurfaceTest PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:${CORE_LIB}>"
)

# Teleh4zZAxisOpenLoopThrustTest - controller-free Z-only constant-thrust emergence
add_executable(Teleh4zZAxisOpenLoopThrustTest
    Teleh4zZAxisOpenLoopThrustTest/main.cpp
    Teleh4zZAxisOpenLoopThrustTest/Teleh4zZAxisOpenLoopThrustTestApp.cpp
    Teleh4zZAxisOpenLoopThrustTest/Teleh4zZAxisOpenLoopThrustTestManager.cpp
)
target_link_libraries(Teleh4zZAxisOpenLoopThrustTest ${CORE_LIB})
set_target_properties(Teleh4zZAxisOpenLoopThrustTest PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:${CORE_LIB}>"
)

# Teleh4zZAxisCrossDomainReverseTest - scripted air hover, surface crossing down, and underwater hold
add_executable(Teleh4zZAxisCrossDomainReverseTest
    Teleh4zZAxisCrossDomainReverseTest/main.cpp
    Teleh4zZAxisCrossDomainReverseTest/Teleh4zZAxisCrossDomainReverseTestApp.cpp
    Teleh4zZAxisCrossDomainReverseTest/Teleh4zZAxisCrossDomainReverseTestManager.cpp
)
target_link_libraries(Teleh4zZAxisCrossDomainReverseTest ${CORE_LIB})
set_target_properties(Teleh4zZAxisCrossDomainReverseTest PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:${CORE_LIB}>"
)

# Teleh4zDynamicsValidation - Free-Floating Dynamics Validation Experiment
add_executable(Teleh4zDynamicsValidation
    Teleh4zDynamicsValidation/main.cpp
    Teleh4zDynamicsValidation/DynamicsValidationTestManager.cpp
    Teleh4zDynamicsValidation/DynamicsLogger.cpp
)
target_link_libraries(Teleh4zDynamicsValidation ${CORE_LIB})
set_target_properties(Teleh4zDynamicsValidation PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:${CORE_LIB}>"
)

# Teleh4zGamepadControlTest - Interactive Xbox gamepad control demo
add_executable(Teleh4zGamepadControlTest
    Teleh4zGamepadControlTest/main.cpp
    Teleh4zGamepadControlTest/Teleh4zGamepadControlTestApp.cpp
    Teleh4zGamepadControlTest/Teleh4zGamepadControlTestManager.cpp
    common/GamepadCommandMapper.cpp
)
target_link_libraries(Teleh4zGamepadControlTest ${CORE_LIB})
set_target_properties(Teleh4zGamepadControlTest PROPERTIES
    BUILD_RPATH "$<TARGET_FILE_DIR:${CORE_LIB}>"
)
