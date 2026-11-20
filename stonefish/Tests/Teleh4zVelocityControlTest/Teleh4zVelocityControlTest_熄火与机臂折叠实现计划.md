# Teleh4zVelocityControlTest 熄火开关与机臂折叠实现计划

## 目标

在 `Tests/Teleh4zVelocityControlTest` 仿真中增加两个手柄控制功能：

1. 熄火开关：按下指定手柄按键后，四个旋翼立即停止旋转；再次按下可尝试重新解锁。
2. 机臂折叠/展开开关：按下指定手柄按键后切换左右旋翼支架的折叠状态；只有在熄火后才允许折叠或展开。

推荐使用真实多体关节方案：把当前固定的左右机臂关节改成 revolute joint，并使用 `sf::Servo` 控制角度。这样旋翼会随机臂真实运动，而不是只做显示层动画。

## 涉及文件

- `Tests/Teleh4zVelocityControlTest/Teleh4zVelocityControlTestManager.h`
- `Tests/Teleh4zVelocityControlTest/Teleh4zVelocityControlTestManager.cpp`
- `Tests/Teleh4zVelocityControlTest/Teleh4zVelocityControlTestApp.h`
- `Tests/Teleh4zVelocityControlTest/Teleh4zVelocityControlTestApp.cpp`

可参考：

- `Tests/Teleh4zGamepadControlTest/Teleh4zGamepadControlTestManager.cpp`
- 其中已有 `DefineRevoluteJoint()`、`sf::Servo`、`AddJointActuator()` 的机臂实现。

## 当前代码事实

1. `Teleh4zVelocityControlTestApp::ProcessInputs()` 已经读取 SDL joystick 的 axes 和 buttons。
2. 速度命令通过 `manager_->setVelocityCommand(...)` 发给 manager。
3. 四个旋翼最终通过 `Teleh4zVelocityControlTestManager::applyMix(...)` 调用 `setSetpoint()`。
4. Manager 里已有 `isKilled_`，现在主要用于倾角保护。
5. 当前左右机臂是固定关节：

```cpp
robot_->DefineFixedJoint("arm_left_fixed_joint", ...);
robot_->DefineFixedJoint("arm_right_fixed_joint", ...);
```

6. 当前注释说明机臂模型角度含义：

- `0 rad`：folded
- `M_PI_2`：deployed

## 手柄按键约定

先使用 SDL button index，便于调试：

- Button 4：熄火/解锁切换，通常对应 LB/L1。
- Button 5：折叠/展开切换，通常对应 RB/R1。

如果实际手柄映射不同，可后续通过 HUD 中的 `Buttons:` 监视行调整。

## Manager 层新增状态与接口

在 `Teleh4zVelocityControlTestManager.h` 中加入：

```cpp
#include <actuators/Servo.h>
```

新增 public 方法：

```cpp
void setManualKill(bool killed);
void toggleManualKill();
bool isKilled() const;

bool requestArmFoldToggle();
bool areArmsFolded() const;
bool isArmMotionAllowed() const;
```

新增 private 成员：

```cpp
bool manualKilled_;
bool tiltKilled_;

bool armsFolded_;
bool armFoldTargetFolded_;

sf::Servo* armLeftServo_;
sf::Servo* armRightServo_;

sf::Scalar motorEnableRequestTime_;

static constexpr sf::Scalar ARM_FOLDED_ANGLE = 0.0;
static constexpr sf::Scalar ARM_DEPLOYED_ANGLE = M_PI_2;
```

建议把原来的 `isKilled_` 拆成：

- `manualKilled_`：手柄熄火。
- `tiltKilled_`：倾角保护熄火。
- `isKilled()` 返回 `manualKilled_ || tiltKilled_`。

如果希望减少改动，也可以暂时保留 `isKilled_`，但至少需要新增 `manualKilled_`，避免手动熄火和倾角保护日志混在一起。

## Manager 初始化

构造函数中初始化：

```cpp
, manualKilled_(false)
, tiltKilled_(false)
, armsFolded_(false)
, armFoldTargetFolded_(false)
, armLeftServo_(nullptr)
, armRightServo_(nullptr)
, motorEnableRequestTime_(0.0)
```

`BuildScenario()` 开头重置：

```cpp
manualKilled_ = false;
tiltKilled_ = false;
armsFolded_ = false;
armFoldTargetFolded_ = false;
motorEnableRequestTime_ = simulationTime_;
```

## 机臂关节改造

在 `BuildScenario()` 中，把当前两个 `DefineFixedJoint()` 改成 `DefineRevoluteJoint()`。

参考实现：

```cpp
robot_->DefineRevoluteJoint(
    "arm_left_joint",
    "base_link", "arm_left_link",
    sf::Transform(sf::IQ(), sf::Vector3(0.0219, 0.0445, 0.0705)),
    sf::Vector3(1.0, 0.0, 0.0),
    std::make_pair(0.0, M_PI_2)
);

robot_->DefineRevoluteJoint(
    "arm_right_joint",
    "base_link", "arm_right_link",
    sf::Transform(sf::IQ(), sf::Vector3(0.0219, -0.0445, 0.0705)),
    sf::Vector3(-1.0, 0.0, 0.0),
    std::make_pair(0.0, M_PI_2)
);
```

在 `robot_->BuildKinematicStructure();` 后新增：

```cpp
armLeftServo_ = new sf::Servo("arm_left_servo", 0.5, 0.5, 10.0);
armRightServo_ = new sf::Servo("arm_right_servo", 0.5, 0.5, 10.0);

robot_->AddJointActuator(armLeftServo_, "arm_left_joint");
robot_->AddJointActuator(armRightServo_, "arm_right_joint");

armLeftServo_->setDesiredPosition(ARM_DEPLOYED_ANGLE);
armRightServo_->setDesiredPosition(ARM_DEPLOYED_ANGLE);
```

旋翼仍然挂在 `arm_left_link` 和 `arm_right_link` 上，原则上不需要改 `AddLinkActuator()`。

## 熄火逻辑

新增实现：

```cpp
bool Teleh4zVelocityControlTestManager::isKilled() const
{
    return manualKilled_ || tiltKilled_;
}

void Teleh4zVelocityControlTestManager::toggleManualKill()
{
    setManualKill(!manualKilled_);
}

void Teleh4zVelocityControlTestManager::setManualKill(bool killed)
{
    if (manualKilled_ == killed) return;

    if (!killed && armsFolded_) {
        std::cout << "[CTRL] Cannot arm: arms are folded" << std::endl;
        return;
    }

    manualKilled_ = killed;
    if (manualKilled_) {
        applyMix(0, 0, 0, 0);
        setVelocityCommand(0, 0, 0, 0);
        motorEnabled_ = false;
        pidAlt_.reset();
        pidPosX_.reset();
        pidPosY_.reset();
        pidRoll_.reset();
        pidPitch_.reset();
        pidYaw_.reset();
        pidYawRate_.reset();
        std::cout << "[CTRL] MANUAL KILL: motors off" << std::endl;
    } else {
        motorEnabled_ = false;
        motorEnableRequestTime_ = simulationTime_;
        std::cout << "[CTRL] MANUAL ARM: startup delay restarted" << std::endl;
    }
}
```

建议不要为了重新延时启动而重置 `simulationTime_`，因为这会影响 autotest 和日志时间。使用 `motorEnableRequestTime_` 更稳妥。

延时启动判断从：

```cpp
if (simulationTime_ >= startupDelay_) {
```

改成：

```cpp
if (simulationTime_ - motorEnableRequestTime_ >= startupDelay_) {
```

## SimulationStepCompleted 修改

将当前倾角保护早退逻辑：

```cpp
if (isKilled_) {
    applyMix(0, 0, 0, 0);
    if (stepCounter_ % 100 == 0) {
        std::cout << "[CTRL] KILLED (Tilt Protection)" << std::endl;
    }
    stepCounter_++;
    return;
}
```

改成：

```cpp
if (isKilled()) {
    applyMix(0, 0, 0, 0);
    setVelocityCommand(0, 0, 0, 0);
    if (stepCounter_ % 100 == 0) {
        std::cout << "[CTRL] KILLED ("
                  << (tiltKilled_ ? "Tilt Protection" : "Manual Kill")
                  << ")" << std::endl;
    }
    stepCounter_++;
    return;
}
```

倾角触发处从：

```cpp
isKilled_ = true;
```

改成：

```cpp
tiltKilled_ = true;
```

倾角保护触发后不建议通过普通手柄解锁自动恢复。`setManualKill(false)` 只解除 `manualKilled_`，不解除 `tiltKilled_`。

## 折叠/展开逻辑

新增：

```cpp
bool Teleh4zVelocityControlTestManager::isArmMotionAllowed() const
{
    return isKilled() && !motorEnabled_;
}

bool Teleh4zVelocityControlTestManager::areArmsFolded() const
{
    return armsFolded_;
}

bool Teleh4zVelocityControlTestManager::requestArmFoldToggle()
{
    if (!isArmMotionAllowed()) {
        std::cout << "[ARM] Fold toggle rejected: motors must be killed first" << std::endl;
        return false;
    }

    armFoldTargetFolded_ = !armFoldTargetFolded_;
    armsFolded_ = armFoldTargetFolded_;

    const sf::Scalar target = armsFolded_ ? ARM_FOLDED_ANGLE : ARM_DEPLOYED_ANGLE;

    if (armLeftServo_) {
        armLeftServo_->setDesiredPosition(target);
    }
    if (armRightServo_) {
        armRightServo_->setDesiredPosition(target);
    }

    std::cout << "[ARM] Arms " << (armsFolded_ ? "FOLDED" : "DEPLOYED") << std::endl;
    return true;
}
```

强烈建议加安全规则：机臂 folded 时禁止解除熄火，必须先展开再解锁。

## App 层按键边沿检测

在 `Teleh4zVelocityControlTestApp.h` 新增：

```cpp
std::array<bool, 12> previousGamepadButtons_;
```

构造函数初始化：

```cpp
, previousGamepadButtons_{}
```

在 `ProcessInputs()` 读取按钮后，做 rising edge 检测：

```cpp
constexpr int KILL_BUTTON = 4;
constexpr int FOLD_BUTTON = 5;

auto pressedThisFrame = [this](int button) {
    return button >= 0
        && button < static_cast<int>(gamepadButtons_.size())
        && gamepadButtons_[button]
        && !previousGamepadButtons_[button];
};

if (pressedThisFrame(KILL_BUTTON)) {
    manager_->toggleManualKill();
}

if (pressedThisFrame(FOLD_BUTTON)) {
    manager_->requestArmFoldToggle();
}

previousGamepadButtons_ = gamepadButtons_;
```

断开手柄时也要清空：

```cpp
previousGamepadButtons_.fill(false);
```

建议把按键检测放在读取完 buttons 之后、处理速度命令之前。

即使 `gamepadControlEnabled_ == false`，也建议仍允许熄火按钮生效；折叠按钮是否生效可按需求决定。安全上，熄火按钮应始终生效，只要手柄连接即可。

## HUD 显示

在 `DoHUD()` 的 `GAMEPAD MONITOR` 面板里增加：

```cpp
std::snprintf(buf, sizeof(buf), "Kill: %s", manager_->isKilled() ? "ON" : "OFF");
getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
gamepadTop += 16.f;

std::snprintf(buf, sizeof(buf), "Arms: %s", manager_->areArmsFolded() ? "FOLDED" : "DEPLOYED");
getGUI()->DoLabel(gamepadLeft, gamepadTop, buf);
gamepadTop += 16.f;
```

如果面板高度不够，把：

```cpp
getGUI()->DoPanel(gamepadLeft - 10.f, gamepadTop, 185.f, 205.f);
```

高度加到约 `245.f`。

## 验收标准

1. 启动仿真后，默认机臂展开，旋翼可正常延时启动。
2. 按 Button 4 后：
   - 四个旋翼 setpoint 立即为 0。
   - HUD 显示 `Kill: ON`。
   - 控制循环不再输出推进力。
3. 熄火状态下按 Button 5：
   - 机臂切到 folded。
   - 再按一次切回 deployed。
   - HUD 状态同步变化。
4. 未熄火时按 Button 5：
   - 不折叠。
   - 控制台打印 rejected 信息。
5. 机臂 folded 时尝试解除熄火：
   - 推荐拒绝解锁。
   - 控制台提示先展开机臂。
6. 倾角保护触发后：
   - 旋翼仍然停转。
   - 不应被普通手动解锁绕过，除非另行设计 reset 流程。

## 构建验证

执行项目现有构建命令，至少确认 `Teleh4zVelocityControlTest` 能编译通过。若没有单独 target，则编译整个 Tests 或主工程。

重点检查：

- `sf::Servo` include 是否正确。
- `M_PI_2` 是否可用；若不可用，用 `sf::Scalar(M_PI / 2.0)`。
- `DefineRevoluteJoint()` 参数是否和当前 Stonefish API 匹配。
- `AddJointActuator()` 是否需要在 `BuildKinematicStructure()` 之后调用，参考 `Teleh4zGamepadControlTest`。
- 改用 `isKilled()` 后，所有旧的 `isKilled_` 访问是否已同步替换。
