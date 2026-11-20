# Teleh4z PID 自动化调参交接文档

本文档用于让另一个 AI 或自动化调参代理快速接手 Teleh4z 空中旋翼仿真的 PID 调参工作。请优先阅读本文档，再运行 headless 仿真和解析 CSV。

## 1. 项目与目标

当前仓库路径：

```bash
/home/clj/stonefish_base
```

主要代码位置：

```text
Tests/Teleh4zTest/Teleh4zGroundTestManager.cpp
Tests/Teleh4zTest/Teleh4zGroundTestManager.h
Tests/Teleh4zTest/Teleh4zGroundTestApp.cpp
Tests/Teleh4zTest/main_ground.cpp
scripts/tune_teleh4z_altitude.py
```

当前目标：

1. 在 Teleh4z 机器人上完成空气四旋翼的全自由度 PID 调参。
2. 先让 `FULL_POSITION` 模式下高度、XY、yaw 都稳定且响应足够敏捷。
3. 后续会引入手柄控制，因此调参时需要兼顾稳定性和响应速度。

当前优先级：

```text
PID 自动化调参 > 手柄控制接入
```

## 2. 当前控制架构

当前已经实现了级联控制结构：

```text
高度目标 Z
  -> 高度 PID
  -> collective throttle

XY 世界坐标目标
  -> XY 位置外环 / XY 速度阻尼
  -> 期望 roll / pitch
  -> roll / pitch 姿态 PID
  -> rollOut / pitchOut

yaw heading 目标
  -> yaw 外环
  -> 目标 yaw rate
  -> yaw rate 内环
  -> yawOut

throttle + rollOut + pitchOut + yawOut
  -> X 型四旋翼混控
  -> 4 个 propeller setpoint
```

当前 XY 目标是世界坐标系：

```text
targetX / targetY = 仿真世界坐标中的目标点
```

这适合定点悬停、轨迹跟踪和滑条目标。后续引入手柄时，不建议直接推翻世界坐标 PID，而是应在手柄输入层做 body-frame 到 world-frame 的速度转换。

## 3. 控制模式

控制模式定义在 `Teleh4zGroundTestManager.h`：

```cpp
enum class FlightControlMode {
    ALT_ONLY = 0,
    ALT_ATTITUDE = 1,
    ALT_ATTITUDE_YAWRATE = 2,
    ALT_ATTITUDE_XY_DAMPING = 3,
    ALT_ATTITUDE_XY_YAW = 4,
    FULL_POSITION = 5
};
```

当前默认模式：

```text
ALT_ATTITUDE_XY_YAW
```

调参重点模式：

```text
FULL_POSITION
```

模式含义：

```text
ALT_ONLY:
  只控制高度。

ALT_ATTITUDE:
  高度 + roll/pitch 姿态保持。

ALT_ATTITUDE_YAWRATE:
  高度 + roll/pitch 姿态保持 + yaw rate damping。

ALT_ATTITUDE_XY_DAMPING:
  高度 + 姿态 + XY 速度阻尼/弱位置辅助。

ALT_ATTITUDE_XY_YAW:
  高度 + 姿态 + XY damping + yaw heading。

FULL_POSITION:
  高度 + XY 位置外环 + yaw heading。
```

## 4. 当前默认参数

当前默认参数在 `Teleh4zGroundTestManager.cpp` 和 `scripts/tune_teleh4z_altitude.py` 中应保持一致。

### 4.1 目标斜率与限幅

```text
altitudeTargetRate_ = 1.2
xyTargetRate_       = 0.50
yawTargetRateLimit_ = 0.35

maxTilt_            = 8 deg
maxAttitudeCmd_     = 0.15
maxYawRate_         = 0.35
maxYawCmd_          = 0.03

minSp_              = 0.0
maxSp_              = 30.0
hoverSetpoint_      = 9.0
```

说明：

- `minSp_=0` 保持不变，空气旋翼不反推。
- `maxTilt_=8 deg` 是当前为 XY 响应提高后采用的默认值。
- `maxAttitudeCmd_=0.15` 比较保守，避免姿态混控过度。

### 4.2 PID 默认值

```text
Altitude:
  pidAlt_      = PIDCtrl(45.0, 0.0, 15.0)

XY Position:
  pidPosX_     = PIDCtrl(0.16, 0.0, 0.0)
  pidPosY_     = PIDCtrl(0.16, 0.0, 0.0)

Roll/Pitch:
  pidRoll_     = PIDCtrl(6.0, 0.0, 3.0)
  pidPitch_    = PIDCtrl(6.0, 0.0, 3.0)

Yaw:
  pidYaw_      = PIDCtrl(0.55, 0.0, 0.0)
  pidYawRate_  = PIDCtrl(1.1, 0.0, 0.12)
```

### 4.3 XY damping 与弱位置辅助

```text
xyVelDampingX_ = 0.18
xyVelDampingY_ = 0.18
xyPosAssistX_  = 0.04
xyPosAssistY_  = 0.04
```

`FULL_POSITION` 下，XY 控制大致为：

```cpp
pitchCmdWorld = pidPosX_.step(xErr, dt) - xyVelDampingX_ * vx;
rollCmdWorld  = -pidPosY_.step(yErr, dt) + xyVelDampingY_ * vy;
```

`ALT_ATTITUDE_XY_YAW` 下，XY 控制大致为：

```cpp
pitchCmdWorld = -xyVelDampingX_ * vx + xyPosAssistX_ * xErr;
rollCmdWorld  =  xyVelDampingY_ * vy - xyPosAssistY_ * yErr;
```

然后会进行 yaw 补偿，把世界坐标修正量转换到当前机体姿态对应的 roll/pitch 命令。

## 5. 当前已知表现

### 5.1 高度

高度环目前表现稳定。

典型高度目标：

```text
target height = 0.5 m
实际稳定高度约 0.498 m
```

高度不是当前主要瓶颈，但需要在 XY/yaw 大动作下确认不出现明显波动。

### 5.2 yaw

yaw heading 已经有效。

已解决的问题：

- yaw 调整时不再导致 XY 快速跑飞。
- yaw 与 XY damping/position 已加入 yaw 补偿。

当前仍需关注：

- yaw 与 XY 同时大动作时，是否有较大耦合。
- yaw 调整速度不要过慢，但不能让 `yawOut` 长时间打满。

### 5.3 XY

当前 `FULL_POSITION` 下 XY 已可控制，响应比最初更快。

最近一次测试：

```text
target = (1.24, -0.36), height = 0.5, mode = FULL_POSITION

final position = (1.258, -0.330)
final XY error ~= 0.035 m
max horizontal speed ~= 0.509 m/s
max tilt ~= 2.73 deg
killed = 0
height ~= 0.498 m
```

带 yaw=90 deg 的大目标测试：

```text
target = (1.24, -0.36), yaw = 90 deg, height = 0.5, mode = FULL_POSITION

final position ~= (1.278, -0.376)
final XY error ~= 0.042 m
yaw error ~= -0.10 deg
max horizontal speed ~= 0.514 m/s
max tilt ~= 3.06 deg
killed = 0
```

当前问题：

- XY 有几厘米稳态误差。
- 响应仍是“位置保持型敏捷”，不是手柄模式下的快速速度控制。
- 姿态 `rollOut/pitchOut` 有时会短时间触及 `maxAttitudeCmd_`，但实际倾角仍较小。

## 6. 重要设计约束

请不要轻易改动以下内容，除非测试显示必须修改：

```text
minSp_ = 0
四旋翼旋向/混控符号
propeller thrust direction
modelEulerToRobotEuler 的 roll 映射
xyYawCompensation_ 的旋转方向
```

已知模型导入问题：

```text
模型 roll = ±180 deg 时，机器人实际是正置。
因此代码中把 model roll ±180 deg 映射为 robot roll 0 deg。
```

四旋翼旋向已经修正为 X 型对角同旋向：

```text
left front  = RH
left back   = LH
right front = LH
right back  = RH
```

不要随意恢复到前后同旋向，否则 yaw mixing 会变差。

## 7. 环境变量参数表

运行 headless 测试时可通过环境变量覆盖参数。

### 7.1 高度

```text
SF_ALT_KP
SF_ALT_KI
SF_ALT_KD
SF_HOVER_SETPOINT
SF_VERTICAL_DAMPING
SF_VERTICAL_DAMPING_BAND
SF_ALTITUDE_TARGET_RATE
```

当前默认：

```text
SF_ALT_KP=45.0
SF_ALT_KI=0.0
SF_ALT_KD=15.0
SF_HOVER_SETPOINT=9.0
SF_VERTICAL_DAMPING=14.0
SF_VERTICAL_DAMPING_BAND=0.30
SF_ALTITUDE_TARGET_RATE=1.2
```

### 7.2 XY

```text
SF_POS_X_KP
SF_POS_X_KI
SF_POS_X_KD
SF_POS_Y_KP
SF_POS_Y_KI
SF_POS_Y_KD
SF_XY_VEL_DAMPING_X
SF_XY_VEL_DAMPING_Y
SF_XY_POS_ASSIST_X
SF_XY_POS_ASSIST_Y
SF_XY_TARGET_RATE
SF_MAX_TILT_DEG
SF_XY_YAW_COMPENSATION
```

当前默认：

```text
SF_POS_X_KP=0.16
SF_POS_X_KI=0.0
SF_POS_X_KD=0.0
SF_POS_Y_KP=0.16
SF_POS_Y_KI=0.0
SF_POS_Y_KD=0.0
SF_XY_VEL_DAMPING_X=0.18
SF_XY_VEL_DAMPING_Y=0.18
SF_XY_POS_ASSIST_X=0.04
SF_XY_POS_ASSIST_Y=0.04
SF_XY_TARGET_RATE=0.50
SF_MAX_TILT_DEG=8.0
SF_XY_YAW_COMPENSATION=1
```

### 7.3 姿态

```text
SF_ROLL_KP
SF_ROLL_KI
SF_ROLL_KD
SF_PITCH_KP
SF_PITCH_KI
SF_PITCH_KD
SF_MAX_ATTITUDE_CMD
SF_ATTITUDE_DEADBAND_DEG
SF_ATTITUDE_OUTPUT_FILTER
```

当前默认：

```text
SF_ROLL_KP=6.0
SF_ROLL_KI=0.0
SF_ROLL_KD=3.0
SF_PITCH_KP=6.0
SF_PITCH_KI=0.0
SF_PITCH_KD=3.0
SF_MAX_ATTITUDE_CMD=0.15
SF_ATTITUDE_DEADBAND_DEG=0.10
SF_ATTITUDE_OUTPUT_FILTER=0.0
```

注意：

- 曾测试 `SF_ATTITUDE_OUTPUT_FILTER=0.35`，会让姿态响应变慢，并放大 yaw/XY 耦合，不建议作为默认。

### 7.4 Yaw

```text
SF_YAW_KP
SF_YAW_KI
SF_YAW_KD
SF_YAW_RATE_KP
SF_YAW_RATE_KI
SF_YAW_RATE_KD
SF_YAW_TARGET_RATE
SF_MAX_YAW_RATE
SF_MAX_YAW_CMD
```

当前默认：

```text
SF_YAW_KP=0.55
SF_YAW_KI=0.0
SF_YAW_KD=0.0
SF_YAW_RATE_KP=1.1
SF_YAW_RATE_KI=0.0
SF_YAW_RATE_KD=0.12
SF_YAW_TARGET_RATE=0.35
SF_MAX_YAW_RATE=0.35
SF_MAX_YAW_CMD=0.03
```

## 8. 编译命令

```bash
cmake --build build --target Teleh4zGroundTest -j2
```

如果只做环境变量调参，通常无需重新编译。

## 9. Headless 测试命令

### 9.1 基础悬停

```bash
SF_ALTITUDE_LOG=1 \
SF_ALTITUDE_LOG_PATH=/tmp/teleh4z_hover.csv \
build/Tests/Teleh4zGroundTest \
  --headless \
  --duration 12.0 \
  --target-height 0.5 \
  --control-mode FULL_POSITION
```

### 9.2 大 XY 目标

```bash
SF_ALTITUDE_LOG=1 \
SF_ALTITUDE_LOG_PATH=/tmp/teleh4z_xy_large.csv \
build/Tests/Teleh4zGroundTest \
  --headless \
  --duration 18.0 \
  --target-height 0.5 \
  --target-x 1.24 \
  --target-y -0.36 \
  --control-mode FULL_POSITION
```

### 9.3 大 XY 目标 + yaw 90 deg

```bash
SF_ALTITUDE_LOG=1 \
SF_ALTITUDE_LOG_PATH=/tmp/teleh4z_xy_large_yaw90.csv \
build/Tests/Teleh4zGroundTest \
  --headless \
  --duration 18.0 \
  --target-height 0.5 \
  --target-x 1.24 \
  --target-y -0.36 \
  --target-yaw-deg 90 \
  --control-mode FULL_POSITION
```

### 9.4 纯 yaw 测试

```bash
SF_ALTITUDE_LOG=1 \
SF_ALTITUDE_LOG_PATH=/tmp/teleh4z_yaw90.csv \
build/Tests/Teleh4zGroundTest \
  --headless \
  --duration 12.0 \
  --target-height 0.5 \
  --target-yaw-deg 90 \
  --control-mode ALT_ATTITUDE_XY_YAW
```

### 9.5 下降阶跃

```bash
SF_ALTITUDE_LOG=1 \
SF_ALTITUDE_LOG_PATH=/tmp/teleh4z_alt_down.csv \
SF_TARGET_STEP_TIME=6.0 \
SF_TARGET_STEP_HEIGHT=0.35 \
build/Tests/Teleh4zGroundTest \
  --headless \
  --duration 12.0 \
  --target-height 0.8 \
  --control-mode FULL_POSITION
```

### 9.6 上升大阶跃

```bash
SF_ALTITUDE_LOG=1 \
SF_ALTITUDE_LOG_PATH=/tmp/teleh4z_alt_up_large.csv \
SF_TARGET_STEP_TIME=6.0 \
SF_TARGET_STEP_HEIGHT=2.0 \
build/Tests/Teleh4zGroundTest \
  --headless \
  --duration 18.0 \
  --target-height 0.5 \
  --control-mode FULL_POSITION
```

## 10. CSV 日志字段

CSV 表头：

```text
time,mode,target_x,target_y,target_height,target_yaw,
x,y,z,height,vx,vy,vz,wx,wy,wz,
roll,pitch,yaw,alt_err,alt_out,throttle,roll_out,pitch_out,yaw_out,
prop0_sp,prop1_sp,prop2_sp,prop3_sp,tilt_angle,saturation,killed
```

单位说明：

```text
position: m
height: m
velocity: m/s
roll/pitch/yaw: rad
angular velocity: rad/s
tilt_angle: rad
target_yaw: rad
```

关键字段：

```text
height
x, y
target_x, target_y
vx, vy, vz
roll, pitch, yaw
wz
throttle
roll_out, pitch_out, yaw_out
prop0_sp ... prop3_sp
tilt_angle
saturation
killed
```

`killed=1` 表示触发保护，该组参数应视为失败。

## 11. 建议评分指标

每组测试至少统计：

```text
final XY error
max XY error
RMS XY error
settling time
max horizontal speed
height steady error
height overshoot
max tilt deg
roll/pitch RMS
yaw final error
yaw rate RMS
saturation ratio
killed flag
```

建议硬失败条件：

```text
killed > 0
max tilt > 30 deg
height error > 1.0 m
XY drift > 3.0 m
NaN / Inf
simulation crash
long saturation ratio > 0.25
```

建议目标：

```text
height steady error < 0.03 m
final XY error < 0.05 m
max tilt < 10 deg
yaw final error < 3 deg
no killed
no sustained saturation
```

对手柄前置调参，响应速度也很重要：

```text
large XY target max horizontal speed >= 0.5 m/s
large XY target settle time <= 4.0 s 到 0.15 m 误差带内
```

## 12. 自动调参脚本

已有脚本：

```bash
scripts/tune_teleh4z_altitude.py
```

可运行：

```bash
python3 scripts/tune_teleh4z_altitude.py \
  --mode xy_position \
  --duration 12.0 \
  --target-height 0.5 \
  --output-dir /tmp/teleh4z_xy_tune
```

或：

```bash
python3 scripts/tune_teleh4z_altitude.py \
  --mode full \
  --duration 12.0 \
  --target-height 0.5 \
  --output-dir /tmp/teleh4z_full_tune
```

注意：

- 当前脚本的 `xy_position/full` 内置阶跃较小，仅 `0.2 m`，可能不足以评估手柄前置响应。
- 建议另写或临时扩展批量脚本，加入 `target=(1.24,-0.36)` 和 `yaw=90 deg` 场景。
- 脚本当前评分函数可作为参考，但不要盲信单一 score。

## 13. 推荐调参顺序

请不要一次同时调所有参数。建议顺序：

### 13.1 固定高度环，先调 XY

模式：

```text
FULL_POSITION
```

主要参数：

```text
SF_POS_X_KP
SF_POS_Y_KP
SF_XY_VEL_DAMPING_X
SF_XY_VEL_DAMPING_Y
SF_XY_TARGET_RATE
SF_MAX_TILT_DEG
```

建议搜索范围：

```text
SF_POS_X_KP / SF_POS_Y_KP:
  0.12, 0.16, 0.20, 0.24

SF_XY_VEL_DAMPING_X / SF_XY_VEL_DAMPING_Y:
  0.14, 0.18, 0.22, 0.28

SF_XY_TARGET_RATE:
  0.35, 0.50, 0.65, 0.80

SF_MAX_TILT_DEG:
  6, 8, 10, 12
```

先保持：

```text
SF_POS_X_KI=0
SF_POS_Y_KI=0
SF_POS_X_KD=0
SF_POS_Y_KD=0
```

原因：

- 之前 XY 外环 D 项导致 derivative kick 和倾角保护。
- 积分项可能减少稳态误差，但会引入 windup 风险。
- 当前先用 P + velocity damping 更稳。

### 13.2 再调 yaw + XY 耦合

模式：

```text
FULL_POSITION
```

测试：

```text
target=(1.24,-0.36), yaw=90 deg
target=(0,0), yaw=90 deg
target=(0,0), yaw=0 deg from initial yaw near -180/180
```

主要参数：

```text
SF_YAW_KP
SF_YAW_RATE_KP
SF_YAW_RATE_KD
SF_YAW_TARGET_RATE
SF_MAX_YAW_RATE
SF_MAX_YAW_CMD
```

建议范围：

```text
SF_YAW_KP:
  0.45, 0.55, 0.70

SF_YAW_RATE_KP:
  0.9, 1.1, 1.3

SF_YAW_RATE_KD:
  0.08, 0.12, 0.18

SF_YAW_TARGET_RATE:
  0.25, 0.35, 0.45

SF_MAX_YAW_RATE:
  0.25, 0.35, 0.45

SF_MAX_YAW_CMD:
  0.02, 0.03, 0.04
```

注意：

- 过大的 yaw 权限会破坏 XY 和姿态余量。
- 以前 `maxYawRate=0.8` 和 `yawTargetRate=0.8` 会导致大 yaw 阶跃时 XY 跑飞。

### 13.3 最后复核高度

模式：

```text
FULL_POSITION
```

场景：

```text
0.5 m hover
0.5 -> 2.0 m
0.8 -> 0.35 m
XY 大动作时保持 0.5 m
XY + yaw 大动作时保持 0.5 m
```

主要参数：

```text
SF_ALT_KP
SF_ALT_KD
SF_VERTICAL_DAMPING
SF_VERTICAL_DAMPING_BAND
SF_HOVER_SETPOINT
SF_ALTITUDE_TARGET_RATE
```

建议不要优先改高度环，除非在 XY/yaw 大动作时高度波动明显。

## 14. 手柄控制前置要求

后续计划引入手柄控制。当前 PID 不与手柄冲突。

推荐未来结构：

```text
gamepad stick input
  -> body-frame velocity command
  -> yaw-based body-to-world transform
  -> update targetX/targetY or controlTargetX/controlTargetY
  -> current PID keeps stabilization and hold
```

手柄模式建议不要直接使用滑条式世界坐标目标，而应提供：

```text
右摇杆前后 -> body vx
右摇杆左右 -> body vy
左摇杆上下 -> target altitude rate
左摇杆左右 -> yaw rate
松杆 -> hold current position / altitude / yaw
```

因此 PID 调参时，最好让 `FULL_POSITION` 足够稳定，同时让 XY 响应速度不要太慢。

## 15. 输出要求

请自动调参代理最终输出：

```text
1. 推荐参数组合
2. 每组测试命令
3. 每个 CSV 的关键指标
4. 是否触发 killed / saturation / tilt risk
5. 为什么选择推荐组合
6. 推荐是否写入默认值
7. 是否需要进一步代码修改
```

不要只输出一个 score。请至少附上以下表格：

```text
case
params
final XY error
settling time
max horizontal speed
height steady error
max tilt
yaw final error
saturation
killed
csv path
```

## 16. 快速指标解析示例

可用以下 Python 片段解析单个 CSV：

```bash
python3 - <<'PY'
import csv, math

p = "/tmp/teleh4z_xy_large.csv"
rows = list(csv.DictReader(open(p)))
active = [r for r in rows if float(r["time"]) >= 3.0]
last = rows[-1]

wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi

ex = float(last["target_x"]) - float(last["x"])
ey = float(last["target_y"]) - float(last["y"])
xy_err = math.hypot(ex, ey)

max_vxy = max(math.hypot(float(r["vx"]), float(r["vy"])) for r in active)
max_tilt = max(math.degrees(float(r["tilt_angle"])) for r in active)
height = float(last["height"])
yaw_err = math.degrees(wrap(float(last["target_yaw"]) - float(last["yaw"])))
killed = max(float(r["killed"]) for r in rows)
saturation = sum(float(r["saturation"]) for r in active) / len(active)

print("final position:", float(last["x"]), float(last["y"]))
print("xy_err:", xy_err)
print("height:", height)
print("yaw_err_deg:", yaw_err)
print("max_vxy:", max_vxy)
print("max_tilt_deg:", max_tilt)
print("saturation_avg:", saturation)
print("killed:", killed)
PY
```

## 17. 当前建议的下一步

当前仓库已经增加闭环优化脚本：

```text
scripts/optimize_teleh4z_pid.py
```

它不再依赖 AI 每轮读取 CSV 后手动提出下一组参数，而是在脚本内部完成：

```text
生成候选参数
运行多场景 headless 仿真
解析 CSV 指标
计算综合评分
保留最优精英参数
围绕优胜区域收缩搜索范围
继续下一轮迭代
输出 best_so_far.json / top_results.json / iteration summary
```

推荐先从 XY 闭环调参开始：

```bash
python3 scripts/optimize_teleh4z_pid.py \
  --profile xy \
  --iterations 1 \
  --samples 1 \
  --max-scenarios 1 \
  --output-dir /tmp/teleh4z_pid_opt_smoke \
  --clean
```

完整 XY 优化：

```bash
python3 scripts/optimize_teleh4z_pid.py \
  --profile xy \
  --iterations 4 \
  --samples 18 \
  --top-k 5 \
  --jobs 1 \
  --output-dir /tmp/teleh4z_pid_opt_xy \
  --clean
```

如果机器性能允许，可以并行多个候选：

```bash
python3 scripts/optimize_teleh4z_pid.py \
  --profile full \
  --iterations 5 \
  --samples 24 \
  --top-k 6 \
  --jobs 2 \
  --output-dir /tmp/teleh4z_pid_opt_full \
  --clean
```

如果已有一个较好的结果，可以作为下一轮种子：

```bash
python3 scripts/optimize_teleh4z_pid.py \
  --profile full \
  --seed-params-json /tmp/teleh4z_pid_opt_xy/best_so_far.json \
  --iterations 4 \
  --samples 20 \
  --output-dir /tmp/teleh4z_pid_opt_refine \
  --clean
```

可选 profile：

```text
xy       只优化 XY 位置、速度阻尼、最大倾角、姿态混控余量
yaw      只优化 yaw angle / yaw rate 参数
altitude 只复核高度参数
full     联合优化 XY + yaw 的关键参数
```

调参输出重点看：

```text
/tmp/teleh4z_pid_opt_*/best_so_far.json
/tmp/teleh4z_pid_opt_*/top_results.json
/tmp/teleh4z_pid_opt_*/iteration_XX_summary.csv
```

建议先做 `FULL_POSITION` 的 XY 调参：

```text
固定高度参数
固定 yaw 参数
扫描 XY kp / velocity damping / target rate / max tilt
```

推荐第一批候选：

```text
SF_POS_X_KP=0.16, SF_POS_Y_KP=0.16, SF_XY_VEL_DAMPING_X=0.18, SF_XY_VEL_DAMPING_Y=0.18, SF_XY_TARGET_RATE=0.50, SF_MAX_TILT_DEG=8

SF_POS_X_KP=0.20, SF_POS_Y_KP=0.20, SF_XY_VEL_DAMPING_X=0.22, SF_XY_VEL_DAMPING_Y=0.22, SF_XY_TARGET_RATE=0.65, SF_MAX_TILT_DEG=10

SF_POS_X_KP=0.24, SF_POS_Y_KP=0.24, SF_XY_VEL_DAMPING_X=0.28, SF_XY_VEL_DAMPING_Y=0.28, SF_XY_TARGET_RATE=0.80, SF_MAX_TILT_DEG=12
```

请重点观察：

```text
是否明显更快
是否过冲
是否形成 XY 振荡
是否导致 yaw 漂移
是否导致高度波动
是否出现 roll/pitch 输出长期打满
```

如需进一步消除几厘米稳态误差，可在 P + velocity damping 稳定后，尝试极小积分：

```text
SF_POS_X_KI=0.002, 0.005, 0.01
SF_POS_Y_KI=0.002, 0.005, 0.01
```

但请务必检查 windup、过冲和松杆/目标变化后的恢复情况。
