# hero_chassis_controller

四麦克纳姆轮底盘的速度控制器，以 ros_control 插件形式被 `controller_manager` 加载。
把 `/cmd_vel` 上的车体三自由度速度解算成四个轮子的目标转速，再由每轮独立的 PID
闭环输出力矩（effort）。

## 功能

- 订阅 `/cmd_vel`，取 `linear.x` / `linear.y` / `angular.z` 三个分量
- 逆运动学解算：车体速度 → 四轮角速度
- 每轮独立 PID（`control_toolbox::Pid`），输入为转速误差，输出为力矩
- 力矩限幅 `max_command`，防止启动瞬间力矩过大把车掀翻
- `use_cmd_vel=false` 时退回四轮固定转速，用于单轮与机械方向调试

## 逆运动学

设轮半径 `r`，`k = half_base + half_track`，四轮顺序为 左前 / 右前 / 左后 / 右后。

| 轮子 | 目标角速度 |
| --- | --- |
| 左前 | (vx - vy - k·wz) / r |
| 右前 | (vx + vy + k·wz) / r |
| 左后 | (vx + vy - k·wz) / r |
| 右后 | (vx - vy + k·wz) / r |

## 编译依赖

| 依赖 | 用途 |
| --- | --- |
| roscpp | 节点、参数服务器、日志 |
| pluginlib | 把控制器导出为插件 |
| controller_interface | Controller 基类 |
| hardware_interface | EffortJointInterface 与 JointHandle |
| control_toolbox | PID 实现 |
| geometry_msgs | Twist 消息 |
| nav_msgs | Odometry 消息 |
| dynamic_reconfigure | 运行时改参数 |
| tf | 坐标系 |

本控制器**不依赖** `rm_hw`、`rm_gazebo`、`rm_description`。
它只使用 `hardware_interface` 提供的抽象接口，因此同一份编译产物
既能在 Gazebo 仿真中使用，也能在实车上使用。

## 运行环境要求

以下不是编译依赖，只在运行时需要，因此不写进 `package.xml`：

- 仿真：`gazebo_ros_control`（由 Gazebo 启动时加载，提供 `controller_manager`）
- 实车：`rm_hw`（打开 CAN 总线，创建 `RmRobotHW`，提供 `controller_manager`）

## 编译

```bash
cd /DX_ros_ws
catkin build hero_chassis_controller
source devel/setup.bash
```

本工作空间由 catkin_tools 初始化，`build/` 与 `devel/` 采用 catkin_tools 的布局，
不使用 `catkin_make`，两者混用会互相覆盖缓存。

编译成功后可验证包已被索引：

```bash
rospack find hero_chassis_controller
```

## 仿真运行

一条命令同时起 Gazebo 和控制器：

```bash
roslaunch hero_chassis_controller run_simulation_and_controller.launch
```

该 launch 做的事：

1. include `rm_description/launch/hero.launch`，加载 URDF 并启动 Gazebo
2. 加载 `config/controllers.yaml`
3. 用 `controller_manager/spawner` 加载 `hero_chassis_controller` 与 `joint_state_controller`

确认控制器已加载并处于 running 状态：

```bash
rosservice call /controller_manager/list_controllers
```

## 实车运行

分两个终端，**先起硬件，再加载控制器**：

```bash
# 终端 1：起硬件接口（打开 CAN，创建 RmRobotHW）
roslaunch rm_hw rm_hw.launch
```

```bash
# 终端 2：加载控制器
roslaunch hero_chassis_controller load_controller.launch config:=controllers_real.yaml
```

`load_controller.launch` 只做"往已在运行的 controller_manager 里塞控制器"这一件事，
文件里没有任何硬件配置，所以仿真和实车共用同一个文件。

仿真与实车的区别只在 URDF：

- `use_simulation:=true` → URDF 内含 `<gazebo><plugin filename="libgazebo_ros_control.so">`，由 Gazebo 充当硬件
- `use_simulation:=false` → 该段不生成，由 `rm_hw` 的 `RmRobotHW` 充当硬件

两种情况下控制器看到的都是 `EffortJointInterface`，代码无需改动。

## PID 调参

四个轮子各自独立一组 PID，参数在 `config/controllers.yaml` 的对应关节命名空间下。

调参顺序建议：

1. 先只留 `p`，`i`、`d` 置 0，从小往大加，直到轮子能跟上目标转速且不持续振荡
2. 加入 `i` 消除稳态误差，`i_clamp` 限制积分累积，防止长时间偏差后积分饱和
3. 最后加少量 `d` 抑制超调，`d` 过大会放大编码器噪声

参数含义：

| 参数 | 说明 |
| --- | --- |
| p | 比例增益：误差越大输出越大 |
| i | 积分增益：消除稳态误差 |
| d | 微分增益：抑制超调，对噪声敏感 |
| i_clamp | 积分项限幅，正负对称 |

记录曲线建议用 PlotJuggler 订阅 `/hero_chassis_controller/...` 下的状态话题，
对比目标转速与实际转速。

## 话题

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| /cmd_vel | geometry_msgs/Twist | 订阅 | linear.x 前进 m/s；linear.y 左移 m/s；angular.z 逆时针 rad/s |

## 参数

以下均为控制器私有参数，写在 `config/controllers.yaml` 的
`controller/hero_chassis_controller/` 命名空间下。

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| joints | list | 无（必填） | 四个轮子的 joint 名，顺序为 左前 右前 左后 右后 |
| max_command | double | 20.0 | 单轮力矩限幅，N·m |
| wheel_radius | double | 0.07625 | 轮子半径，m |
| half_base | double | 0.2 | 半轴距（车体中心到前后轴），m |
| half_track | double | 0.2 | 半轮距（车体中心到左右轮），m |
| use_cmd_vel | bool | true | false 时忽略 /cmd_vel，四轮锁定在 test_velocity |
| test_velocity | double | 5.0 | use_cmd_vel=false 时的固定转速，rad/s |
| 各轮 p / i / d | double | 无（必填） | 该轮的 PID 增益，按 joint 名分组 |
| 各轮 i_clamp | double | 0.0 | 积分项限幅，正负对称 |

## 目录结构

```text
hero_chassis_controller/
├── CMakeLists.txt
├── package.xml
├── README.md
├── cfg/
│   └── HeroChassisController.cfg        动态参数定义
├── config/
│   └── controllers.yaml                 控制器参数与 PID 增益
├── doc/
│   └── requirement.md                   任务要求
├── include/
│   └── hero_chassis_controller/
│       └── hero_chassis_controller.h    类声明
├── launch/
│   ├── load_controller.launch           仅加载控制器（仿真/实车通用）
│   └── run_simulation_and_controller.launch  仿真一键启动
├── src/
│   └── hero_chassis_controller.cpp      逆运动学与 PID 实现
└── hero_chassis_controller_plugins.xml  插件导出描述
```
