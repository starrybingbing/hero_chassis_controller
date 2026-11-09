# hero_classis_controller (feature branch)

四麦克纳姆轮底盘的速度控制器，以 ros_control 插件形式被 controller_manager 加载，
把 `/cmd_vel` 上的车体三自由度速度解算成四个轮子的目标转速，再由每轮独立的 PID
闭环输出力矩（effort）给 Gazebo。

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

## 依赖

| 依赖 | 用途 |
| --- | --- |
| roscpp | 节点、参数服务器、日志 |
| pluginlib | 把控制器导出为插件 |
| controller_interface | Controller 基类 |
| hardware_interface | EffortJointInterface 与 JointHandle |
| control_toolbox | PID 实现 |
| geometry_msgs | Twist 消息 |
| gazebo_ros_control | 运行时提供 controller_manager 与关节接口 |

`package.xml` 需声明上述依赖，`CMakeLists.txt` 需 `find_package` 对应包，
并在 `catkin_package` 的 `CATKIN_DEPENDS` 中列出。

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

## 运行

```bash
roslaunch hero_chassis_controller hero_chassis_controller.launch
```

确认控制器已加载并处于 running 状态：

```bash
rosservice call /controller_manager/list_controllers
```

发送速度指令（另开终端）：

```bash
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.5}}'
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {y: 0.5}}'
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{angular: {z: 1.0}}'
```

## 话题

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| /cmd_vel | geometry_msgs/Twist | 订阅 | linear.x 前进 m/s；linear.y 左移 m/s；angular.z 逆时针 rad/s |

## 参数

以下均为控制器私有参数，写在 `config/hero_chassis_controller.yaml` 的控制器命名空间下。

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| joints | list | 无（必填） | 四个轮子的 joint 名，顺序必须为 左前 右前 左后 右后 |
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
├── config/
│   └── hero_chassis_controller.yaml    控制器参数与 PID 增益
├── include/
│   └── hero_chassis_controller/
│       └── hero_chassis_controller.h   类声明
├── src/
│   └── hero_chassis_controller.cpp     逆运动学与 PID 实现
├── launch/
│   └── hero_chassis_controller.launch  加载控制器
└── hero_chassis_controller_plugins.xml 插件导出描述
```
