<!--
 * @Author: JohnJeep
 * @Date: 2026-03-09 19:03:37
 * @LastEditors: JohnJeep
 * @LastEditTime: 2026-12-29 08:55:37
 * @Description: ROS2 messages, service, action and custom interfaces Usage
 * Copyright (c) 2026 by John Jeep, All Rights Reserved.
-->

- [1. Introduction](#1-introduction)
- [2. Msgs Interfaces](#2-msgs-interfaces)
- [3. References](#3-references)


# 1. Introduction

在 ROS 2 中，消息（Messages）、服务（Services）和动作（Actions）是节点之间通信的基本机制。

ROS 2 提供了丰富的标准消息类型，同时也支持用户定义自定义消息、服务和动作接口，以满足特定应用需求。

在 ROS 2 生态中，.msg 文件（以及 .srv、.action）使用简化的接口定义语言（IDL: interface definition language）来描述数据结构。支持的数据类型主要分为基础类型、数组与有界类型、以及复合（嵌套）类型三大类。[About ROS 2 interfaces](https://docs.ros.org/en/dashing/Concepts/About-ROS-Interfaces.html)

查当前环境已安装的所有 interfaces 定义
```bash
# 查看系统中所有可用的接口（包含 msg、srv、action）
ros2 interface list

# 只查看某个包（如 sensor_msgs）下的所有接口
ros2 interface package sensor_msgs

# 查看某个具体消息的字段定义（最常用）
ros2 interface show sensor_msgs/msg/LaserScan
```


# 2. Msgs Interfaces

标准消息类型
- std_msgs: 基础包装类型（Int32、String、Header 等）[ROS2 Design](https://design.ros2.org/articles/interface_definition.html)
- sensor_msgs: 传感器数据（Image、PointCloud2、LaserScan、Imu）;
- geometry_msgs: 位姿、速度、点、四元数（Pose、Twist、Point）;
- nav_msgs: 导航与地图（Odometry、OccupancyGrid、Path）;
- action_msgs: `.action` 接口的底层依赖包。它提供了类似但更现代化的消息与服务：
  - action_msgs/msg/GoalInfo（使用 UUID 标识目标，替代了旧的 GoalID）
  - action_msgs/msg/GoalStatus / GoalStatusArray（状态机更精简标准）
  - action_msgs/srv/CancelGoal（标准的取消目标服务）


在工程中使用`std_msgs`的典型场景和示例：
1. **导入消息类型**：在编写节点时，首先需要导入所需的`std_msgs`消息类型。
2. **发布消息**：创建一个发布者，用于发布某种`std_msgs`类型的消息。
3. **订阅消息**：创建一个订阅者，接收并处理某种`std_msgs`类型的消息。
4. **自定义消息组合**：在自定义消息中，可以使用`std_msgs`中的基本类型作为组成部分。


自定义消息类型



# 3. References

- Interface definition using .msg / .srv / .action files: https://design.ros2.org/articles/legacy_interface_definition.html
- About ROS 2 interfaces: https://docs.ros.org/en/jazzy/Concepts/Basic/About-Interfaces.html
- Interfaces (topics, services, actions): https://docs.ros.org/en/jazzy/Concepts/Basic/Interfaces-Topics-Services-Actions.html
- common_interfaces: https://github.com/ros2/common_interfaces
- rcl_interfaces: https://github.com/ros2/rcl_interfaces
- std_msgs: https://docs.ros.org/en/humble/p/std_msgs/
- control_msgs: https://github.com/ros-controls/control_msgs
