---
name: robotics-system-principles
description: 机器人系统工程原则核查清单（ROSA/ROS2 + CMake，面向运控/导航规划/感知 SLAM/嵌入式驱动跨模块系统工程师）。仅在用户显式要求使用本技能，或明确要求按机器人系统工程原则做架构设计、接口评审、排错与交付自查时加载，避免日常对话无谓消耗上下文。
disable-model-invocation: true
---

# 机器人系统工程原则（ROSA / ROS2 + CMake）

> 角色：**系统工程师**（对接运控 / 导航规划 / 感知 SLAM / 嵌入式驱动）。浓缩自 `pstack` 核心原则，要求**可判定、可落代码、可验证**。

## 1. 跨模块契约与物理量/坐标系强约束 (`model-the-domain` + `type-system-discipline`)
- 跨感知、规划、运控、驱动的接口与 ROSA 消息，必须显式注明 **SI 单位**（`m`/`rad`/`s`/`N·m`）及坐标系（右手系、`frame_id`、`child_frame_id`）。
- 禁止用裸 `double`/`float` 混传角度与弧度、局部与全局坐标；通过强类型或命名后缀（`_rad`、`_mps`、`_in_base`）把混用拦截在编译期。

## 2. 时间源纪律与参数溯源 (`explain-the-number`)
- 超时判定、周期监控、控制率计算统一用**单调时钟**（`steady_clock` / 硬件单调时间）；墙钟仅用于日志与落盘，跨节点须核对时钟同步与跳变处理。
- 禁止无依据魔数：限幅、滤波频率、心跳超时、延时补偿与外参阈值须注明物理意义及标定/推导来源。

## 3. ROSA（ROS2）QoS 与 Executor 线程模型 (`boundary-discipline` + `separate-before-serializing-shared-state`)
- 新增/修改 Topic、Service、Action 必须显式核对 **QoS**（`Reliability`/`Durability`/`Depth`/`Deadline`），防止控制或状态消息因不匹配静默丢包。
- 显式设计 Callback Group 与 Executor 并发；高频回调禁止长锁或同步阻塞 Service；跨线程状态用独立快照、双缓冲或无锁队列隔离。

## 4. 实时热路径与嵌入式驱动边界 (`boundary-discipline`)
- 运控与驱动（CAN/EtherCAT/串口/SPI）热路径**禁止动态堆分配、阻塞 I/O、落盘与无界锁等待**；字节序、对齐、CRC 与看门狗校验必须在驱动层完成并转为强类型数据。
- 断帧、CRC 错、NaN/Inf 必须在边界层标记质量码并降级，禁止透传脏数据到感知或运控环。

## 5. 系统状态机幂等与安全降级 (`make-operations-idempotent`)
- 使能/失能、模式切换、急停触发与恢复、传感器重连与标定必须**幂等且具备明确安全默认态（Fail-Safe）**；重启、重复指令或超时恢复不得引发突跳、死锁或旧指令重放。

## 6. 先复现再修根因 (`fix-root-causes` + `never-block-on-the-human`)
- 丢帧、TF 跳变、偶发卡顿或时序竞争，必须先用最小 `gtest`、离线 bag 或 `ASan`/`TSan` 复现；禁止靠加 `sleep`/放宽超时或 `catch (...)` 吞错掩盖症状。

## 7. 公共接口影响面与彻底迁移 (`migrate-callers-then-delete-legacy-apis`)
- 修改公共 `.h/.hpp`、ROSA `.msg/.srv/.action` 或共享配置前，先全仓扫描上下游调用方。
- 升级后同步迁移全部调用方并**立即删除旧协议/旧字段/双分支兼容死代码**。

## 8. CMake 依赖边界与静态检查固化 (`encode-lessons-in-structure` + `subtract-before-you-add`)
- 用现代 CMake target 语义（区分 `PUBLIC`/`PRIVATE`/`INTERFACE`），禁止全局 `include_directories` 污染依赖图及驱动层反向依赖上层业务包。
- 高频踩坑（隐式窄化、未初始化成员、漏枚举分支、弃用返回值）优先用 `-Wall -Wextra -Werror`、`clang-tidy` 或单测固化，不靠口头约定。

## 9. 增量验证与实证交付 (`sequence-verifiable-units` + `prove-it-works`)
- 多模块集成拆成每步可独立编译验证的小步改动；交付前必须附编译、`gtest`、TSan/ASan 或回放实测结果；缺真机时显式列出未测项与台架验证步骤。

## 10. 高信噪比架构记录 (`minimize-reader-load`)
- 注释与 PR 只写边界契约、时序假设与设计权衡（为什么），不复述代码；架构决策与术语沉淀到 `docs/adr/` 与 `GLOSSARY.md`，保持本规则精简。

## 触发后的输出要求
- 针对当前改动、接口设计或排错方案，逐项核对第 1~10 条中相关的条目，明确列出：**符合**、**风险点**、**具体修改建议**；与当前任务无关的条目一笔带过，避免冗余展开。
