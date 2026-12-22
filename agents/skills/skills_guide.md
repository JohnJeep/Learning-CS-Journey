# Gemini & Claude Code 已安装 Skill 速查手册（C++ + Linux + 机器人团队开发）

## 一、双环境概览与调用方式

### 1. 目录映射（单份维护，双端共用）

| 环境 | 项目级 Skill 目录 | 用户全局目录 | 调用方式 | 特殊机制支持 |
|---|---|---|---|---|
| **Claude Code** | `/home/ubt/workspace/.claude/skills/`（27 个，软链指向 `.agents/skills/`） | `~/.claude/skills/`（含 `strict-cherry-pick`） | 对话框输入 `/skill-name ...` | 原生支持 `disable-model-invocation: true` 与 `PreToolUse` Hook |
| **Gemini（Antigravity / Gemini CLI）** | `/home/ubt/workspace/.agents/skills/`（27 个源目录，与 Claude Code 共用） | `~/.agents/skills/`（含 `strict-cherry-pick` 等） | 支持 `/` 的客户端直接输入 `/skill-name ...`；通用写法为 `请使用 <skill-name> skill，...` | 通过显式点名或语义匹配加载 `SKILL.md` |

### 2. 环境兼容性与触发方式说明

- **环境兼容性**：28 个 skill 中 **27 个为 Gemini + Claude Code 双环境通用**；仅 `git-guardrails-claude-code` 为 **仅 Claude Code**（依赖 Claude Code 原生 `PreToolUse` Hook；Gemini 环境下请改用本地 git `pre-push`/`pre-commit` hook 或远端分支保护规则）。
- **触发方式**（以 `SKILL.md` frontmatter 为准）：
  - **仅手动触发**（26 个，配置了 `disable-model-invocation: true`）：Claude Code 下不会自动加载，需显式输入 `/skill-name`；在 Gemini 中同样建议显式点名调用，确保精准命中。
  - **自动 + 手动触发**（2 个：项目级 `tdd` 为 `false`，全局 `strict-cherry-pick` 未限制）：Gemini 与 Claude Code 均可根据上下文自动选用，或显式调用。

---

## 二、按研发场景分类的完整 Skill 速查与实战提示词（共 28 个）

> **双环境提示词复用说明**：下方提示词默认以 `/skill-name` 开头（Claude Code 及支持斜杠命令的 Gemini 客户端可直接使用）；如果在普通 Gemini 对话中斜杠命令未触发，只需把开头的 `/skill-name` 替换为 `请使用 skill-name skill，` 即可原样复用。

### 1. 需求对齐、架构设计与领域建模（8 个）

| 命令名 | 范围 | 适用环境 | 触发方式 | 核心作用 | 典型机器人 C++ 团队场景 |
|---|---|---|---|---|---|
| `/grill-with-docs` | 项目级 | 双环境通用 | 仅手动 | 深度反问式对齐方案，并在过程中同步沉淀 `GLOSSARY.md`（领域术语表）和 ADR（架构决策记录） | 新功能/大重构启动前，与跨模块队友拉齐边界条件，顺手统一运控/导航/感知术语 |
| `/grilling` | 项目级 | 双环境通用 | 仅手动 | 针对计划、决策或想法持续追问，直至所有设计分支收敛明确 | 临时想改某个调度策略或状态转换，写代码前先让 AI 帮自己压测逻辑漏洞 |
| `/domain-modeling` | 项目级 | 双环境通用 | 仅手动 | 构建和打磨项目领域模型，校验术语一致性并维护 `GLOSSARY.md` 与 ADR | 多人协作中出现同一概念多种命名（如任务/动作/子目标混用），需要统一代码与文档语言 |
| `/architect` | 项目级 | 双环境通用 | 仅手动 | 先把函数签名、类型定义和模块边界落定，再逐步填充实现并保持接口约束 | C++ 跨头文件、跨模块改 API 时，防止 AI 边写边改接口导致调用方大面积返工 |
| `/codebase-design` | 项目级 | 双环境通用 | 仅手动 | 提供「深模块、小接口、清晰接缝、通过公共接口可测」的统一设计准则 | 拆分庞大 C++ 控制节点或驱动封装时，避免被 AI 拆成过度碎片的薄包装类 |
| `/improve-codebase-architecture` | 项目级 | 双环境通用 | 仅手动 | 扫描代码库寻找模块深化与重构机会，生成可视化 HTML 报告并逐项确认 | 定期偿还技术债、评估某个老旧模块（如 `action_client` 或状态管理层）的重构切入点 |
| `/robotics-system-principles` | 项目级 | 双环境通用 | 仅手动（仅在显式调用时加载） | 面向 ROSA/ROS2 + CMake 的机器人系统工程原则核查清单（运控/导航/感知/嵌入式跨模块） | 显式要求按机器人系统工程原则评审架构、接口、实时性、线程模型与交付自查 |
| `/to-questionnaire` | 项目级 | 双环境通用 | 仅手动 | 把当前无法独立拍板的待决项整理成结构化 Markdown 问卷 | 需要等硬件、算法或产品同学拍板接口定义/参数阈值时，发一份清晰异步问卷 |

#### 实战案例与提示词

1. **`/grill-with-docs`**
   - **典型案例**：为 `control_center` 增加远程遥操作（remote teleop）与本地导航的抢占/急停仲裁机制前，先对齐断连超时、急停优先级、心跳恢复等边界条件，并同步落盘 `GLOSSARY.md` 与 ADR。
   - **对应提示词**：
     ```text
     /grill-with-docs 我们准备在 control_center 中新增远程遥操作与本地自主导航的仲裁模块。先不要写代码，逐个分支追问我关于抢占优先级、断连超时回退、急停状态锁定的边界条件，把达成的核心决策写成 ADR，并同步补充/更新项目 GLOSSARY.md 里的术语定义。
     ```

2. **`/grilling`**
   - **典型案例**：准备改造行为树节点 `ae_bt_worker` 的异步任务取消与重试策略，写代码前先让 AI 对设计方案做一轮高压反问，防止漏掉重入或并发回调场景。
   - **对应提示词**：
     ```text
     /grilling 我计划把 ae_bt_worker 里的任务取消改成异步非阻塞回调，并在超时后自动重试一次。请你扮演严苛的评审者持续追问我，直到把状态迁移、回调重入和资源释放的所有分支都盘清楚。
     ```

3. **`/domain-modeling`**
   - **典型案例**：团队在代码与文档中混用 `Task`、`Action`、`Mission`、`Goal`，导致跨模块沟通歧义，需要统一领域词汇并记录术语边界。
   - **对应提示词**：
     ```text
     /domain-modeling 梳理 control_center 和 ae_master 中关于 Task、Action、Mission、Goal 的使用现状，指出概念重叠或命名冲突的地方，和我确认后更新 GLOSSARY.md，并为关键边界补充一条 ADR。
     ```

4. **`/architect`**
   - **典型案例**：重构 C++ `ActionClient` 跨模块调用接口，先对比两种头文件接口、错误码/回调类型和模块边界设计，确定后再进入编码。
   - **对应提示词**：
     ```text
     /architect 我要重构 ActionClient 对外暴露的状态回调与取消接口（涉及 control_center 和 ae_bt_worker 的调用）。先追踪所有受影响的调用方和边界，给出两套不同的 C++ 类型签名与模块边界方案对比，等我拍板后再开始写实现。
     ```

5. **`/codebase-design`**
   - **典型案例**：整理 `mqtt_client` 与业务调度层耦合过重的代码，需要按「深模块 + 清晰接缝（seam）」原则重新切分接口，便于后续注入 mock 做单元测试。
   - **对应提示词**：
     ```text
     /codebase-design 请用深模块和 seam 的设计准则评审 mqtt_client 当前对上层暴露的接口：指出哪些只是薄包装、哪些内部状态泄漏给了调用方，并给出收敛公共接口与划分可测接缝的方案。
     ```

6. **`/improve-codebase-architecture`**
   - **典型案例**：对 `control_center` 或 `ae_dag_worker` 做一次结构健康度体检，找出能合并深化、降低认知负担的重构点，用 HTML 报告呈现给团队挑重点改。
   - **对应提示词**：
     ```text
     /improve-codebase-architecture 扫描 control_center 的代码目录，识别接口碎片化、跨层耦合或难以单测的模块深化机会，生成可视化 HTML 报告，之后带我逐项挑选要改造的目标。
     ```

7. **`/robotics-system-principles`**
   - **典型案例**：新增 ROS2 传感器融合或运控下发链路时，按机器人系统工程原则核查实时性、锁粒度、坐标系约定、CMake 依赖隔离与异常降级策略。
   - **对应提示词**：
     ```text
     /robotics-system-principles 请严格按机器人系统工程原则评审当前 ros2_ws 与 control_center 之间的控制指令下发链路，重点检查线程模型、回调阻塞风险、时间同步/坐标系假设及故障降级边界。
     ```

8. **`/to-questionnaire`**
   - **典型案例**：嵌入式驱动组与运控组对 CAN 心跳超时阈值、急停恢复是否需要人工复位存在待决项，需要生成一份可直接发飞书/企微/GitLab 让对方填写的问卷。
   - **对应提示词**：
     ```text
     /to-questionnaire 我们对底盘急停恢复流程还有几个无法单方面拍板的问题（硬件断电重连后的状态同步、超时阈值、是否允许远程自动清错）。请先问清楚接收人和需要确认的决策点，再帮我生成一份结构化的 Markdown 异步确认问卷。
     ```

---

### 2. 需求拆解与测试驱动开发（4 个）

| 命令名 | 范围 | 适用环境 | 触发方式 | 核心作用 | 典型机器人 C++ 团队场景 |
|---|---|---|---|---|---|
| `/to-spec` | 项目级 | 双环境通用 | 仅手动 | 将当前对话中讨论清楚的方案直接综合成规格说明（Spec），并发布到配置的 Tracker/文件 | 需求聊透后直接生成可存档、可评审的技术规格书，避免细节遗漏在聊天记录里 |
| `/to-tickets` | 项目级 | 双环境通用 | 仅手动 | 将计划、Spec 或对话拆解为带前置依赖（blocking edges）的纵向切片任务（Tracer-bullet tickets） | 把大型跨模块需求拆成可并行分工、可逐个合入验证的独立小任务给团队排期 |
| `/implement` | 项目级 | 双环境通用 | 仅手动 | 基于 Spec 或任务清单组织落地开发 | 已通过 `/to-spec` / `/to-tickets` 拆好任务后，按既定接缝逐项推进实现 |
| `/tdd` | 项目级 | 双环境通用 | 自动 + 手动 | 测试驱动开发（红 → 绿 → 重构），要求先确认测试接缝（seam），再面向公共接口写测试 | 编写 C++ 状态机、协议编解码、路径/几何算法等具备 `gtest`/`ctest` 本地单测路径的模块 |

#### 实战案例与提示词

9. **`/to-spec`**
   - **典型案例**：通过 `/grill-with-docs` 聊透「离线心跳断连保护」需求后，直接把对话共识整理成带公共测试接缝（seam）的 Spec 文档存档。
   - **对应提示词**：
     ```text
     /to-spec 把我们刚才关于「远程遥操作断连保护与自动回退」的讨论直接整合成一份 Spec，优先复用现有模块的公共接口作为测试接缝，不要再追问，确认接缝后按仓库约定落盘保存。
     ```

10. **`/to-tickets`**
    - **典型案例**：把一份跨 C++ 通信层、状态机层与配置层的 Spec 拆成端到端可编译可测的垂直切片 Ticket，标明谁阻塞谁，方便团队并行开发。
    - **对应提示词**：
      ```text
      /to-tickets 基于这份遥控断连保护 Spec（或当前讨论的方案），拆解成多个端到端纵向切片（tracer-bullet）Ticket，显式标出每个 Ticket 的前置阻塞依赖（blocking edges）和验收测试命令。
      ```

11. **`/implement`**
    - **典型案例**：按既定 Spec 或拆好的 Ticket 清单开始编码，要求沿着确认好的接缝推进，并串联单测和自查。
    - **对应提示词**：
      ```text
      /implement 按刚才拆解的 Ticket #1（或指定 spec 文件路径）开始落地实现：严格遵守已确认的接口接缝，使用 TDD 节奏推进并在完成后做规范检查。
      ```

12. **`/tdd`**
    - **典型案例**：为 C++ 协议解析器或状态机新增重连退避逻辑，先与 AI 确认通过哪个公共接口（seam）测试，再写一条真正失败的 gtest 用例，之后写最小实现变绿并重构。
    - **对应提示词**：
      ```text
      /tdd 我要为 mqtt_client 的重连退避策略加一个带抖动（jitter）的上限限制。先列出可选的公共测试接缝（seam）以及各自能测到什么、漏掉什么，等我确认后再写第一个失败的 gtest 用例，严格走红-绿-重构循环。
      ```

---

### 3. 接手遗留代码与历史追溯（2 个）

| 命令名 | 范围 | 适用环境 | 触发方式 | 核心作用 | 典型机器人 C++ 团队场景 |
|---|---|---|---|---|---|
| `/how` | 项目级 | 双环境通用 | 仅手动 | 梳理子系统的运行时机制、控制流与模块归属/分层建议 | 接手不熟悉的模块，或纠结新代码该放在哪个包/哪一层时，先搞清现有代码怎么跑的 |
| `/why` | 项目级 | 双环境通用 | 仅手动 | 不看表面猜测，而是从 git commit 历史、PR 讨论与记录中还原「当初为什么这样设计」 | 看到老代码里诡异的超时阈值、兼容分支或锁顺序时，确认背景防误删历史兜底逻辑 |

#### 实战案例与提示词

13. **`/how`**
    - **典型案例**：刚接手 `ae_dag_worker` 或 `control_center` 某个复杂状态流转模块，或者不确定一个新重试策略应该放在 `app_common` 还是业务 worker 层。
    - **对应提示词**：
      ```text
      /how control_center 收到遥操作控制指令后，是如何一步步校验状态、加锁并下发到底层节点的？另外，如果我要新增一个指令节流器，按当前分层应该归属在哪个模块最合适？
      ```

14. **`/why`**
    - **典型案例**：在老 C++ 代码里看到一个硬编码的 `150ms` 延迟、特殊互斥锁顺序或看似冗余的旧版本兼容分支，不敢贸然删改，先查提交历史确认原因。
    - **对应提示词**：
      ```text
      /why 查一下 control_center 中 ActionClient 超时阈值设成当前数值（以及某段看似冗余的状态重置分支）当初为什么这么写？请基于 git commit 记录和 PR 上下文回答，标明哪些是记录写明的、哪些是推断。
      ```

---

### 4. 排障、性能优化与影响面验证（3 个）

| 命令名 | 范围 | 适用环境 | 触发方式 | 核心作用 | 典型机器人 C++ 团队场景 |
|---|---|---|---|---|---|
| `/diagnosing-bugs` | 项目级 | 双环境通用 | 仅手动 | 严谨排障闭环：先建立稳定复现红灯 → 最小化 → 提假设 → 插桩验证 → 修复 → 加回归测试 | 排查 C++ 多线程竞态、偶现崩溃、内存/CPU 飙升或导航/运控性能退化 |
| `/blast-radius` | 项目级 | 双环境通用 | 仅手动 | 评估改动的潜在波及范围，并要求通过实际运行代码（而非口头推理）证明安全边界 | 修改底层公共头文件、核心消息结构或共享库前，验证不会暗中破坏下游模块 |
| `/benchmark-checklist` | 项目级 | 双环境通用 | 仅手动 | 在采信或汇报性能数据前做严格体检（瓶颈归因、调优公平性、误差范围、可重复性、端到端相关性） | SLAM、规划算法、中间件通信或锁优化后，核验耗时/帧率/内存对比是否真实可靠 |

#### 实战案例与提示词

15. **`/diagnosing-bugs`**
    - **典型案例**：机器人高负载巡检时 `control_center` 偶现回调卡死或状态机超时失败，防止 AI 一上来盲改锁代码，强制它先建最小复现红灯、排序假设再插桩定位。
    - **对应提示词**：
      ```text
      /diagnosing-bugs control_center 在连续高频下发取消指令时偶现死锁/超时。先不要猜代码或直接修改，帮我建立一个能稳定复现变红的最小测试命令，再按「最小化 → 假设排序 → 插桩验证 → 修复 → 回归测试」闭环排查。
      ```

16. **`/blast-radius`**
    - **典型案例**：修改了 `app_common` 中的一个公共结构体字段、枚举顺序或默认超时常量，diff 只有几行，需要确认是否会引发下游模块 ABI/序列化或隐性逻辑破坏。
    - **对应提示词**：
      ```text
      /blast-radius 评估我当前工作区对 app_common 公共头文件的这次小改动（或指定 commit）：不要只 grep 调用点，重点找 grep 搜不到的隐性破坏路径（如序列化、模板实例化、状态假设），并用实际编译和运行测试证明它安全的依据。
      ```

17. **`/benchmark-checklist`**
    - **典型案例**：把 `ae_dag_worker` 的队列由 `std::mutex` 改为无锁队列后跑出「吞吐提升 40%」的结果，在发团队周报或合入 PR 前做一次严谨性能体检（确认是否开了 `-O2/-O3` Release、CPU 负载、零错误校验及多次交替运行）。
    - **对应提示词**：
      ```text
      /benchmark-checklist 我测出把调度队列改成无锁队列后 p99 延迟下降了 35%。在把结论写进 PR 前，按 checklist 逐项核查：Release 编译参数、系统负载、错误计数、多次交替复测以及端到端收益是否成立。
      ```

---

### 5. 自动化与形式化验证（3 个）

| 命令名 | 范围 | 适用环境 | 触发方式 | 核心作用 | 典型机器人 C++ 团队场景 |
|---|---|---|---|---|---|
| `/create-verification-skill` | 项目级 | 双环境通用 | 仅手动 | 为当前仓库生成项目专属的自动化验证 skill，固化真实运行与验收方式 | 把本仓库的 CMake/Colcon 编译、集成仿真启动、CLI/服务冒烟检查沉淀为一键复验能力 |
| `/create-formal-verification-skill` | 项目级 | 双环境通用 | 仅手动 | 针对单测难以覆盖的高危逻辑（并发竞态、重试、状态机、解析器、unsafe 代码）生成形式化验证 skill | 为机器人安全联锁、核心任务调度状态机或无锁/异步协议做模型检测，验证关键不变量 |
| `/statechart` | 项目级 | 双环境通用 | 仅手动 | 运行 TLA+（TLC）模型检测或 Lean 4 证明并转为 Mermaid 状态图，标出违背规则的最短路径 | 把复杂 TLA+ 并发模型可视化给团队评审，快速定位哪条状态迁移路径会触发死锁/违例 |

#### 实战案例与提示词

18. **`/create-verification-skill`**
    - **典型案例**：新同事或 AI 每次改完 `control_center` 都不知道完整编译、启动测试节点、跑通端到端仿真校验的标准命令，需要沉淀一个项目专属的 `/verify-control-center` skill。
    - **对应提示词**：
      ```text
      /create-verification-skill 分析 control_center 当前的 CMake 构建方式、单测与集成冒烟入口，为本仓库生成一个项目专属的验证 skill，把真实编译、启动校验和关键功能覆盖清单固化成脚本化检查。
      ```

19. **`/create-formal-verification-skill`**
    - **典型案例**：`ActionClient` 存在多线程状态迁移（`IDLE -> RUNNING -> CANCELING -> CANCELED/ABORTED`）与异步回调抢占，单元测试覆盖不到极端交织顺序，希望用模型检测验证「不会出现双重回调或悬空取消」不变量。
    - **对应提示词**：
      ```text
      /create-formal-verification-skill 针对 control_center 中 ActionClient 的异步状态机与并发取消/回调竞态，帮我选择合适的形式化工具建立模型并验证「同一任务不会触发两次终态回调且不会永久卡死在 CANCELING」的不变量，同时生成可复用的项目级验证 skill。
      ```

20. **`/statechart`**
    - **典型案例**：已经写好一份 TLA+ 状态机规范（或 Lean 4 证明），需要给不熟悉 TLA+ 语法的运控/系统队友看懂状态转换图以及哪一步会触发安全违规。
    - **对应提示词**：
      ```text
      /statechart 检查我当前目录下的 action_client.tla 模型（用 TLC 运行），把它画成直观的 Mermaid 状态图，标出所有不变量违例点并给出触发每个 Bug 的最短状态迁移路径。
      ```

---

### 6. 团队协作、Code Review、Git 规范与交接（6 个）

| 命令名 | 范围 | 适用环境 | 触发方式 | 核心作用 | 典型机器人 C++ 团队场景 |
|---|---|---|---|---|---|
| `/code-review` | 项目级 | 双环境通用 | 仅手动 | 双轴并行审查（**规范轴**：仓库编码规范与代码坏味道；**需求轴**：是否忠实满足原 Spec/Issue） | 提 PR 前自查或 Review 同事分支，重点核对是否符合团队风格及需求无漏项 |
| `/pr` | 项目级 | 双环境通用 | 仅手动 | 生成高质量 PR 描述：最小化直观总结、前后实测对比证据、合并风险分级（单向/双向门与影响面） | 团队日常提 PR 时附带清晰实测证据和回滚风险说明，减少评审来回确认 |
| `/git-guardrails-claude-code` | 项目级 | **仅 Claude Code** | 仅手动 | 为 Claude Code 配置 `PreToolUse` Hook，拦截危险 git 命令（如 `push --force`、`reset --hard`、`clean`、`branch -D` 等） | 在 Claude Code 中启用防误操作护栏（Gemini 下需改用本地 git hook 或远端保护） |
| `/handoff` | 项目级 | 双环境通用 | 仅手动 | 将当前长会话的上下文、已完成状态、未决问题压缩成结构化交接文档 | 长会话上下文快满，或需在 Gemini 与 Claude Code 之间跨工具接力时无缝交接 |
| `/wizard` | 项目级 | 双环境通用 | 仅手动 | 生成交互式 Bash 向导脚本，引导人工完成 AI 无法代劳的环境配置或运维步骤 | 机器人实机联调前，给队友生成一键配置交叉编译环境、密钥、串口权限或 CI 秘钥的引导脚本 |
| `/strict-cherry-pick` | **全局** | 双环境通用 | 自动 + 手动 | 按指定 commit 严格逐个 cherry-pick 到目标分支，限制范围、先确认依赖并核验前后映射 | 从主干分支精确移植特定 bugfix commit 到发布/测试分支（`~/.claude/skills/` 与 `~/.agents/skills/` 均已就绪） |

#### 实战案例与提示词

21. **`/code-review`**
    - **典型案例**：在 `control_center` 功能分支开发完毕准备提 PR 前，以 `develop` 为基准点，并行对照仓库编码规范（`.claude/CODING_STYLE.md` 或 `.agents/rules/`）与原 Spec 做双轴代码审查。
    - **对应提示词**：
      ```text
      /code-review 请以 develop 分支为基准点（fixed point），结合仓库编码规范（.claude/CODING_STYLE.md 及 .agents/rules/）和本次需求的 Spec 文档，并行对当前分支的改动做规范轴 + 需求轴双轴审查。
      ```

22. **`/pr`**
    - **典型案例**：分支自测通过准备发起 PR，需要生成精炼但信息密度高的 PR 描述（结构变更图、gtest/实机前后对比证据、回滚风险判断）。
    - **对应提示词**：
      ```text
      /pr 基于当前分支相对 develop 的改动和刚才跑通的 gtest 验证输出，生成一份团队 PR 描述：包含最小化直观变更说明、改前/改后实测证据，以及合入风险评级（单向/双向门与波及范围）。
      ```

23. **`/git-guardrails-claude-code`**（仅 Claude Code 生效）
    - **典型案例**：团队成员在 Claude Code 中共同操作工作区，首次初始化时配置 `PreToolUse` Hook，禁止 AI 私自运行 `git push --force`、`git reset --hard`、`git clean -f` 等破坏性命令；若使用 Gemini，请改用仓库 `.git/hooks/` 或远端分支保护。
    - **对应提示词**：
      ```text
      /git-guardrails-claude-code 为当前项目的 Claude Code 配置 git 安全护栏 Hook，拦截 git push、reset --hard、clean、branch -D 等高危破坏性命令并验证 Hook 生效。
      ```

24. **`/handoff`**
    - **典型案例**：正在做跨 4 个仓库的大型 C++ 状态机迁移，聊了很久导致上下文快接近上限，或准备从 Gemini 切换到 Claude Code（及反向切换）继续执行时，将已改文件、测试状态和待办压缩交接。
    - **对应提示词**：
      ```text
      /handoff 当前会话上下文较长，请把到目前为止的设计决策、已修改文件、已验证和未验证的测试状态以及下一步具体待办，压缩生成一份供新的 Gemini 或 Claude Code 会话直接接手的交接文档。
      ```

25. **`/wizard`**
    - **典型案例**：新入职同事或现场实施同学需要配置机器人实机调试环境（配置 SSH key、udev 串口规则、ROS2 DDS XML 环境变量与私有仓库凭据），AI 无法替他们登录内网页面操作，适合生成交互式脚本引导完成。
    - **对应提示词**：
      ```text
      /wizard 帮我生成一个交互式 bash 向导脚本，分阶段引导现场工程师完成本地 ROS2 调试环境搭建、DDS 网卡配置、udev 权限设置和自检验证（仅处理必须人工确认或交互的步骤）。
      ```

26. **`/strict-cherry-pick`**（全局 skill，双环境通用）
    - **典型案例**：在 `develop` 分支修了两个遥操作 bug 的 commit，需要精准移植到 `feat/test_utars_0.3.0_remote_teleop`（默认规则已在 [usage.md](file:///home/ubt/workspace/.claude/usage.md) 中配置，且 `~/.claude/skills/` 与 `~/.agents/skills/` 均已安装），要求不混入无关改动、有依赖先询问、逐个 commit 保留来源映射。
    - **对应提示词**：
      ```text
      /strict-cherry-pick <SHA1> <SHA2>
      ```
      （如需指定其他仓库或分支，可直接覆盖默认参数：）
      ```text
      /strict-cherry-pick <SHA1> <SHA2>，仓库 control_center，来源 develop，目标 feat/my-release-branch
      ```

---

### 7. AI 协作规范治理（2 个）

| 命令名 | 范围 | 适用环境 | 触发方式 | 核心作用 | 典型机器人 C++ 团队场景 |
|---|---|---|---|---|---|
| `/correct` | 项目级 | 双环境通用 | 仅手动 | 挖掘 AI 反复犯错的类型，按「架构 → 类型/接口 → Lint（报错即指明修法）→ 测试 → 文档」优先级消除根因 | 发现 Gemini/Claude 屡次违反同一 C++ 规范或工程约束时，把它升级为编译期/clang-tidy/CI 硬约束 |
| `/no-prose` | 项目级 | 双环境通用 | 仅手动 | 审计面向 AI 的冗余 Markdown 文档，将可执行规则转为代码/类型/Lint/测试，并精简无效描述 | 定期清理越来越长且容易被模型忽略的 `CLAUDE.md` / `AGENTS.md` / `.agents/rules/` |

#### 实战案例与提示词

27. **`/correct`**
    - **典型案例**：发现 AI 多次在 C++ 代码中忘记使用大括号、混用裸指针或绕过 `ActionClient` 封装直接发消息，希望把这些反复纠正的习惯变成 `.clang-format` / `clang-tidy` / 编译检查或单测约束，而不是继续往文档里堆警告。
    - **对应提示词**：
      ```text
      /correct 审查我最近几次在 C++ 编码规范和异步回调线程安全上反复纠正你的错误，按「架构 → 类型约束 → clang-tidy/Lint → 测试 → 文档」的优先级把每类错误固化为硬性防呆检查，并用真实历史错误样本证明新检查能拦住它。
      ```

28. **`/no-prose`**
    - **典型案例**：工作区里的 `CLAUDE.md`、`AGENTS.md`、`.claude/rules/`、`.agents/rules/` 和自定义说明越写越长，包含大量本可以靠编译器/clang-format/单测卡住的文字规则，导致模型注意力被稀释，需要做一次大瘦身。
    - **对应提示词**：
      ```text
      /no-prose 审计当前项目 .claude/、.agents/ 以及 CLAUDE.md/AGENTS.md 等面向 AI 的规则与说明文档：把能由 CMake、clang-format、clang-tidy 或单测强制执行的要求迁移为硬检查，删除无效或重复的文字描述，保留精炼可执行的最小规则集。
      ```

---

## 三、高频场景组合工作流（速查）

1. **跨模块新功能开发**
   `/how`（摸清现状）→ `/grill-with-docs`（对齐边界并沉淀术语/ADR）→ `/architect`（锁定 C++ 接口与签名）→ `/tdd`（面向接缝写单测与实现）→ `/blast-radius`（实跑验证影响面）→ `/code-review` + `/pr`（自查并提交）。
2. **机器人偶现 Bug / 性能退化排查**
   `/why`（确认历史设计约束）→ `/diagnosing-bugs`（复现 → 最小化 → 插桩 → 修复 → 回归测试）→（若涉及性能优化）`/benchmark-checklist`（核验数据可信度）。
3. **核心状态机与并发安全加固**
   `/create-formal-verification-skill`（建立模型与不变量检查）→ `/statechart`（生成 Mermaid 状态路径图并定位违例最短路径）。
4. **Gemini ↔ Claude Code 跨工具接力与仓库防护**
   两个环境共用 `.agents/skills/`、`GLOSSARY.md`、ADR 与 Spec；长会话需要切换工具或新开会话时运行 `/handoff`；在 Claude Code 下首次启用防误操作护栏运行 `/git-guardrails-claude-code`；AI 反复犯同类错误时运行 `/correct`。
