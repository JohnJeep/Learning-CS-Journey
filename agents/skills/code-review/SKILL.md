---
name: code-review
description: "围绕两个独立维度（Standards 与 Spec）并行审查自基准点（commit、branch、tag 或 merge-base）以来的变更：Standards 核对仓库规范、内置团队 CC / cpp-tbox C++ 规范（R1–R27）与 Fowler 代码坏味道基线；Spec 核对需求/设计文档一致性。两个维度在独立上下文的子代理中并行执行后汇总呈现。适用于分支审查、PR/MR 审查、未提交改动评审或「review since X」。"
disable-model-invocation: true
---

围绕给定基准点（fixed point）之后的变更执行**双轴代码审查**：

- **Standards**：代码是否符合仓库规范、团队 CC / cpp-tbox C++ 规范（R1–R27）及代码坏味道基线？
- **Spec**：代码是否忠实实现了源 Issue / 需求规格？

两个维度通过**并行子代理**各自在全新上下文窗口中执行，避免上下文互相污染，最后由本 skill 汇总报告（默认只读评审，不直接改代码）。

若缺少 Issue 追踪器配置且需要读取外部 Issue，请提示用户运行 `/setup-matt-pocock-skills`。

## 流程（Process）

### 1. 固定基准点（Pin the fixed point）

以用户提供的基准点为准（commit SHA、分支名、tag、`main`、`HEAD~5` 等）；若未提供，先向用户确认。

- 使用 `git diff --merge-base <fixed-point>` 与未跟踪文件 `git ls-files --others --exclude-standard` 界定评审范围，并用 `git log <fixed-point>..HEAD --oneline` 列出提交记录。
- 启动子代理前，先验证 `git rev-parse <fixed-point>` 解析成功且 diff 非空；引用无效或 diff 为空时直接在此中止。
- 默认排除 `third_party/`、`vendor/`、自动生成代码与构建产物，除非用户明确要求纳入。

### 2. 确定 Spec 来源

按以下顺序查找需求/设计规格：

1. 提交信息中的 Issue 引用（`#123`、`Closes #45`、GitLab `!67` 等），按追踪器文档方式拉取。
2. 用户显式传入的路径或文档。
3. `docs/`、`specs/` 或 `.scratch/` 下与当前分支或特性匹配的规格文件。
4. 若仍未找到，询问用户 Spec 位置；若用户明确表示无 Spec，则跳过 **Spec** 子代理，并在汇总中注明「无可用 Spec（no spec available）」。

### 3. 确定 Standards 来源与三层基线

先搜索仓库内所有记录编码规范的文档（如 `CODING_STANDARDS.md`、`CONTRIBUTING.md`、`CLAUDE.md`、`.agents/rules/*` 等）。Standards 审查按以下三层优先级执行：

1. **仓库文档规范**（最高优先级，可覆盖下方基线）。
2. **团队 CC / cpp-tbox C++ 规范（R1–R27）**：当 diff 涉及 `.h`/`.hpp`/`.c`/`.cc`/`.cpp`/`.cxx` 文件时自动启用，属于硬性规范（受下方护栏约束）；仅在规则边界模糊需要正反例时，按需查阅 [references/rules.md](file:///home/ubt/workspace/agent-skills/cc-code-review/references/rules.md)。
3. **Fowler 代码坏味道基线（12 项）**：始终仅作**判断性建议**，绝非硬性违规；若仓库文档明确允许对应写法，则抑制该条提示；跳过已由格式化/静态检查工具自动强制的项。

#### 团队 CC / cpp-tbox C++ 规范（R1–R27）

**A. cpp-tbox 用法、线程安全与死代码（R1–R6, R8, R23）**

- **R1 字符串转数值**：`std::sto{i,l,ll,ul,ull,f,d}` 改为 `tbox::util::StringTo()`，删除仅为转换服务的 `try ... catch`；必须处理返回的 `bool`，保持原有失败/异常传播语义，不得静默吞错。
- **R2 JSON 读取**：手写 `contains()`、`is_xxx()`、`get<T>()`、`nlohmann::json::parse()` 改为 `tbox::util::json::{GetField, HasField, Get, Load, Parse}`；必填字段须检查返回值，选填字段先解析到临时变量成功后再赋值；若现有实现远更简洁且无抛异常风险可保留。
- **R3 对象释放**：拥有所有权的单个对象裸指针「判空 + `delete` + 置空」改为 `CHECK_DELETE_RESET_OBJ()`（禁用于数组、`std::unique_ptr`/`std::shared_ptr`、`free()` 或非拥有指针）。
- **R4 空函数清理**：删除无调用方、无接口/回调/导出符号义务、且非覆盖基类非空虚函数的空函数（含声明与定义）。
- **R5 & R23 `toJson()` 规范**：有成员变量的 `main::Module` 派生类尽量实现 `const` 的 `toJson(tbox::Json &js)` 导出成员（禁导出锁、线程、socket/fd 及 token、密码、密钥等敏感信息）；所有 `Module`/`SubModule` 派生类覆盖 `toJson()` 时，**首条语句必须调用直接基类的 `toJson(js)`**（如 `tbox::main::Module::toJson(js)` 或 `SubModule::toJson(js)`，禁 `this->toJson()` 递归）。
- **R6 空生命周期钩子**：函数体仅 `return true;` 且无日志/注册/初始化等副作用的 `onStart()`/`onInit()`，删除其声明与定义。
- **R8 工作线程边界（高优）**：`WorkThread`/`ThreadPool::execute()` 的第一个函数对象在工作线程执行，应避免直接捕获 `this`、访问成员变量、全局/静态可变状态或主线程对象；提交前按值捕获所需数据，结果通过第二个主线程回调或受保护共享状态回传。

**B. 命名规范（R11–R22）**

| 规则 | 适用对象 | 规范与例外 |
|------|----------|------------|
| R11 | Json 对象（成员/局部/参数） | 统一 `js_` 前缀，与下方规则叠加（如 private `js_state_`、全局 `g_js_config`、局部 `js_config`）；协议与第三方 JSON 键名不改 |
| R12 | 命名空间 | `snake_case`（匿名命名空间与第三方命名空间不动） |
| R13 | 类型名（`class`/`struct`/`union`/`enum`/`using`/`typedef`） | `UpperCamelCase` |
| R14 | 类成员变量 | `snake_case`；`protected`/`private` 加 `_` 后缀，`public` 不加（`class` 默认 private，`struct` 默认 public） |
| R15 | 类成员方法 | `lowerCamelCase`（覆盖基类虚函数以基类为准）；纯 getter/setter 例外：`count_` 对应 `.h` 类内内联 `count()` 与仅做参数校验的 `set_count()` |
| R16 | 类静态函数 | `UpperCamelCase` |
| R17 | 类静态变量 | `_` + `snake_case`，`protected`/`private` 再加 `_` 后缀；编译期常量走统一常量规则 |
| R18 | `.cpp` 局部函数（仅本 TU） | `_` + `UpperCamelCase` |
| R19 | `.cpp` 匿名命名空间 | 仅本 TU 使用的函数、变量、类型放入 `namespace {}`，禁文件作用域 `static`；函数按 R18、类型按 R13、可变变量 `_` + `snake_case`（禁 `g_`）、常量走 `k` 规则 |
| R20 | 全局函数（跨 TU） | `UpperCamelCase` |
| R21 | 全局变量（跨 TU） | 可变变量用 `g_` + `snake_case` |
| R17/R19/R21 | 编译期常量 | `constexpr`、`const` 字面量、常量表统一使用 `k` + `UpperCamelCase`（如 `kPacketMaxSize`、`kDefaultPort`、`kMaxRetry`），不用 `_` 或 `g_` |
| R22 | lambda 变量 | `snake_case` + `_func` 后缀（如 `on_timeout_func`） |

**C. 头文件、布局与格式（R7, R9, R10, R24–R27）**

- **R7 函数大括号**：按是否位于类型定义（`class`/`struct`/`union`）内部区分（`.h`/`.hpp`/`.cpp` 一致）：类型定义内左 `{` 与签名同行，类型定义外左 `{` 另起一行；函数体 ≤2 行且单行 ≤140 字符时可写成一行。
- **R9 控制语句换行与括号**：`if`/`else`/`for`/`while`/`do-while` 即使很短也必须换行并使用 `{}` 括起（与 `.agents/rules/cpp-coding-style.md` 一致）。
- **R10 头文件轻量化**：头文件避免包含 `tbox/base/json.hpp` 或 `tbox/util/json.h`，改用 `tbox/base/json_fwd.h` 前置声明，完整定义放 `.cpp`（若因完整类型导致编译失败则按例外保留）。
- **R24 函数放置与 `.hpp` 拆分**：非模板函数 ≤3 行可类内实现，≥4 行放 `.cpp`；模板函数 ≤3 行类内、4–30 行同 `.h` 类外、>30 行或多个模板函数拆至同名 `.hpp`（`.hpp` 包含 `.h`，`.h` 禁反向包含 `.hpp`）；纯模板头文件直接命名为 `.hpp`。类内 ≤2 行可单行，>2 行分行（左 `{` 同行）；类外按 R7。
- **R25 include 顺序**：`.cpp` 首条 include 为自身 `.h`；有基类的 `.h`/`.hpp` 首条 include 为基类头文件；其余按 **系统头 → C 库 → C++ 库 → 第三方库 → 项目内** 分组，组内连续排列，组间恰好空一行。
- **R26 短语句不刻意拆行**：函数调用与赋值/初始化语句合并后（含缩进）≤140 字符时不要刻意换行（函数声明与构造函数初始化列表除外）。
- **R27 构造函数初始化列表**：类外实现的构造函数须与签名分行（签名行不以 `:` / `,` 结尾），初始化项缩进 2 空格，`:` 与 `,` 放行首对齐，每项独占一行，左 `{` 顶格另起一行（空体 `{ }`）；类内简短构造函数可用紧凑单行 `My(int a) : count_(a), inc_(1) { ... }`。
- **基础排版**：统一 2 空格缩进（禁 Tab），指针 `*` 与引用 `&`/`&&` 紧贴变量名。

**D. 评审护栏**

- 核验工程内 `tbox/util/string_to.h`、`tbox/util/json.h`、`tbox/base/defines.h`、`tbox/base/json_fwd.h` 的实际签名，不臆造重载。
- 覆盖基类虚函数、C ABI 导出符号、回调/信号槽注册字符串、跨模块公开 API、通信协议与第三方 JSON 键名不强行建议改名；影响面不明确时标为「需人工确认」。
- 线程安全（R8）与失败路径语义问题（R1/R2）优先于纯风格细节。

#### Fowler 代码坏味道基线（12 项，始终为判断性建议）

每项读作 *表现* → *建议改法*，仅对照 diff 检查：

- **Mysterious Name**：函数、变量或类型名未揭示其用途或承载内容 → 改名为直白准确的名称；若起不出诚实名字，往往说明设计不清。
- **Duplicated Code**：同一变化中的多处 hunk 或文件出现相同逻辑结构 → 抽取共享函数或 helper 统一调用。
- **Feature Envy**：方法访问另一对象数据的频率高于自身数据 → 将该方法移至其依赖的数据所属类型中。
- **Data Clumps**：同一组字段或参数反复结伴传递 → 封装为一个结构/类型后传递。
- **Primitive Obsession**：用基础类型或字符串代替本应存在的领域概念 → 提取小而明确的值类型。
- **Repeated Switches**：针对同一类型的相同 `switch`/`if` 分支在变更中多处重复 → 改为多态或共享映射表。
- **Shotgun Surgery**：单次逻辑变更迫使大量文件散落修改 → 将共同变化的内容收拢到同一模块。
- **Divergent Change**：同一文件或模块因多个互不相关的原因被修改 → 按职责拆分模块。
- **Speculative Generality**：为 Spec 未要求的需求提前增加抽象、参数或扩展钩子 → 删除并内联回去，直到真实需求出现。
- **Message Chains**：出现长链式调用 `a.b().c().d()` 使调用方耦合内部导航 → 在首对象后隐藏链路，提供直接方法。
- **Middle Man**：类或函数几乎只做原样转发委托 → 移除中间层，直接调用真实目标。
- **Refused Bequest**：子类或实现类忽略或空覆盖了大部分继承内容 → 放弃继承，改用组合。

### 4. 并行启动双轴子代理

在前台同时发起两个子代理调用，等待二者返回后汇总：

- **Standards 子代理提示词**须包含：
  - 两个范围命令（`git diff --merge-base <fixed-point>` 与 `git ls-files --others --exclude-standard`）及提交列表；
  - 步骤 3 找到的仓库规范文件列表；
  - 上述 **Fowler 代码坏味道基线** 全文；
  - 若 diff 含 C/C++ 文件，完整粘贴上述 **团队 CC / cpp-tbox C++ 规范（R1–R27 + 评审护栏）**（子代理无法自行读取本段）；
  - 任务指令：「逐文件/hunk 报告，严格区分：(1) **硬性违规**（引用仓库规范文件+条款或团队规范 `R<n>`）；(2) **判断性建议**（Fowler 坏味道名称并引用对应代码片段）；(3) **需人工确认**（涉及跨模块 API/ABI/虚函数/语义不确定项）。仓库文档规范覆盖内置基线，基线坏味道始终为判断性建议，跳过工具已自动强制的项。控制在 500 字/词以内。」

- **Spec 子代理提示词**须包含：
  - 两个范围命令及提交列表；
  - Spec 文档路径或已拉取的完整内容；
  - 任务指令：「报告：(a) Spec 要求但缺失或仅部分实现的需求；(b) diff 中未被要求的额外行为（scope creep）；(c) 已实现但行为与 Spec 不符之处。每条发现须引用 Spec 原句。控制在 400 字/词以内。」

若无 Spec，跳过 Spec 子代理并在最终报告注明。

### 5. 双轴汇总（Aggregate）

分别在 `## Standards` 与 `## Spec` 标题下呈现两个子代理的报告（原文或轻度整理格式即可）。**不要**合并或跨维度重排发现，以保留双轴独立视角。

末尾附一行总结：给出各轴发现总数，以及**各轴内部最严重的一条问题**（如有），不要跨轴评判单一胜负项。

## 为什么分双轴（Why two axes）

变更可能在一轴通过、在另一轴失败：

- 严格遵守编码规范却做错了需求 → **Standards pass, Spec fail.**
- 精准实现需求却违背工程与团队规范 → **Spec pass, Standards fail.**

分开报告可以避免一个维度掩盖另一个维度的问题。
