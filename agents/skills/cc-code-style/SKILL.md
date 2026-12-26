---
name: cc-code-style
description: CC / cpp-tbox C++ 工程的轻量化代码格式处理与风格整改工作流。写完 C++ 代码后运行自动化检查，并仅对工具无法判断的语义/命名问题做定向核实与整改。
disable-model-invocation: true
---

# CC C++ 代码格式与风格工作流

## 1. 阶段一：硬检查（先跑工具）

配置位于工作区根 `.clang-format` 与 `.clang-tidy`（本 skill 的 `.clang-format` 为指向根配置的软链接）。

```bash
"$SKILL_DIR/scripts/format_cc.sh" --diff            # 增量格式化（只检查加 --check）
clang-tidy-14 -p <build_dir> <files...>             # 检查并报错无 {} 控制流语句
python3 "$SKILL_DIR/scripts/check_cc_style.py" --diff  # 静态候选扫描（R1–R28）
```

## 2. 阶段二：仅处理工具覆盖不了的语义与命名问题

最小 diff、语义优先；仅核实 `check_cc_style.py` 命中项与改动范围：

- **R1 (`StringTo`)**：`std::sto*` 改 `tbox::util::StringTo()`，处理 `bool` 返回值并删多余 `try/catch`（异常需外传或带 `pos` 无重载时人工确认）。
- **R2 (`tbox::util::json`)**：手写 `contains`/`is_*`/`get<T>`/`nlohmann::json::parse` 改 `GetField()`/`HasField()`/`Get()`/`Load()`/`Parse()`。
- **R3 (`CHECK_DELETE_RESET_OBJ`)**：仅替换拥有所有权的单个裸指针。
- **R4 / R6 (空函数与空 `onStart`/`onInit`)**：确认无调用方/无副作用/非纯虚后同步删声明与定义。
- **R5 / R23 (`toJson`)**：有成员变量的 `main::Module`/`SubModule` 派生类实现 `toJson(tbox::Json &js) const`，首条语句调用直接基类 `::toJson(js)`，不导出敏感字段。
- **R8 (线程边界)**：`WorkThread`/`ThreadPool::execute()` 首个回调禁止直接访问成员或共享可变状态；按值捕获并回传主线程。
- **R10 (头文件 JSON)**：头文件改 `tbox/base/json_fwd.h`（按值成员编译失败时改指针或保留并说明）。
- **R24 (`.h`/`.hpp` 放置)**：非模板 ≥4 行放 `.cpp`；模板 ≤3 行类内、4–30 行同 `.h` 类外、>30 行或多个放同名 `.hpp`（`.hpp` 包含 `.h`）。
- **R25 (include 分组)**：`.cpp` 自身头第一；有基类的 `.h` 基类头第一；其余按 系统 → C 库 → C++ 库 → 第三方 → 项目内 分组空一行。
- **R28 (日志)**：生产源码用 tbox `LogInfo/LogWarn/LogNotice/LogErr/LogDbg/LogTrace`，不用 `std::cout`/`std::cerr`/`printf`。
- **注释（cpp-tbox）**：类/函数文档用 `/** \brief ... \param ... \return ... */`，行间引导用 `//!`，成员追尾用 `//!<`，命名空间闭合 `} // namespace xxx` 例外。
- **命名（R11–R22，改名前查影响面）**：不动第三方符号、协议/JSON 键名、覆盖虚函数、C ABI、回调注册字符串。`namespace` `snake_case`｜类型/别名 `UpperCamelCase`｜成员 `snake_case`（private/protected 后缀 `_`，Json 前缀 `js_`）｜方法 `lowerCamelCase`（getter `count()`、setter `set_count()`）｜静态/全局函数 `UpperCamelCase`｜`.cpp` 匿名空间函数 `_UpperCamelCase`｜静态/匿名可变变量 `_snake_case`｜全局可变变量 `g_snake_case`｜编译期常量 `kUpperCamelCase`｜lambda 变量 `snake_case_func`。

## 3. 输出

列出已格式化文件、命中项处置（已修改 / 需人工确认）及编译/测试结果。
