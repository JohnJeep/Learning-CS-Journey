---
trigger: always_on
# trigger: glob
# globs: "**/*.h, **/*.hpp, **/*.c, **/*.cc, **/*.cpp, **/*.cxx"
---

# C/C++ 代码格式强制规范

编写或修改任何 C/C++ 源文件（`.h`、`.hpp`、`.c`、`.cc`、`.cpp`、`.cxx`）以及输出 C/C++ 代码片段时，必须严格遵守以下三条格式规范：

## 1. 控制流语句体必须使用大括号 `{}`
- 所有 `if`、`else if`、`else`、`for`、`while`、`do-while` 语句体，**无论单行还是多行，都必须用 `{}` 括起来**。
- 禁止省略大括号的单行写法（如 `if (cond) return;` 或换行无括号写法）。

```cpp
// 正确
if (condition) {
  doSomething();
} else {
  doOther();
}

for (auto &item : items) {
  process(item);
}
```

## 2. 缩进使用 2 个空格，禁止使用 Tab
- 所有层级的缩进及续行对齐统一使用 **2 个空格**。
- 严禁出现 Tab 字符（`\t`），避免产生多余的行尾空格。

## 3. 指针 `*` 与引用 `&` / `&&` 紧贴变量名
- `*`、`&`、`&&` 修饰符必须紧贴变量名/参数名，与类型名之间保留 **1 个空格**（对应 `PointerAlignment: Right`）。
- 适用于函数参数、返回类型、成员变量、局部变量、`range-for` 循环变量、`catch` 子句及结构化绑定。

```cpp
// 正确
void foo(const std::string &name, TimerEvent *timer, Callbacks &&cbs);
for (const auto &node : nodes) {
  process(node);
}
auto &[k, v] = pair;
```
