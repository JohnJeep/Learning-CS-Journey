#!/usr/bin/env python3
"""CC C++ 静态规范检查脚本（纯标准库，零外部依赖）。

用于快速定位 clang-format 无法覆盖的规范候选点（R1-R27 中的代码用法、命名、include 结构与头文件放置），
输出统一的 `file:line [R#] 说明` 报告，供人工或 Agent 按需做语义核实与整改。

用法:
  python3 check_cc_style.py --diff [base-ref]
  python3 check_cc_style.py <file_or_dir> [file_or_dir ...]
"""

import argparse
import os
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Optional, Tuple

CPP_EXTS = {".h", ".hpp", ".c", ".cc", ".cpp", ".cxx"}
HEADER_EXTS = {".h", ".hpp"}
SOURCE_EXTS = {".cpp", ".cc", ".cxx"}
SKIP_DIRS = {"third_party", "vendor", "build", ".git", "out", "cmake-build-debug", "cmake-build-release"}


@dataclass
class Finding:
    path: str
    line: int
    rule: str
    severity: str  # "HIGH" | "WARN" | "INFO"
    message: str


def strip_comments_and_strings(code: str) -> List[str]:
    """保留行号映射的前提下，将注释和字符串字面量替换为空格，减少正则误报。"""
    out = []
    i = 0
    n = len(code)
    in_line_comment = False
    in_block_comment = False
    in_string = False
    in_char = False

    while i < n:
        ch = code[i]
        nxt = code[i + 1] if i + 1 < n else ""

        if in_line_comment:
            if ch == "\n":
                in_line_comment = False
                out.append("\n")
            else:
                out.append(" ")
            i += 1
        elif in_block_comment:
            if ch == "*" and nxt == "/":
                in_block_comment = False
                out.append("  ")
                i += 2
            elif ch == "\n":
                out.append("\n")
                i += 1
            else:
                out.append(" ")
                i += 1
        elif in_string:
            if ch == "\\" and nxt:
                out.append("  ")
                i += 2
            elif ch == '"':
                in_string = False
                out.append('"')
                i += 1
            elif ch == "\n":
                in_string = False
                out.append("\n")
                i += 1
            else:
                out.append(" ")
                i += 1
        elif in_char:
            if ch == "\\" and nxt:
                out.append("  ")
                i += 2
            elif ch == "'":
                in_char = False
                out.append("'")
                i += 1
            elif ch == "\n":
                in_char = False
                out.append("\n")
                i += 1
            else:
                out.append(" ")
                i += 1
        else:
            if ch == "/" and nxt == "/":
                in_line_comment = True
                out.append("  ")
                i += 2
            elif ch == "/" and nxt == "*":
                in_block_comment = True
                out.append("  ")
                i += 2
            elif ch == '"':
                in_string = True
                out.append('"')
                i += 1
            elif ch == "'":
                in_char = True
                out.append("'")
                i += 1
            else:
                out.append(ch)
                i += 1

    return "".join(out).splitlines()


def collect_files(targets: List[str], diff_ref: Optional[str]) -> List[Path]:
    if diff_ref is not None:
        cmd = ["git", "diff", "--name-only", "--diff-filter=ACMR", diff_ref]
        proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if proc.returncode != 0:
            print(f"[ERROR] git diff 失败: {proc.stderr.strip()}", file=sys.stderr)
            sys.exit(1)
        files = []
        for raw in proc.stdout.splitlines():
            p = Path(raw.strip())
            if p.suffix in CPP_EXTS and p.is_file() and not any(part in SKIP_DIRS for part in p.parts):
                files.append(p)
        return files

    files = []
    for t in targets:
        p = Path(t)
        if p.is_file():
            if p.suffix in CPP_EXTS:
                files.append(p)
        elif p.is_dir():
            for root, dirs, filenames in os.walk(p):
                dirs[:] = [d for d in dirs if d not in SKIP_DIRS]
                for fn in sorted(filenames):
                    fp = Path(root) / fn
                    if fp.suffix in CPP_EXTS:
                        files.append(fp)
        else:
            print(f"[WARN] 路径不存在，跳过: {t}", file=sys.stderr)
    return files


def check_includes(path: Path, raw_lines: List[str], clean_lines: List[str], findings: List[Finding]) -> None:
    """检查 R10（头文件包含重型 JSON）、R24（.h 包含 .hpp）和 R25（首条 include 约定）。"""
    ext = path.suffix
    includes: List[Tuple[int, str, str]] = []  # (lineno, delimiter, header)
    inc_re = re.compile(r'^\s*#\s*include\s*([<"])([^>"]+)[>"]')

    for idx, line in enumerate(raw_lines, start=1):
        m = inc_re.match(line)
        if not m:
            continue
        delim, hdr = m.group(1), m.group(2)
        includes.append((idx, delim, hdr))

        if ext in HEADER_EXTS:
            if re.search(r'(?:tbox/base/json\.hpp|tbox/util/json\.h|nlohmann/json\.hpp)$', hdr):
                findings.append(Finding(
                    str(path), idx, "R10", "WARN",
                    f"头文件包含重型 JSON 实现 `{hdr}`，建议改用 `tbox/base/json_fwd.h` 并将完整实现移至 .cpp"
                ))
            if ext == ".h" and hdr.endswith(".hpp") and hdr.split("/")[-1].startswith(path.stem):
                findings.append(Finding(
                    str(path), idx, "R24", "WARN",
                    f"`.h` 不应反向包含同名 `.hpp` (`{hdr}`)，应由 `.hpp` 包含 `.h`"
                ))

    if not includes:
        return

    # R25: .cpp 第一条 include 应为自身头文件（跳过 main.cpp / *_test.cpp）
    if ext in SOURCE_EXTS and path.stem not in {"main"} and not path.stem.endswith("_test"):
        own_h = path.with_suffix(".h")
        own_hpp = path.with_suffix(".hpp")
        if own_h.exists() or own_hpp.exists():
            first_line, _, first_hdr = includes[0]
            first_base = Path(first_hdr).name
            expected = {f"{path.stem}.h", f"{path.stem}.hpp"}
            if first_base not in expected:
                findings.append(Finding(
                    str(path), first_line, "R25", "WARN",
                    f".cpp 首条 include 为 `{first_hdr}`，应优先包含自身头文件 (`{path.stem}.h`)"
                ))

    # R25: 头文件有基类时提示确认首条 include 是否为基类头文件
    if ext in HEADER_EXTS:
        full_clean = "\n".join(clean_lines)
        if re.search(r'\b(?:class|struct)\s+[A-Z]\w*\s*(?:final\s*)?:\s*(?:public|protected|private)\s+', full_clean):
            first_line, first_delim, first_hdr = includes[0]
            if first_delim == "<":
                findings.append(Finding(
                    str(path), first_line, "R25", "INFO",
                    f"头文件定义了派生类，但首条 include 为系统/标准库头 `<{first_hdr}>`，请确认基类头文件是否应放首位"
                ))


def check_file(path: Path) -> List[Finding]:
    findings: List[Finding] = []
    try:
        raw_text = path.read_text(encoding="utf-8", errors="replace")
    except OSError as exc:
        print(f"[WARN] 读取失败 {path}: {exc}", file=sys.stderr)
        return findings

    raw_lines = raw_text.splitlines()
    clean_lines = strip_comments_and_strings(raw_text)
    ext = path.suffix

    check_includes(path, raw_lines, clean_lines, findings)

    # 逐行扫描
    re_sto = re.compile(r'\bstd::sto(?:i|l|ll|ul|ull|f|d)\s*\(')
    re_json_manual = re.compile(
        r'\.contains\s*\(|\.is_(?:null|object|array|string|boolean|number\w*)\s*\(|\.get<|nlohmann::json::parse\s*\('
    )
    re_raw_delete = re.compile(r'\bdelete\s+(?!\[\s*\])[A-Za-z_]\w*')
    re_execute = re.compile(r'(?:\.|->)execute\s*\(')
    re_single_if_while = re.compile(r'^\s*(?:if|while)\s*\([^)]*\)\s*[^;{\s][^;]*;\s*$')
    re_json_var = re.compile(r'\b(?:tbox::)?Json\s+(?:[&*]\s*)?([A-Za-z_]\w*)\b')
    re_namespace = re.compile(r'^\s*(?:inline\s+)?namespace\s+([A-Za-z_]\w*(?:::[A-Za-z_]\w*)*)')
    re_type_decl = re.compile(r'\b(?:class|struct|union|enum(?:\s+class)?)\s+([a-z_]\w*)\b')
    re_using_alias = re.compile(r'^\s*using\s+([a-z_]\w*)\s*=')
    re_file_static = re.compile(r'^static\s+(?!constexpr\b)')
    re_lambda_var = re.compile(r'\bauto\s+([A-Za-z_]\w*)\s*=\s*\[')
    re_raw_log = re.compile(r'\b(?:std::cout|std::cerr)\b|\bprintf\s*\(')
    skip_raw_log = (
        path.stem == "main"
        or path.stem.endswith("_test")
        or any("mock" in part.lower() for part in path.parts)
    )

    for idx, line in enumerate(clean_lines, start=1):
        # R1: std::sto*
        if re_sto.search(line):
            findings.append(Finding(
                str(path), idx, "R1", "HIGH",
                "使用 std::sto*，应改用 tbox::util::StringTo() 并处理 bool 返回值、移除多余 try/catch"
            ))

        # R2: 手写 nlohmann/json 读取
        if re_json_manual.search(line):
            findings.append(Finding(
                str(path), idx, "R2", "WARN",
                "检测到手写 JSON 检查/解析，建议改用 tbox::util::json::GetField/HasField/Get/Load/Parse"
            ))

        # R3: 裸 delete
        if re_raw_delete.search(line):
            findings.append(Finding(
                str(path), idx, "R3", "WARN",
                "检测到裸 delete，若为拥有所有权的单个裸指针建议改用 CHECK_DELETE_RESET_OBJ()"
            ))

        # R8: WorkThread / ThreadPool::execute
        if re_execute.search(line):
            window = "\n".join(clean_lines[idx - 1 : min(len(clean_lines), idx + 4)])
            if re.search(r'\[\s*(?:this|&|=)\b', window):
                findings.append(Finding(
                    str(path), idx, "R8", "HIGH",
                    "execute() 附近检测到 [this]/[&]/[=] 捕获，请核查工作线程是否直接访问成员变量或共享可变状态"
                ))
            else:
                findings.append(Finding(
                    str(path), idx, "R8", "INFO",
                    "调用 execute()，请确认首个工作线程回调未访问成员变量/主线程对象"
                ))

        # R9: 单行 if/while
        if re_single_if_while.match(line):
            findings.append(Finding(
                str(path), idx, "R9", "WARN",
                "单行 if/while 语句，必须换行并建议补全花括号"
            ))

        # R11: Json 变量命名
        for m in re_json_var.finditer(line):
            var = m.group(1)
            # 排除关键字或仅参数名为 js / 已带 js_ / g_js_ / _js_
            if var in {"const", "override", "final", "noexcept"}:
                continue
            if not re.match(r'^(?:js$|js_|g_js_|_js_)', var):
                findings.append(Finding(
                    str(path), idx, "R11", "WARN",
                    f"Json 对象 `{var}` 未以 `js_` 为前缀（叠加作用域前缀如 `g_js_` / `js_xxx_`）"
                ))

        # R12: 命名空间小写下划线
        m_ns = re_namespace.match(line)
        if m_ns:
            for seg in m_ns.group(1).split("::"):
                if not re.match(r'^[a-z][a-z0-9_]*$', seg):
                    findings.append(Finding(
                        str(path), idx, "R12", "WARN",
                        f"命名空间 `{seg}` 应使用小写下划线（snake_case）"
                    ))

        # R13: 类型名大骆驼峰
        m_type = re_type_decl.search(line)
        if m_type and not re.search(r'\bextern\s+"C"', line):
            findings.append(Finding(
                str(path), idx, "R13", "WARN",
                f"类型名 `{m_type.group(1)}` 应使用大骆驼峰（UpperCamelCase）"
            ))
        m_using = re_using_alias.match(line)
        if m_using:
            findings.append(Finding(
                str(path), idx, "R13", "WARN",
                f"类型别名 `{m_using.group(1)}` 应使用大骆驼峰（UpperCamelCase）"
            ))

        # R19: .cpp 文件作用域 static
        if ext in SOURCE_EXTS and re_file_static.match(line):
            findings.append(Finding(
                str(path), idx, "R19", "WARN",
                ".cpp 文件作用域使用了 static，建议改为放入匿名命名空间 `namespace { ... }`"
            ))

        # R22: lambda 变量缺少 _func 后缀
        m_lam = re_lambda_var.search(line)
        if m_lam:
            var = m_lam.group(1)
            if not var.endswith("_func") or not re.match(r'^[a-z][a-z0-9_]*_func$', var):
                findings.append(Finding(
                    str(path), idx, "R22", "WARN",
                    f"lambda 变量 `{var}` 应使用小写下划线 + `_func` 后缀"
                ))

        # R28: 生产源码禁止直接使用 std::cout / std::cerr / printf
        if not skip_raw_log and re_raw_log.search(line):
            findings.append(Finding(
                str(path), idx, "R28", "WARN",
                "生产源码检测到 std::cout / std::cerr / printf，应改用 tbox LogInfo/LogWarn/LogNotice/LogErr/LogDbg/LogTrace 宏"
            ))

    # 多行检查
    full_clean = "\n".join(clean_lines)

    # R6: 仅 return true 的 onStart / onInit
    for m in re.finditer(r'\bon(?:Start|Init)\s*\([^)]*\)\s*(?:override\s*)?\{\s*return\s+true\s*;\s*\}', full_clean):
        lineno = full_clean[: m.start()].count("\n") + 1
        findings.append(Finding(
            str(path), lineno, "R6", "WARN",
            "检测到仅 `return true;` 的 onStart/onInit，若基类非纯虚且无副作用应删除"
        ))

    # R23: toJson() 首条语句是否调用基类 ::toJson(
    for m in re.finditer(r'\b\w+::toJson\s*\([^)]*\)\s*(?:const\s*)?\{', full_clean):
        lineno = full_clean[: m.start()].count("\n") + 1
        body_start = m.end()
        # 取函数体前 240 字符检查第一条有效语句
        snippet = full_clean[body_start : body_start + 240].lstrip()
        first_stmt = snippet.split(";", 1)[0]
        if "::toJson(" not in first_stmt:
            findings.append(Finding(
                str(path), lineno, "R23", "HIGH",
                "toJson() 首条语句未调用直接基类的 `::toJson(js)`（如 `tbox::main::Module::toJson(js)` 或 `SubModule::toJson(js)`）"
            ))

    # R5: 继承 main::Module / SubModule 但未出现 toJson
    if ext in HEADER_EXTS and re.search(r':\s*public\s+(?:tbox::main::)?(?:Module|SubModule)\b', full_clean):
        if "toJson" not in full_clean:
            findings.append(Finding(
                str(path), 1, "R5", "INFO",
                "检测到 Module/SubModule 派生类未声明 toJson()，若有成员变量建议实现"
            ))

    return findings


def main() -> int:
    parser = argparse.ArgumentParser(description="CC C++ 静态规范检查脚本")
    parser.add_argument("paths", nargs="*", help="要检查的文件或目录")
    parser.add_argument("--diff", nargs="?", const="HEAD", default=None, help="只检查相对指定 git ref（默认 HEAD）的改动文件")
    args = parser.parse_args()

    if args.diff is None and not args.paths:
        parser.print_help()
        return 2

    files = collect_files(args.paths, args.diff)
    if not files:
        print("[OK] 未找到需要检查的 C++ 文件。")
        return 0

    all_findings: List[Finding] = []
    for f in files:
        all_findings.extend(check_file(f))

    if not all_findings:
        print(f"[OK] 已扫描 {len(files)} 个文件，未发现脚本覆盖范围内的候选问题。")
        return 0

    high_cnt = sum(1 for x in all_findings if x.severity == "HIGH")
    warn_cnt = sum(1 for x in all_findings if x.severity == "WARN")
    info_cnt = sum(1 for x in all_findings if x.severity == "INFO")

    print(f"扫描文件: {len(files)} | 候选问题: {len(all_findings)} (HIGH={high_cnt}, WARN={warn_cnt}, INFO={info_cnt})\n")
    for item in all_findings:
        print(f"{item.path}:{item.line} [{item.rule}][{item.severity}] {item.message}")

    return 1 if (high_cnt + warn_cnt) > 0 else 0


if __name__ == "__main__":
    sys.exit(main())
