#!/usr/bin/env bash
# CC C++ 格式化脚本：基于本 skill 目录下的 .clang-format，兼容 clang-format 12+。
# 用法：
#   format_cc.sh --diff [base-ref]        # 只格式化 git diff 改动行（默认 HEAD，含工作区与暂存区）
#   format_cc.sh --check <file|dir...>    # 只检查格式差异，不修改文件（有差异返回非 0）
#   format_cc.sh <file|dir...>            # 原地格式化指定 C++ 文件或目录

set -euo pipefail

SCRIPT_PATH="$(readlink -f "${BASH_SOURCE[0]}")"
SCRIPT_DIR="$(cd "$(dirname "${SCRIPT_PATH}")" && pwd)"
SKILL_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
STYLE_FILE="${SKILL_DIR}/.clang-format"
ASSUME_FILE="${SKILL_DIR}/_style_anchor.cpp"

# 自动选择可用的 clang-format（高版本优先）
CLANG_FORMAT=""
for bin in clang-format clang-format-18 clang-format-17 clang-format-16 clang-format-15 clang-format-14 clang-format-13 clang-format-12; do
  if command -v "${bin}" >/dev/null 2>&1; then
    CLANG_FORMAT="${bin}"
    break
  fi
done

if [[ -z "${CLANG_FORMAT}" ]]; then
  echo "[ERROR] 未找到 clang-format（已尝试 clang-format 及 12-18 版本）" >&2
  exit 127
fi

CLANG_FORMAT_DIFF=""
for bin in clang-format-diff clang-format-diff-18 clang-format-diff-17 clang-format-diff-16 clang-format-diff-15 clang-format-diff-14 clang-format-diff-13 clang-format-diff-12; do
  if command -v "${bin}" >/dev/null 2>&1; then
    CLANG_FORMAT_DIFF="${bin}"
    break
  fi
done

# 将 .clang-format 转为单行 inline YAML，供 clang-format-diff 兼容 12+ 版本
build_inline_style() {
  python3 - "${STYLE_FILE}" <<'PY'
import sys

lines = []
with open(sys.argv[1], "r", encoding="utf-8") as fh:
    for raw in fh:
        s = raw.split("#", 1)[0].rstrip()
        if not s or s in ("---", "..."):
            continue
        lines.append(s)

top = []
sub_key = None
sub_items = []

def flush_sub():
    global sub_key, sub_items
    if sub_key is not None:
        top.append(f"{sub_key}: {{{', '.join(sub_items)}}}")
        sub_key = None
        sub_items = []

for line in lines:
    if line.startswith("  ") and sub_key is not None:
        sub_items.append(line.strip())
    else:
        flush_sub()
        if line.endswith(":"):
            sub_key = line[:-1].strip()
            sub_items = []
        else:
            top.append(line.strip())
flush_sub()
print("{" + ", ".join(top) + "}")
PY
}

format_stream() {
  local file="$1"
  "${CLANG_FORMAT}" --style=file --assume-filename="${ASSUME_FILE}" < "${file}"
}

format_inplace() {
  local file="$1"
  local tmp
  tmp="$(mktemp "${file}.fmt.XXXXXX")"
  if format_stream "${file}" > "${tmp}"; then
    if ! cmp -s "${file}" "${tmp}"; then
      mv "${tmp}" "${file}"
    else
      rm -f "${tmp}"
    fi
  else
    rm -f "${tmp}"
    return 1
  fi
}

usage() {
  cat <<EOF
用法:
  $(basename "$0") --diff [base-ref]      只格式化 git diff 改动行（默认对比 HEAD）
  $(basename "$0") --check <path...>      只检查不修改，存在格式差异时退出码为 1
  $(basename "$0") <path...>              原地格式化指定 C++ 文件或目录

当前使用: ${CLANG_FORMAT}
配置文件: ${STYLE_FILE}
EOF
}

if [[ $# -eq 0 || "$1" == "-h" || "$1" == "--help" ]]; then
  usage
  exit 0
fi

MODE="inplace"
if [[ "$1" == "--diff" ]]; then
  MODE="diff"
  shift
elif [[ "$1" == "--check" ]]; then
  MODE="check"
  shift
fi

if [[ "${MODE}" == "diff" ]]; then
  BASE_REF="${1:-HEAD}"
  if ! git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    echo "[ERROR] 当前目录不是 git 仓库，无法使用 --diff" >&2
    exit 1
  fi
  if [[ -n "${CLANG_FORMAT_DIFF}" ]]; then
    INLINE_STYLE="$(build_inline_style)"
    git diff -U0 --no-color "${BASE_REF}" -- '*.h' '*.hpp' '*.c' '*.cc' '*.cpp' '*.cxx' \
      | "${CLANG_FORMAT_DIFF}" -p1 -i -binary "${CLANG_FORMAT}" -style="${INLINE_STYLE}"
    echo "[OK] 已使用 ${CLANG_FORMAT_DIFF} 增量格式化相对 ${BASE_REF} 的改动行。"
  else
    mapfile -t CHANGED_FILES < <(git diff --name-only --diff-filter=ACMR "${BASE_REF}" -- '*.h' '*.hpp' '*.c' '*.cc' '*.cpp' '*.cxx')
    if [[ ${#CHANGED_FILES[@]} -eq 0 ]]; then
      echo "[OK] 相对 ${BASE_REF} 无 C++ 改动文件。"
      exit 0
    fi
    for f in "${CHANGED_FILES[@]}"; do
      format_inplace "${f}"
    done
    echo "[OK] 已格式化 ${#CHANGED_FILES[@]} 个改动文件（未找到 clang-format-diff，已按整文件处理）。"
  fi
  exit 0
fi

if [[ $# -eq 0 ]]; then
  echo "[ERROR] 请提供至少一个文件或目录路径" >&2
  usage
  exit 2
fi

# 收集 C++ 文件，默认跳过 third_party / vendor / build
FILES=()
for target in "$@"; do
  if [[ -f "${target}" ]]; then
    FILES+=("${target}")
  elif [[ -d "${target}" ]]; then
    while IFS= read -r -d '' f; do
      FILES+=("${f}")
    done < <(find "${target}" \
      \( -name third_party -o -name vendor -o -name build -o -name .git \) -prune -o \
      -type f \( -name '*.h' -o -name '*.hpp' -o -name '*.c' -o -name '*.cc' -o -name '*.cpp' -o -name '*.cxx' \) \
      -print0)
  else
    echo "[WARN] 路径不存在，跳过: ${target}" >&2
  fi
done

if [[ ${#FILES[@]} -eq 0 ]]; then
  echo "[OK] 未找到需要处理的 C++ 文件。"
  exit 0
fi

if [[ "${MODE}" == "check" ]]; then
  HAS_DIFF=0
  for f in "${FILES[@]}"; do
    if ! diff -u "${f}" <(format_stream "${f}") >/dev/null 2>&1; then
      echo "[FORMAT] ${f}"
      HAS_DIFF=1
    fi
  done
  if [[ ${HAS_DIFF} -ne 0 ]]; then
    echo "[FAIL] 以上文件存在格式差异，可运行 $(basename "$0") <path> 修复。"
    exit 1
  fi
  echo "[OK] ${#FILES[@]} 个文件格式均符合配置。"
  exit 0
fi

for f in "${FILES[@]}"; do
  format_inplace "${f}"
done
echo "[OK] 已使用 ${CLANG_FORMAT} 格式化 ${#FILES[@]} 个文件。"
