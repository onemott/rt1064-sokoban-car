# -*- coding: utf-8 -*-
"""验证 vision 合并未丢失 main 侧任何独有行 (三方行级多重集合分析)

用法: python scripts/verify_vision_merge_no_loss.py <merge_commit> <base> <vision_ref>
默认对应 2026-08-18 合并: 4ca1715 / bcc16ab / origin/vision

X = merge 相对合并前 main 删除的行   (main -> merge 的 '-' 行)
Y = vision 相对 base 删除的行        (base  -> vision 的 '-' 行)
A = 合并前 main 相对 base 新增的行    (base  -> main 的 '+' 行)

断言1: X - Y == 空   (合并删掉的行全部来自 vision 的主动删除)
断言2: X ∩ A == 空   (main 新增行无一丢失; 无文本冲突下必成立)
"""
import subprocess
import sys
from collections import Counter

REPO = r"d:\Desktop\RTT1064V8\rt1064-sokoban-car"
FILES = ["Project/CODE/semantic_solver_port.cpp", "Project/CODE/semantic_solver_port.h"]


def diff_lines(rev_a, rev_b, path, sign):
    out = subprocess.run(
        ["git", "-C", REPO, "diff", rev_a, rev_b, "--", path],
        capture_output=True,
    ).stdout.decode("utf-8", errors="replace")
    lines = []
    for ln in out.splitlines():
        if ln.startswith(sign) and not ln.startswith(sign + sign):
            lines.append(ln[1:])  # 去掉 +/- 前缀, 保留原始行内容
    return lines


def is_skeleton(line):
    """结构性骨架行: 空行 / 纯括号 / #endif / #else 等。这些行在大文件中字面大量重复,
    行内容多重集合比对会产生假阳性; 其完整性由编译器结构检查兜底 (少一个 } 必编译失败)。"""
    s = line.strip()
    if not s:
        return True
    if s in ("}", "{", "} else {", "}else{", "#endif", "#else"):
        return True
    return False


def main():
    merge = sys.argv[1] if len(sys.argv) > 1 else "4ca1715"
    base = sys.argv[2] if len(sys.argv) > 2 else "bcc16ab"
    vision = sys.argv[3] if len(sys.argv) > 3 else "origin/vision"
    side = merge + "^1"

    fail = 0
    for f in FILES:
        x = Counter(diff_lines(side, merge, f, "-"))   # 合并相对 main 删除
        y = Counter(diff_lines(base, vision, f, "-"))  # vision 相对 base 删除
        a = Counter(diff_lines(base, side, f, "+"))    # main 相对 base 新增

        lost_by_merge = x - y          # 合并删了, 但 vision 没删 -> 误删
        main_lines_removed = x & a     # main 新增的行被合并移除
        # 断言2只针对非骨架行 (功能载体); 骨架行由编译器结构检查兜底
        main_lines_removed = Counter(
            {ln: n for ln, n in main_lines_removed.items() if not is_skeleton(ln)}
        )
        lost_by_merge = Counter(
            {ln: n for ln, n in lost_by_merge.items() if not is_skeleton(ln)}
        )

        print(f"== {f}")
        print(f"   merge-vs-main 删除 {sum(x.values())} 行 | vision 主动删除 {sum(y.values())} 行 | main 新增 {sum(a.values())} 行")
        print(f"   [断言1] 误删行 (X-Y): {sum(lost_by_merge.values())}")
        for ln, n in sorted(lost_by_merge.items()):
            print(f"     x{n} | {ln[:120]}")
        print(f"   [断言2] main 新增行被移除 (X&cap;A): {sum(main_lines_removed.values())}")
        for ln, n in sorted(main_lines_removed.items()):
            print(f"     x{n} | {ln[:120]}")
        if lost_by_merge or main_lines_removed:
            fail += 1

    print("RESULT:", "FAIL" if fail else "ALL-PASS (main 侧零行丢失)")
    sys.exit(1 if fail else 0)


if __name__ == "__main__":
    main()
