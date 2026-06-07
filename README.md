# 推箱子智能视觉小车

- 赛事:第二十一届全国大学生智能汽车竞赛
- 组别:智能视觉
- 队名:西科视觉九队

## 简介

本仓库为比赛项目代码,基于 RT1064 + RT-Thread,实现推箱子智能视觉组别
三种赛题(Classic / Semantic / Bomb)的自动求解。

## 比赛版本快照

省赛 (2026-06-04 ~ 2026-06-05) 三个比赛版本已打 tag 保留在本仓库,
方便后续对照、调参复现、赛后复盘。

- 基底: `73774ee` (4-move-vision 比赛前最后冻结点)
- 对应桌面文件夹: `D:\Desktop\yusai`, `juesai`, `juesai2` (保留未动)
- 当前 `main` 分支对齐 `yusai` (v0.2.0-prelim, 2026-06-07 决定)
- 旧 main 已存档在 `archive/main-pre-yusai-2026-06-07` 分支 (含 6 个 post-race 实验 commit)

| Tag | 比赛轮次 | 日期 | 分支 | 现场微调重点 |
|---|---|---|---|---|
| `v0.2.0-prelim` | 预赛 | 2026-06-04 | `comp/yusai-2026-06-04` | 基础调参 (solver / serial / speed_control) |
| `v0.2.0-final1` | 决赛第一轮 | 2026-06-05 | `comp/juesai-2026-06-05` | 加 motion_model.c 物理参数调整 |
| `v0.2.0-final2` | 决赛第二轮 | 2026-06-05 | `comp/juesai2-2026-06-05` | solver 二次调整 + CHANGELOG 现场手记 |

### 查看历史版本

```bash
# 切到预赛版 (切到 tag 后会进入 detached HEAD, 看代码不修改)
git checkout v0.2.0-prelim
git checkout v0.2.0-final1
git checkout v0.2.0-final2

# 回到主分支
git checkout main

# 看旧 main (含 post-race 实验, 2026-06-07 之前的状态)
git checkout archive/main-pre-yusai-2026-06-07
```

### 两两源码差异

`__sdbg_repro/competition_versions/diff_reports/` 下有 4 份
精确到每一行的源码 (`.c` / `.cpp` / `.h`) diff 报告:

- `yusai_vs_juesai.md` — 预赛 ↔ 决赛第一轮
- `yusai_vs_juesai2.md` — 预赛 ↔ 决赛第二轮
- `juesai_vs_juesai2.md` — 决赛第一轮 ↔ 决赛第二轮
- `main_vs_yusai.md` — 当前 main ↔ 预赛 (基本为空, 因为 main = yusai)

## 构建

使用 Keil MDK 打开 `Project/MDK/RT106X.uvoptx`,编译后烧录到 RT1064 开发板。

## 许可证

[Apache License 2.0](./LICENSE)
