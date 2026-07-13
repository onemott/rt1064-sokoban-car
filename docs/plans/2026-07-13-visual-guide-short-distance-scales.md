# Visual Guide Short-Distance Scales Implementation Plan

> **For Claude:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 为整次高层视觉动作增加“首次有效 ABS 欧氏距离不超过可调阈值”分档，并让短距离动作独立使用三段视觉引导比例系数。

**Architecture:** 动作开始后仍沿用现有目标匹配和跨重入状态；首次取得有效 ABS 时，计算目标与 ABS 起点的网格欧氏距离并只锁存一次短/长距离分类。比例选择 helper 同时接收段序号和锁存分类，短距离读取新增三段宏，其他动作继续读取现有三段宏。

**Tech Stack:** C、RT-Thread、ARMCLANG/Keil MDK、PowerShell、Git worktree

---

### Task 1: 增加短距离参数面与动作级锁存状态

**Files:**
- Modify: `Project/CODE/motion_model.h:236`
- Modify: `Project/CODE/motion_model.c:609`
- Modify: `Project/CODE/motion_model.c:819`
- Modify: `Project/CODE/motion_model.c:841`

**Step 1: 验证新参数当前不存在**

Run:

```powershell
rg -n "VIS_GUIDE_SHORT_DISTANCE_MAX_GRID|VIS_GUIDE_SHORT_SEGMENT_SCALE|distance_classified|short_distance_mode" Project/CODE/motion_model.h Project/CODE/motion_model.c
```

Expected: 无匹配，证明静态契约尚未实现。

**Step 2: 增加可调阈值和三段短距离系数**

在现有 `VIS_GUIDE_SEGMENT_SCALE_1/2/3` 后新增：

```c
#define VIS_GUIDE_SHORT_DISTANCE_MAX_GRID (2.0f)
#define VIS_GUIDE_SHORT_SEGMENT_SCALE_1   (VIS_GUIDE_SEGMENT_SCALE_1)
#define VIS_GUIDE_SHORT_SEGMENT_SCALE_2   (VIS_GUIDE_SEGMENT_SCALE_2)
#define VIS_GUIDE_SHORT_SEGMENT_SCALE_3   (VIS_GUIDE_SEGMENT_SCALE_3)
```

阈值是网格欧氏距离；三个短距离系数默认继承当前系数，不改变默认行为，用户后续可分别改为数值。

**Step 3: 扩展动作状态并完整复位**

在 `VisualGuideActionState` 增加：

```c
uint8_t distance_classified;
uint8_t short_distance_mode;
```

`visual_guide_action_reset_locked()` 和 `visual_guide_action_begin_locked()` 都显式清零，防止上一动作的距离分类被下一动作继承。

**Step 4: 让比例 helper 支持两组系数**

把 helper 改为：

```c
static float visual_guide_get_segment_scale(int segment_index_1based,
                                            uint8_t short_distance_mode)
```

短距离分支按段返回 `VIS_GUIDE_SHORT_SEGMENT_SCALE_1/2/3`；否则保留原 `VIS_GUIDE_SEGMENT_SCALE_1/2/3` 选择逻辑。

**Step 5: 静态验证状态和宏完整**

Run:

```powershell
rg -n -C 2 "VIS_GUIDE_SHORT_DISTANCE_MAX_GRID|VIS_GUIDE_SHORT_SEGMENT_SCALE|distance_classified|short_distance_mode" Project/CODE/motion_model.h Project/CODE/motion_model.c
```

Expected: 阈值与三段宏各一组，两个状态字段在定义、开始和复位路径均有明确赋值。

### Task 2: 首次有效 ABS 锁存距离分类并用于整次动作

**Files:**
- Modify: `Project/CODE/motion_model.c:3378`

**Step 1: 在有效 ABS 后、比例选择前完成一次性分类**

用现有 `snap.abs_row/abs_col` 和目标计算：

```c
const float action_diff_row = tgt_row_f - snap.abs_row;
const float action_diff_col = tgt_col_f - snap.abs_col;
const float action_distance_grid = sqrtf(action_diff_row * action_diff_row +
                                         action_diff_col * action_diff_col);
```

仅当 `distance_classified == 0` 时写入：

```c
short_distance_mode =
    action_distance_grid <= VIS_GUIDE_SHORT_DISTANCE_MAX_GRID ? 1u : 0u;
distance_classified = 1u;
```

随后从动作状态读取锁存值。后续视觉段或同目标重入不再按剩余距离重判。

**Step 2: 使用锁存分类选择比例**

把原调用改为：

```c
float scale = visual_guide_get_segment_scale(current_segment_index,
                                             short_distance_mode);
```

该值继续进入原 `step_cm_x/step_cm_y`、轴锁、段目标和运动闭环，不改变后续控制结构。

**Step 3: 增加一次性分类日志**

首次分类时输出动作距离、阈值和 `SHORT/CURRENT` 系数组，便于 COM8 确认边界行为；现有每段比例日志保留。

**Step 4: 检查所有调用点**

Run:

```powershell
rg -n -C 5 "visual_guide_get_segment_scale|VIS_GUIDE_SHORT_DISTANCE_MAX_GRID|SHORT|CURRENT" Project/CODE/motion_model.c
```

Expected: helper 只有一个调用点；距离分类发生在有效 ABS 后且早于比例计算；没有在段后复检或重入路径重新分类。

### Task 3: 文档、构建与提交

**Files:**
- Modify: `CHANGELOG.md`

**Step 1: 顶插变更记录**

记录新增阈值宏、三段短距离比例、首次 ABS 锁存语义、默认零行为变化和板测边界。

**Step 2: 执行静态质量检查**

Run:

```powershell
git diff --check
rg -n "VIS_GUIDE_SEGMENT_SCALE_[123]|VIS_GUIDE_SHORT_SEGMENT_SCALE_[123]|VIS_GUIDE_SHORT_DISTANCE_MAX_GRID" Project/CODE/motion_model.h Project/CODE/motion_model.c
```

Expected: `git diff --check` 无输出；每个宏定义和消费者数量符合设计。

**Step 3: 强制全量构建**

Run:

```powershell
& 'D:\UniSoftware\Keil_v5\UV4\UV4.exe' -r 'Project\MDK\RT106X.uvprojx' -o "$env:TEMP\rt106x-vis-guide-short-scales-build.log"
Get-Content "$env:TEMP\rt106x-vis-guide-short-scales-build.log"
```

Expected: ARMCLANG V6.24 构建结束为 `0 Error(s), 0 Warning(s)`。

**Step 4: 执行新增代码路径四项核对**

1. 决策块数值：`dr/dc` 都是目标减首次 ABS，单位均为格，欧氏距离与阈值同单位。
2. helper 选档：段号语义不变，仅增加动作级短距离组选择。
3. global 残留：没有新增跨线程 global；动作状态在 reset/begin 均清零。
4. 流程结构：所有方向、轴锁与 fallback 共用同一分类和比例 helper，没有方向专属分支。

**Step 5: 提交实现**

提交 `motion_model.h`、`motion_model.c` 和 `CHANGELOG.md`；提交说明必须注明未修改现有系数值，短距离宏默认继承当前值。

