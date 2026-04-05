# 项目交接文档（给下一个 AI）

## 1. 项目目标与当前状态

本项目用于从游戏画面中识别左侧 2D 地图，并输出固定尺寸的栅格地图（12 行 × 16 列）以及小车的连续坐标与朝向。

核心目标：

- 只关注被黑灰色围墙完整闭合的地图区域（忽略右侧第一视角画面）。
- 对 map2.png / map3.png / map1.png 等样例图，可稳定生成完整四边围墙的 12×16 栅格（外边框必须连续为 wall/#）。
- 在生成 map.txt 前增加外边框逻辑校验：若任一边不是连续墙体，自动触发“更激进的墙体矩形检测”重试一次。
- 强化围墙识别鲁棒性：在墙体候选轮廓上增加“矩形角点数量=4”和“围墙环带覆盖率”判据，过滤破损或非矩形边框。
- 通过左侧裁剪、最大轮廓选择与比例裁剪，避免把第一视角侧的蓝色地面残留带入地图。

## 2. 目录结构与关键产物

- main.py：主入口与核心算法实现（静态图片识别 + 实时窗口识别）。
- requirements.txt：Python 依赖（opencv-python、numpy、mss、pygetwindow、pyautogui）。
- map1.png / map2.png / map3.png / map1pro.jpg：静态测试样例。
- grid_result.png：运行 main.py 处理静态图片后的可视化输出（带网格与符号）。
- map.txt：运行 main.py 时输出的栅格地图文本与小车位姿。
- debug_grid_alignment.py：用于调试蓝色区域轮廓、凸包与透视映射的辅助脚本。
- untitled_2.py：一份 OpenMV/嵌入式侧的视觉草稿代码（阈值与网格相关逻辑），与 Python 版主流程相对独立。
- debug_*.png：调试中间产物（用于观察 mask/对齐效果）。

## 3. 如何运行与验证

安装依赖：

```bash
pip install -r requirements.txt
```

静态图片识别：

```bash
D:\anaconda3\python main.py map2.png
```

运行后会生成：

- grid_result.png：带 12×16 网格的可视化结果。
- map.txt：第一行是 Car: x y orientation，后续 12 行是 16 列字符地图。

实时识别：

```bash
D:\anaconda3\python main.py
```

默认通过窗口标题 "Game Window" 抓取屏幕并显示实时识别窗口（见 main.py 内 run_realtime）。

外边框校验的验证口径（关键）：

- map.txt 的 12×16 地图最外圈必须全为 #（四条边都要全是 #）。
- 若出现某一侧不是 #，代码会自动触发一次更激进参数重试，直到通过或失败返回。

## 4. 核心设计：地图识别假设

项目对“地图区域”的强假设（用于区分地图与第一视角）：

- 地图在画面左侧（预处理只取左侧 60% 宽度）。
- 地图区域被黑灰色围墙完整闭合，且近似矩形。
- 地图内地面是蓝色（用于辅助定位），围墙是低饱和度灰色（用于提取墙体矩形）。
- 最终输出固定为 12×16（包含外圈 1 格墙体；内圈蓝色地面区域对应 10×14 的逻辑空间）。

## 5. 算法流程（按 main.py 代码路径）

入口：

- MapRecognizer.detect_objects(image_path) 读取图片并调用 process_frame(save_map=True)。
- process_frame() 是单帧处理主函数，最终返回 display_img 与 grid_map。

### 5.1 预处理与对齐（MapRecognizer.preprocess）

1. 只取左侧区域：w_split = int(w * 0.60)，只在 left_half 上做地图定位与透视。
2. HSV 蓝色掩膜：get_color_mask('blue') + 开闭运算去噪。
3. 优先走“围墙矩形检测”：
   - find_map_quad_by_walls(hsv, mask_blue, aggressive_wall)
   - 若找到围墙矩形，直接透视矫正到固定大小并旋转 90° CCW，作为 map_roi_rectified。
4. 若围墙矩形未找到，走“蓝色地面凸包 + 透视”：
   - 取蓝色 mask 的最大有效轮廓（避免把右侧第一视角蓝色碎片合并进来）。
   - 对凸包做 approxPolyDP（4 点则用四点透视，非 4 点则 minAreaRect 兜底）。
   - 透视后对结果使用 auto_crop_map_content 自动裁剪非黑区域，并强制宽高比接近 12:16。
   - 最终同样旋转 90° CCW 得到栅格坐标系一致的输出。

### 5.2 颜色/对象识别与栅格化（MapRecognizer.process_frame）

1. 对 preprocess 得到的 processed_img 转 HSV。
2. 生成颜色 mask：
   - blue/yellow/purple/cyan/green/red（red 使用双区间）。
3. 墙体识别：
   - find_walls：将“非地面/非物体且非黑背景”的像素作为 wall_candidate。
4. 小车连续位姿：
   - 全局合并 cyan+green 得到车的质心 (cx, cy)，映射到连续栅格坐标 (grid_x, grid_y)。
   - 通过 cyan（车头）与 green（车尾）的质心相对方向推断 Up/Down/Left/Right。
5. 单元格分类：
   - 每格只统计中心区域（内缩 25%）以减少相邻格串扰。
   - 选择像素数最多的 mask 作为该格类型，之后再做阈值与 Floor 规则修正。
6. 外边框逻辑校验 + 自动重试：
   - border_is_all_walls(grid_map) 同时检查上/下/左/右四条边是否都是 wall。
   - 若失败且尚未重试，则递归调用 process_frame(..., _retry_aggressive=True)，使 preprocess 的围墙检测更宽松。

### 5.3 输出（MapRecognizer.save_map_to_file）

- map.txt 第一行写入 Car: x y orientation（若检测到车）。
- 地图字符映射：wall=#，yellow=$，purple=.，red=*，Floor=-。
- 写入时将 Car 单元格替换为 -（假设车位于地面）。

## 6. 围墙鲁棒性与“只识别闭合地图”的关键点

目前区分地图区域与第一视角的核心策略是“围墙闭合 + 形状一致”：

- 只对左半边做候选提取（从源头隔离第一视角）。
- 围墙矩形检测（find_map_quad_by_walls）会：
  - 先从低饱和度灰色范围生成 wall_mask，再排除蓝色地面 mask_blue。
  - 对候选轮廓做凸包近似，要求 approxPolyDP 结果必须为 4 个角点。
  - 使用 minAreaRect 的面积比、宽高比筛选“足够像矩形”的候选。
  - 在矩形外沿构造“环带”（dilate - erode），要求环带中墙体像素占比达到阈值（围墙纹理一致性/连续性）。
- 最终输出前用 border_is_all_walls 做四边硬性校验，不通过则触发更激进的围墙检测参数重试。

## 7. 常见问题与排查路径

- 识别到了右侧第一视角的蓝色：
  - 优先检查 preprocess 是否仍然只使用 left_half（w_split = 0.60）。
  - 检查 auto_crop_map_content 的宽高比裁剪逻辑（current_ratio > 12/16 时会裁掉右侧）。
- map.txt 外边框出现断裂（某侧不是 #）：
  - border_is_all_walls 会触发一次 aggressive 重试；如果仍失败，重点调 find_map_quad_by_walls 的灰墙 HSV 范围与 ring_wall_ratio 阈值。
  - 也可以观察 debug_*.png 或直接保存 wall_mask、mask_blue 进行可视化定位误差来源。
- 小车朝向不稳定：
  - cyan/green 阈值可能不适配当前截图色彩，需调整 self.colors 中 cyan/green 的 HSV 范围或 mask 清理核大小。

## 8. 环境备注

- 本仓库主要是 Python/OpenCV 方案；若后续需要对接嵌入式 Keil 工程，Keil 路径固定为 D:\UniSoftware\Keil_v5\UV4。

