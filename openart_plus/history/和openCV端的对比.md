OpenCV 端代码 (`main.py`) 与 OpenMV 端代码 (`vision2_openmv.py`) 的功能对比与实现文档如下。

该文档详细解释了 PC 端 (OpenCV) 的算法逻辑，以及我在 OpenMV (MicroPython) 上为实现相同功能所做的对应开发工作。

### 1. 核心流程概览

两端的处理流程高度一致，遵循 **“预处理 -> 地图定位 -> 透视变换 -> 网格分类 -> 结果修正”** 的管道。

| 步骤 | OpenCV (PC端) 功能 | OpenMV (嵌入式端) 对应实现 |
| :--- | :--- | :--- |
| **1. 图像预处理** | `preprocess`：分割屏幕（取左侧60%），高斯模糊，CLAHE 增强对比度。 | **硬件层处理**：直接通过 `sensor` 设置窗口，`lens_corr` 畸变校正。无复杂模糊/CLAHE以节省算力。 |
| **2. 地图定位** | `find_map_quad_by_walls`：基于颜色分割找墙体轮廓，拟合四边形，通过内部蓝色比例和边缘墙体比例评分。 | `find_map_corners` & `score_rect`：使用 `img.find_rects` 找矩形，通过**点采样**计算内部蓝色率和边缘墙体率。 |
| **3. 空间映射** | `cv2.getPerspectiveTransform` + `cv2.warpPerspective`：生成透视变换后的正视图。 | `proj_from_corners` + `map_uv_to_xy`：**手写 8x8 线性方程组求解器**计算单应性矩阵，实现从网格坐标(u,v)到图像坐标(x,y)的反向映射。 |
| **4. 网格分类** | `process_frame` 循环：裁剪每个格子的 ROI，统计各颜色像素数量，取最大者。 | `classify_cell`：在每个格子内生成 **3x3 采样点**，通过采样点的颜色投票决定类型。 |
| **5. 修正与吸附** | `_snap_static_objects_to_cells`：检测物体轮廓，强制覆盖网格结果（防止物体跨格被切分）。 | `snap_blobs_to_cells`：使用 `img.find_blobs` 找色块，计算质心并**吸附**到最近的网格中心。 |

---

### 2. 详细函数对照与实现解析

#### 2.1 地图搜索与评分
**OpenCV (`find_map_quad_by_walls`)**:
*   **原理**：先生成墙体掩膜 (Mask)，找轮廓，近似多边形。
*   **评分**：计算矩形度、长宽比、内部是否为蓝地板、边缘一圈是否为墙。

**OpenMV 实现 (`find_map_corners`, `score_rect`)**:
*   **`find_map_corners`**: 利用 OpenMV 内置的 `find_rects` 快速锁定候选四边形。
*   **`score_rect` (我所做的核心实现)**:
    *   **采样优化**：由于无法像 OpenCV 那样做全图 Mask 运算，我设计了“采样探针”。
    *   **内部探针**：在矩形内部生成 8x8 或 10x10 的网格点，判断是否为蓝色（LAB阈值）。
    *   **边缘探针**：在矩形边框上生成采样点，判断是否为高亮墙体。
    *   **实现代码**：见 `vision2_openmv.py` 第 253-320 行。

#### 2.2 透视变换与坐标映射
**OpenCV (`cv2.warpPerspective`)**:
*   **原理**：直接将图像扭曲成正方形，然后在正方形图上切分网格。

**OpenMV 实现 (`proj_from_corners`, `map_uv_to_xy`)**:
*   **挑战**：OpenMV 内存极小，无法存储一张完整的“扭曲后”的高清大图。
*   **解决方案 (虚拟映射)**：不真的扭曲图像，而是计算坐标映射关系。
*   **`solve_8x8`**: 手写的高斯消元法求解器，解出透视变换矩阵 H。
*   **`map_uv_to_xy`**: 输入网格坐标 (Row, Col)，输出原始图像上的 (x, y)。
*   **优势**：零内存开销，直接在原图上读取像素。
*   **实现代码**：见 `vision2_openmv.py` 第 151-221 行。

#### 2.3 网格分类 (核心识别逻辑)
**OpenCV (像素统计)**:
*   **原理**：裁剪出每个格子的图片，统计哪种颜色的像素最多。

**OpenMV 实现 (`classify_cell`)**:
*   **`classify_cell` (混合采样法)**:
    *   **Grid Sampling**：在逻辑网格内生成 3x3 个采样点。
    *   **Inverse Mapping**：用 `map_uv_to_xy` 算出这些点在原图的位置。
    *   **Color Check**：读取这些点的 LAB 值，判定颜色。
    *   **Voting (投票)**：
        *   最近的修改中，我加入了**优先级逻辑**：只要采样点中有 ≥2 个点是黄色(箱子)或粉色(终点)，就直接判定为物体，不再理会地面的票数。这解决了“箱子被地面吃掉”的问题。
*   **实现代码**：见 `vision2_openmv.py` 第 342-431 行。

#### 2.4 物体修正 (Blob Snapping)
**OpenCV (`_snap_static_objects_to_cells`)**:
*   **原理**：如果网格识别结果不准，但全图轮廓检测到了物体，就强制把该物体所在的网格改写。

**OpenMV 实现 (`snap_blobs_to_cells`)**:
*   **原理**：为了弥补采样法可能漏掉小物体的缺陷。
*   **逻辑**：
    1.  调用 `img.find_blobs` 全局搜索黄色和粉色色块（阈值已大幅放宽）。
    2.  计算色块中心 (cx, cy)。
    3.  遍历所有网格中心，找到距离最近的格子。
    4.  如果该格子不是墙，强制写入 `$` (箱子) 或 `.` (终点)。
*   **实现代码**：见 `vision2_openmv.py` 第 446-466 行及 `build_board` 中的调用。

---

### 3. 当前 OpenMV 版本的针对性优化

针对您刚才提到的“识别不全”问题，我在 `vision2_openmv.py` 中做了以下 OpenCV 版本不需要做的特殊调整（因为 OpenCV 算力强，容错率高）：

1.  **LAB 阈值放宽**：OpenCV 使用 HSV，OpenMV 使用 LAB。我调整了 LAB 阈值，使其对光照变化的容忍度比 OpenCV 更高。
2.  **激进的 Blob 检测**：在 `build_board` 中，我将 `find_blobs` 的像素阈值降到了 **5像素**（OpenCV 通常过滤掉小轮廓）。这是为了在嵌入式低分辨率下也能抓住远处的箱子。
3.  **多级回退机制 (`try_detect`)**：
    *   先尝试 `aggressive=False`（标准模式）。
    *   如果失败（围墙不闭合），自动切换 `aggressive=True`（降低矩形评分要求，放宽墙体判定）。
    *   这模拟了 OpenCV 中的 `_retry_aggressive` 逻辑。

### 总结
`vision2_openmv.py` 是 `main.py` 的**轻量化、低内存、零拷贝**移植版本。它通过**数学计算（坐标映射）代替图像变换**，通过**离散采样代替全图扫描**，在有限的硬件资源上实现了与 PC 端近乎一致的识别逻辑。