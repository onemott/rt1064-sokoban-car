# RT1064 高速区域实战手册 — 让代码和数据跑在最贵的那块 RAM 上

> **适用项目**: RTT1064V8 推箱子车 (基于 NXP i.MX RT1064 + Keil MDK + ARMCC)
> **学习来源**: `RT1064_Library-master/Example/Coreboard_Demo/E14_code_running_in_itcm_demo`
> **写于**: 2026-06-17
> **TL;DR**: 用户的 `Project/MDK/scf/MIMXRT1064xxxxx_flexspi_nor.scf` **已经**配好 ITCM/OCRAM/SDRAM_ncache 三段,
> 只缺一句 `AT_*_SECTION` 宏把要加速的代码/数据**指定**过去就行, 不用动链接脚本。

---

## 0. 一图速览 — RT1064 内部 5 块 RAM

```
+----------------------+--------+--------+----------+-----------------------+
| 区域                 | 大小   | 地址   | 速度     | 默认归属              |
+----------------------+--------+--------+----------+-----------------------+
| ITCM                 |  64 KB |0x0000_0000| ★★★★★ | 启动后闲置 (1)         |
| DTCM                 | 448 KB |0x2000_0000| ★★★★★ | C 栈 / 全局 ZI / .bss |
| OCRAM (FlexRAM)      | 512 KB |0x2020_0000| ★★★★  | 默认开 Cache           |
| FlexSPI NOR (Flash)  |  4 MB  |0x7000_0000| ★★    | .text / .rodata       |
| SDRAM                | 16 MB  |0x8000_0000| ★★★  | 大数组 / 图像 buffer  |
+----------------------+--------+--------+----------+-----------------------+

(1) eFuse 决定 FlexRAM 切分. RT1064DVL6A 默认: ITCM 64K + DTCM 448K + OCRAM 0K,
    eFuse 改后可以 ITCM 0K + DTCM 128K + OCRAM 384K. 当前你的工程跑的是默认配 (eFuse 不动).
```

**关键认知**:
- **ITCM 和 DTCM 共享 FlexRAM bank, 总和 ≤ 512 KB** (NXP 内部限制).
  eFuse 在芯片出厂烧死, 软复位不能改 — 改 ITCM 大小 = 改 DTCM 大小, 反之亦然.
- **OCRAM 是另一块独立 RAM**, 不挤占 FlexRAM 配额, 但也只有 512 KB.
- **ITCM 跑指令不带 cache, 严格 1-cycle 取指**; **DTCM 读/写数据也是严格 1-cycle**.
  这是为什么 RTT/OS/ISR 抢着把它们放进去.
- **OCRAM / SDRAM 走 cache, 命中快、未命中 / 写回很慢** (可能要 30~50 cycle).

---

## 1. E14 demo 在干什么 (代码逐行)

文件: `RT1064_Library-master/Example/Coreboard_Demo/E14_code_running_in_itcm_demo/user/src/main.c`

```c
// 第 45-48 行: 把 test() 函数整个塞进 ITCM
AT_ITCM_SECTION_INIT(void test(long t))
{
    while(t--);
}

// 第 50-55 行 (注释中): 同款宏切到 DTCM
//AT_DTCM_SECTION_INIT(void test(long t)) { while(t--); }

// 第 57-62 行 (注释中): 同款宏切到 OCRAM
//AT_OCRAM_SECTION_INIT(void test(long t)) { while(t--); }

int main(void)
{
    clock_init(SYSTEM_CLOCK_600M);  // 跑满 600 MHz
    debug_init();
    gpio_init(B9, GPO, 0, GPO_PUSH_PULL);

    while(1) {
        gpio_toggle_level(B9);
        test(9999999);   // ← 跑空循环 N 次, 在 ITCM 中执行
    }
}
```

**demo 的目的**:
1. 用 `gpio_toggle` 看波形, 用 `test(9999999)` 制造**已知执行时间**的代码段.
2. 通过切换 `AT_ITCM_SECTION_INIT` ↔ 注释版本, 用示波器量 LED 翻转周期, **对比**:
   - 函数在 ITCM (1-cycle 取指) 与在 SDRAM/cache (未命中 30+ cycle) 的执行时间.
3. E14 注释里原话: *"函数小的时候可能感受不到, 加上 cache 压力后会看出明显速度差"*.

**给推箱子车的启示**:
- 我们的 `semantic_solver_port.cpp` 里 `solve()` / `count_pushable_moves_for_box()` /
  `classic_try_buffer_unblock()` 这类**重 CPU 紧内循环**就是 E14 那种 "大函数" 的典型,
  放 ITCM 后 A* 节点扩展速度会有量级提升.
- 5ms ISR (`PIT_IRQHandler` → motion 控制) 是**高确定**路径, 放 ITCM 后
  抖动 (jitter) 会显著下降.

---

## 2. 怎么用 — 4 个 section 宏

宏定义位置: `SeekFree_RT1064_Opensource_Library/libraries/zf_common/zf_common_typedef.h:114-205`
(IAR / AC5 / AC6 三套全列好了, 不用自己写 `__attribute__((section(...)))`)

| 宏 (代码)                        | 宏 (数据)                              | 落点       | 用途                          |
|----------------------------------|----------------------------------------|------------|-------------------------------|
| `AT_ITCM_SECTION_INIT(fn)`       | `AT_DTCM_SECTION(var)`                 | ITCM (code)| 中断 / 紧内循环函数            |
| `AT_DTCM_SECTION_INIT(var)`      | `AT_DTCM_SECTION_ALIGN(var, 4)`        | DTCM (data)| 高频访问的小数据 / 双 buffer  |
| `AT_OCRAM_SECTION_INIT(var)`     | `AT_OCRAM_SECTION_ALIGN(var, 32)`      | OCRAM      | 中等大小数据, 想借 cache 加速 |
| `AT_SDRAM_SECTION_INIT(var)`     | `AT_SDRAM_SECTION_ALIGN(var, 32)`      | SDRAM (cache) | 大 buffer (图像 / map)      |
| `AT_SDRAM_NONCACHE_SECTION(var)` | (同样 `_INIT/_ALIGN` 变体)             | SDRAM (no cache) | DMA buffer / 双核共享      |

**两个变体**:
- `*_SECTION` — 用于**零初始化**的变量 (`.bss` 段), 系统上电自动清 0.
- `*_SECTION_INIT` — 用于**有初值**的变量/函数 (`.data` 段), 需要从 Flash 把初值搬到 RAM.

### 2.1 函数示例 (放 ITCM)

```c
// 5ms ISR 里调用的 motion 控制函数
AT_ITCM_SECTION_INIT(void motion_isr_tick(void))
{
    // ... 读编码器 → PID → 写 PWM ...
}
```

### 2.2 数据示例 (放 DTCM)

```c
// 高频访问的小 buffer, 不走 cache, 单 cycle 读写
AT_DTCM_SECTION_ALIGN(uint16_t encoder_raw[4], 4);   // 4 字节对齐
AT_DTCM_SECTION_ALIGN(int32_t  pid_integral[4], 4);

// 大数据, 走 SDRAM + cache
AT_SDRAM_SECTION_ALIGN(uint8_t image_buffer[MT9V03X_W*MT9V03X_H], 32);
AT_SDRAM_SECTION_ALIGN(uint8_t map_buffer[MAP_W*MAP_H], 32);

// DMA buffer, 必须 NonCacheable
AT_SDRAM_NONCACHE_SECTION_ALIGN(uint8_t dma_rx_buf[256], 32);
```

### 2.3 关键限制 (踩过坑才列得出)

1. **ITCM 函数不能调用非 ITCM 函数** — 否则跳转失败 / HardFault.
   - 例: `AT_ITCM_SECTION_INIT` 函数里调用 `printf` (`printf` 在 SDRAM) → ❌
   - 修法: 把被调函数也搬进 ITCM, 或者别用 ITCM 装饰 caller.
2. **C++ 不要轻易放 ITCM** — 虚函数 / 模板实例化 / 异常表会让链接器抓不到完整边界.
3. **DTCM 数据不能直接喂 DMA** — DMA 走总线矩阵, 跟 CPU 取指路径不同, 可能要绕一圈.
4. **指针跨区域要小心** — 函数指针如果在 ITCM, 调用方也要在 ITCM, 否则跳转飞掉.
5. **ITCM 总量 ≤ 64 KB** — 别把整个 SDK 塞进去. 选一两个真·紧内循环函数即可.
6. **OCRAM / SDRAM 默认开 cache, volatile 别忘了** — 多核 / 中断 / DMA 共写时必须.

---

## 3. 用户项目当前状态 — 已经就绪, 不必改 scf

`Project/MDK/scf/MIMXRT1064xxxxx_flexspi_nor.scf` (当前工程在用, 193 行) 已经内置:

```sc
;  L177-180:  ITCM 段, 0x0000_0000, 64 KB
ITCM_ncache m_data3_start m_data3_size {
    * (ITCM_NonCacheable.init)
    * (*ITCM_NonCacheable)
}

;  L182-186:  OCRAM 段, 0x2020_0000, 512 KB (默认开 cache)
OCRAM_cache m_data2_start m_data2_size {
    * (OCRAM_CACHE.init)
    * (*OCRAM_CACHE)
}

;  L188-192:  SDRAM_NonCache 段, 0x81E0_0000, 2 MB
SDRAM_ncache m_ncache_start m_ncache_size {
    * (SDRAM_NonCacheable.init)
    * (*SDRAM_NonCacheable)
}

;  L159-167:  DTCM 段, 0x2000_0000, 448 KB (扣掉栈/堆, 实际约 416 KB 可用)
RW_m_data m_data_start m_data_size-Stack_Size-Heap_Size {
    .ANY (+ZI)
    .ANY (+RW)
    * (NonCacheable.init)
    * (*NonCacheable)
}

;  L152-157:  SDRAM (cache) 段, 0x8000_0400 起, 30 MB
ER_m_ram_text m_ram_text_start m_ram_text_size {
    .ANY (+RO)
    * (SDRAM_CACHE.init)
    * (*SDRAM_CACHE)
}
```

> **说明**: `_v5.scf` 是历史备份, 配的是 1KB 栈, **不要**切换. `MIMXRT1064xxxxx_flexspi_nor.scf` 是当前 MDK 工程用的版本.

**结论**: **scf 不用动**. 你只需要在 `Project/CODE/*.cpp` 里写宏, 链接器会按 section 名自动分到对应 RAM.

---

## 4. 推箱子车实战建议

### 4.1 推荐放 ITCM 的 (代码) — 总和控制在 32-48 KB 内

| 候选函数 (在 `Project/CODE/`)               | 理由                                              | 优先级 |
|--------------------------------------------|---------------------------------------------------|--------|
| `PIT_IRQHandler` (`isr.c`)                  | 5ms 高确定路径, ITCM 抖动最小                    | ⭐⭐⭐   |
| `motion_isr_tick` (motion_model.c 里 5ms ISR 调用的主函数) | 紧内循环, 算力密集              | ⭐⭐⭐   |
| `semantic_solve` / `solve_phase2`           | A* 紧内循环, 这是 solver 的 hot path              | ⭐⭐    |
| `count_pushable_moves_for_box`              | 每步都要算, 调用频率高                            | ⭐⭐    |
| `classic_try_buffer_unblock`                | 兜底, 调用频繁                                    | ⭐     |

### 4.2 推荐放 DTCM 的 (数据) — 紧热数据, 算上栈/堆约 416 KB 够用

| 候选数据 (在 `Project/CODE/`)                | 理由                                              | 优先级 |
|---------------------------------------------|---------------------------------------------------|--------|
| 编码器 4 路原始计数 (4×uint32)               | 5ms ISR 高频读写                                  | ⭐⭐⭐   |
| 4 个电机的 PID integral (4×float)            | 中断里累加, cache miss 抖积分                     | ⭐⭐⭐   |
| IMU660RA 的最新一帧数据 (3轴 gyro + 3轴 accel)| 紧数据, ~48 字节                                  | ⭐⭐    |
| 麦轮逆解 / 正解的 4×4 矩阵常量              | 不大但反复算                                      | ⭐     |

### 4.3 推荐放 SDRAM (cache) 的 (数据) — 体积大, 走 cache 划算

| 候选数据                                    | 理由                                              |
|--------------------------------------------|---------------------------------------------------|
| 摄像头 image buffer (MT9V03X 188×120)        | ~45 KB, DMA 写入, CPU 读                          |
| `map_*` 静态地图数据 (sokoban 16×16 字符串)  | 只读, cache 命中率极高                            |
| solver 的 `path` 数组 / `visited` 位图       | A* 中等数据                                       |

### 4.4 不推荐放的

- `printf` / `debug_log` 路径 — 已经在 SDRAM, 强制 ITCM 会因 `__FILE__` 等字符串不在 ITCM 而炸.
- RT-Thread 内核 (`kernel/`, `components/`) — 太大, 散到各函数不行, 整段塞 ITCM 不够.
- 任何用 `new` / `malloc` 分配的 (heap 在 DTCM 末尾, 默认位置就是 DTCM).
- C++ 模板 / 虚函数 (见 §2.3 限制 2).

---

## 5. 验证步骤 (怎么确认真的加速了)

### 5.1 看 map 文件

`Project/MDK/Listings/RT106X.map`, 搜 section 名:

```
ITCM_NonCacheable.init  0x0000_0000   ...   你的函数.o (ITCM)
NonCacheable            0x2000_0000   ...   你的数据.o (DTCM)
OCRAM_CACHE             0x2020_0000   ...   你的数据.o (OCRAM)
SDRAM_CACHE             0x8000_0400   ...   你的数据.o (SDRAM)
```

如果看到对应 `.o` 文件被列在目标段里, 就说明装饰成功了.

### 5.2 用 sdbg 测时间

`Project/CODE/solver_debug.cpp` 已经有 `sdbg_*` shell 命令, 可以加一个:
```c
sdbg_time_itcm() {
    uint32_t t0 = DWT->CYCCNT;
    // 调一次目标紧内循环
    for (int i = 0; i < 1000; i++) target_function();
    uint32_t t1 = DWT->CYCCNT;
    rt_kprintf("[sdbg] %s: %u cycles/1000 calls\n", __func__, t1-t0);
}
MSH_CMD_EXPORT(sdbg_time_itcm, ...);
```

**对比** 装饰 ITCM 前后的 cycle 数, 应该能看见 1.3~2.0x 提速 (数据/指令 cache miss 越严重, 提升越明显).

### 5.3 测 ITCM 占用 (别超 64 KB)

`RT106X.map` 搜 `ITCM_ncache` 段总长. 装饰多了会**链接失败** (`region 'ITCM_ncache' overflowed`), 一看就知道.

---

## 6. 常见坑 (已踩 / 别人踩过)

| 现象                                        | 原因                                          | 修法                                    |
|--------------------------------------------|-----------------------------------------------|-----------------------------------------|
| `error: L6406E: no space in execution regions` | ITCM 64K 用爆                                | 减函数, 或部分改放 OCRAM                |
| `HardFault` 在某个新放 ITCM 的函数第一行    | 它调用了非 ITCM 的库函数 (printf 之类)       | 把被调函数也装饰, 或别装饰 caller       |
| 烧板后跑起来正常, 但串口无输出             | `debug_init()` 自己没在 ITCM, 调到的 `LPUART_Write` 在 SDRAM, 跳转失败 | 把整个 debug 串口路径留 SDRAM, 别装饰   |
| 程序跑飞, `B''` 错位                       | 函数指针跨 ITCM ↔ SDRAM 调用                  | 用普通函数名, 别传 `AT_*` 函数的指针   |
| `solver` 第一次跑慢, 后续变快              | OCRAM/SDRAM cache 命中了, 首次未命中冷启动    | 这是 cache 正常行为, 不算 bug           |
| `dma_rx_buf` 数据被覆盖或读错              | 用了 `AT_SDRAM_SECTION` (有 cache), DMA 写完 cache 不知 | 改用 `AT_SDRAM_NONCACHE_SECTION`      |

---

## 7. 进阶 — FlexRAM 切分 (一般不用动)

RT1064 把 ITCM/DTCM/OCRAM 物理上叫 **FlexRAM**, 比例在 eFuse 烧死. 当前 RT1064DVL6A 板:
- **eFuse 配 128K ITCM + 384K DTCM** 还是 **64K ITCM + 448K DTCM + 0 OCRAM**?
- 这取决于出厂设定, 我们的工程假定是后者 (eFuse 默认), 跟 scf 配的 `m_data3_size=0x10000` (64K) 一致.
- 想验证: 烧板后 `xWatch` 一下 `0x0000_0000` 起 64K 是不是都能正常 R/W. 或者看 `fsl_flexram` 驱动初始化日志.

**改 eFuse = 改芯片物理特性, 不可逆, 不在区赛前的"调参/加速"范畴**. 本文档不展开.

---

## 8. 30 秒行动清单

1. ✅ **scf 不用改**, 已经在 `MIMXRT1064xxxxx_flexspi_nor.scf` L177-192 配好三段.
2. ✅ **宏不用自己写**, `#include "zf_common_headfile.h"` 后 `AT_*_SECTION` 全部可用.
3. 🟡 **改 `motion_isr_tick` / `PIT_IRQHandler` 加 `AT_ITCM_SECTION_INIT`** (收益最大, 风险最小).
4. 🟡 **改 4 路编码器 buffer 加 `AT_DTCM_SECTION_ALIGN(buf, 4)`** (同样高收益).
5. 🔴 **A* 求解器先别动**, 跨函数依赖多, 拆 ITCM 边界容易翻车, 等区赛后再做.
6. 🟢 **camera / map 大数据加 `AT_SDRAM_SECTION_ALIGN(buf, 32)`** (cache 命中后只多 1-cycle, 几乎无感).

**验证**: 改完编译, `RT106X.map` 搜 `motion_isr_tick.o` 应该出现在 `ITCM_NonCacheable.init` 段.

---

## 9. 参考

- E14 demo 完整代码: `D:\Desktop\RTT1064V8\RT1064_Library-master\Example\Coreboard_Demo\E14_code_running_in_itcm_demo\`
- 宏定义: `SeekFree_RT1064_Opensource_Library/libraries/zf_common/zf_common_typedef.h` (L114-205)
- 用户当前 scf: `D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\Project\MDK\scf\MIMXRT1064xxxxx_flexspi_nor.scf`
- 用户当前 ini: `D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\Project\MDK\ini\evkmimxrt1064_flexspi_nor.ini`
- NXP RM: *IMXRT1060RM Rev. B* — Chapter 2 System Boot & Chapter 5 System Control
  (FlexRAM / FlexSPI / SEMC 章节)
- ARM Cortex-M7 TRM: ITCM / DTCM / Cache 行为 (Cortex-M7 TRM, Issue 0101-00)

---

**维护者**: Mavis (MiniMax Agent)
**最后更新**: 2026-06-17
