#pragma once

/* sdbg 链路专用地图库 (sdbg-maps-array)
 * ------------------------------------------------------------------
 * 这些地图仅供 sdbg_* / semantic_solve 等调试命令使用; 正式比赛链路读取
 * 摄像头下发的 openmv_map_cache, 不引用本文件任何符号。
 *
 * SDBG_ENABLED — 整条 sdbg 调试链路总开关 (地图 + solver_debug 命令 + semantic_solve):
 *   0 (源码兜底, 正式固件) -> 整条链路不编译: maps / sdbg_* 命令 / semantic_solve 全部消失,
 *               零 flash / 零 RAM / 零 CPU / 零 FinSH 注册。
 *   1 -> 编译进调试链路, 供烧板 sdbg 测试。
 *               真源以 Keil C/C++ Define 的 SDBG_ENABLED 为准; 未在 Define 里写时才用本兜底 0。
 *
 * 地图数量 SDBG_MAP_NUM 由 sdbg_maps[] 实际元素数自动推导 —— 加图只需往数组
 * 追加 { "名字", "地图串" }, 数量上限 99 (alias 两位数), 其余全自动跟随:
 *   sdbg_list / sdbg_load <0-N-1> / 数字 alias / 范围检查 都不用改。
 * 命名建议 map_1, map_2, ... 顺序递增 (与数字 alias 对齐), 但 name 仅作显示, 任意字符串均可。
 * ------------------------------------------------------------------ */

#ifndef SDBG_ENABLED
#define SDBG_ENABLED 0
#endif

/* High-frequency solver trace gate. 0 keeps the current concise output; 1
 * enables SDBG_LOG through the project-wide RTT log gate. */
#ifndef SDBG_VERBOSE
#define SDBG_VERBOSE 0
#endif

/* Keep final timing markers visible even when RTT_LOG_ENABLED=0. This is 1 to
 * preserve the current yizhi behavior, where those markers use rt_kprintf. */
#ifndef SDBG_PERF_ALWAYS
#define SDBG_PERF_ALWAYS 1
#endif

#ifdef SDBG_MINIMAL_OUTPUT
#error "SDBG_MINIMAL_OUTPUT is obsolete; use SDBG_VERBOSE with inverse semantics"
#endif

/* SDBG_SINGLE_MAP — 验证开关 (默认 0, 关闭)。
 *   =1: 启用"单张固定内联图"验证模式, 自动停用重构后的多图 + ncache 隔离机制
 *       (下方 #else 分支整段不编译)。用于实验: 同一副图 solve 耗时能否随地图数据量
 *       减少而回归, 并尽量逼近比赛固件(SDBG_ENABLED=0)布局下的求解耗时。
 *   =0: 行为与当前完全一致 (多图 + SDRAM_NonCacheable 隔离), 编译产物字节不变。
 *   (Keil: C/C++ -> Define 加 SDBG_SINGLE_MAP=1 打开)
 * 注意: 仅在 SDBG_ENABLED=1 时有意义; SDBG_ENABLED=0 比赛固件无任何 sdbg 地图。 */
#ifndef SDBG_SINGLE_MAP
#define SDBG_SINGLE_MAP 0
#endif

#if SDBG_ENABLED

typedef struct {
    const char* name;
    const char* data;
} SdbgMap;

#if SDBG_SINGLE_MAP
/* ============ 验证模式 (SDBG_SINGLE_MAP=1): 单张固定内联图 ============
 * 复刻重构前 #if 固定图的"内联、无隔离、最小数据量"风格:
 *   - 故意 NOT 用 SDRAM_NonCacheable 隔离 → 地图就放在热代码所在的 .ANY(+RO) 区, 同旧机制;
 *   - 只有一张图 → 地图数据量降到最小, 用于测 solve 耗时能否随之回归 / 逼近比赛布局。
 * 求解器代码/逻辑零改动, parse_map 行为不变, 不影响求解质量与性能。
 *
 * ↓↓↓ 换成你正在基准测试的"那一副"图, 才能与重构前的数字同图对比 (当前放 map_1 内容) ↓↓↓ */
static const SdbgMap sdbg_maps[] = {
    { "map_single",
        "################\r\n"
		"#----#-2-----###\r\n"
		"#3-###-----D---#\r\n"
		"#----#------#--#\r\n"
		"#----#------#--#\r\n"
		"#@---#------#--#\r\n"
		"#----#--C--##-1#\r\n"
		"#----#------#--#\r\n"
		"#-*--#-B-------#\r\n"
		"#--A-#--*---####\r\n"
		"#----#--------0#\r\n"
		"################\r\n"
    },
};
#else
/* sdbg-maps-layout-isolation: 把"地图表 + 地图串"整体改派到独立段 SDRAM_NonCacheable
 * (scatter 里 SDRAM_ncache @ 0x81E00000, 2MB, 与求解器热代码所在的 ER_m_ram_text 物理
 *  隔离)。这样加/减图只增减这块隔离区, 不再挪动 .ANY(+RO) 里的热代码 / const 表 / FinSH
 *  命令表 → sdbg 求解计时对"加图"稳定 (详见 CHANGELOG: sdbg-maps-timing-isolation)。
 *
 * 安全性:
 *   - 仅改派一个唯一命名的 rodata 段, 不碰 .text / FSymTab / 初始化段 → shell / 自动初始化无影响。
 *   - 仅 AC6(armclang/__clang__) 生效; 其他编译器(如 solver_sim 的 host gcc)走默认段, 功能不变。
 *   - 纯数据搬家, parse_map 仍是一次性把串拷进内部 grid, 求解逻辑/地图内容零改动。
 *   - 可回退: 删掉这两段 #pragma 即恢复原状。 */
#if defined(__clang__)
#pragma clang section rodata="SDRAM_NonCacheable"
#endif
static const SdbgMap sdbg_maps[] = {

//-------------------------------------

{ "map_t0",
        "################\r\n"
        "#---#---#---#A0#\r\n"
        "#-#---#---#--#-#\r\n"
        "#--#########-#-#\r\n"
        "#---#----------#\r\n"
        "#-@-#-C#-#-*---#\r\n"
        "#---#--2----#B-#\r\n"
        "#---#4--#-F----#\r\n"
        "#-*#-D#--E-----#\r\n"
        "#--#-1--5---#--#\r\n"
        "#--#--##-3-#--##\r\n"
        "################\r\n"
},
{ "map_t1",
        "################\r\n"
        "#---#---#---#A0#\r\n"
        "#-#---#---#--#-#\r\n"
        "#--#########-#-#\r\n"
        "#---#----------#\r\n"
        "#-@-#C---##--*-#\r\n"
        "#---#--D--#-E--#\r\n"
        "#---#----F-----#\r\n"
        "#-*#---B#-#-5-##\r\n"
        "#--#-1---3-4---#\r\n"
        "#--#--#2--#--###\r\n"
        "################\r\n"
},
{ "map_t2",
        "################\r\n"
        "#---#---#---#A0#\r\n"
        "#-#---#---#--#-#\r\n"
        "#--#########-#-#\r\n"
        "#---#----*-----#\r\n"
        "#-@-#--B##---D-#\r\n"
        "#---#----13-#--#\r\n"
        "#---#2-----E---#\r\n"
        "#-*#--#C-F--#--#\r\n"
        "#--#----5------#\r\n"
        "#--#-##-##-#-4-#\r\n"
        "################\r\n"
},
{ "map_t3",
        "################\r\n"
        "#---#---#---#A0#\r\n"
        "#-#---#---#--#-#\r\n"
        "#--#########-#-#\r\n"
        "#---#-1--*-----#\r\n"
        "#-@-#-#------#-#\r\n"
        "#---#----#--F--#\r\n"
        "#---#--EC#-4-###\r\n"
        "#-*#---B-----#-#\r\n"
        "#--#-3----D5---#\r\n"
        "#--#-----#-#2-##\r\n"
        "################\r\n"
},
{ "map_t4",
        "################\r\n"
        "#---#---#---#A0#\r\n"
        "#-#---#---#--#-#\r\n"
        "#--#########-#-#\r\n"
        "#-@-#-----*----#\r\n"
        "#---#-#-----D--#\r\n"
        "#---#-4--CB--###\r\n"
        "#-*-#--E-------#\r\n"
        "#--#-F--##-2#-##\r\n"
        "#--#---3-------#\r\n"
        "#--#---1-##5---#\r\n"
        "################\r\n"
},

};
#if defined(__clang__)
#pragma clang section rodata=""
#endif
#endif /* SDBG_SINGLE_MAP */

/* 地图数量 = 数组实际元素数, 加图自动跟随, 无需手改 */
#define SDBG_MAP_NUM ((int)(sizeof(sdbg_maps) / sizeof(sdbg_maps[0])))

/* semantic_solve 默认图索引: 单图模式只有 [0]; 常规模式沿用 [3] (=原 map_4 内容) */
#if SDBG_SINGLE_MAP
#define SDBG_DEFAULT_MAP_IDX 0
#else
#define SDBG_DEFAULT_MAP_IDX 0
#endif

/* 编译期护栏: 数字 alias 按两位数设计, 地图数不得超过 99 */
static_assert(SDBG_MAP_NUM <= 99, "sdbg_maps: max 99 maps (numeric alias is 2-digit)");

#endif /* SDBG_ENABLED */
