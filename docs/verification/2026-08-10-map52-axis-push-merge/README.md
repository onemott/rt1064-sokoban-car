# Map 52 Axis-only PUSH Merge Verification

## Scope

- Directed reproduction: `map_52`.
- Once-randomized additional registry sample: `map_41`, selected once and never rerolled.
- Firmware mode: Semantic, blast radius 1, `DIAGONAL_MOVE_ENABLED=1`.
- Board serial: COM12 at 115200 baud.

## Behavior

- Any-angle optimization remains MOVE-only.
- A terminal MOVE may share the existing straight PUSH control run only when its raw row/column delta is strictly
  axis-aligned. A diagonal MOVE cannot enter the MOVE->PUSH fast path.
- Existing straight PUSH compression and same-direction MOVE/PUSH task spanning are restored.

## Result

| Map | Solved | Active boxes | Frames / moves | Distance | Split push diagnostic |
| --- | --- | ---: | ---: | ---: | ---: |
| map_52 | YES | 0 | 75 / 74 | 104 | 0 |
| map_41 | YES | 0 | 51 / 50 | 82 | 1 |

Both captures completed canonical replay with no abnormal marker, car/box overlap, discontinuous vehicle frame,
multi-object push, or replay safety violation. `map_52` restored long PUSH actions including `R6`, `L5`, `R8`,
and `L8`; its task-span summary was `physical_merge=2 boundary_split=3`. The `map_41` diagnostic count crosses an
explicit WAIT task boundary and is not a safety violation.

The first `map_41` analysis is retained under `serial-initial-analyzer-false-positive/`: the analyzer initially
treated every same-direction split as unsafe despite lacking hard-boundary metadata. Production behavior was not
changed in response; the metric remains diagnostic, and the same fixed sample was rerun without replacement.

## Build Identity

- Target: `nor_sdram_zf_dtcm_v6`, ARMCLANG V6.24.
- Build: `0 Error(s), 0 Warning(s)`.
- Size: Code 547492, RO-data 46648, RW-data 1096, ZI-data 8926648.
- AXF SHA-256: `C77092A66EAAED6D5D65C17E1FF208E53BF304FBD9FB3EF1F4E1954DD84ADDD3`.
- Keil config SHA-256: `8CD7C678F5348EAABC9F31829625E26D87B148F437641FD4118C32C2C75FE5CE`.
- Flash markers: `Erase Done`, `Programming Done`, `Application running`, `Flash Load finished`.

The captures are board-side SDBG dry-run evidence for planning, replay, and physical-segment grouping. They do not
prove closed-loop real-vehicle motion.
