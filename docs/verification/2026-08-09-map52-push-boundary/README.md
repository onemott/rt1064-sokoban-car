# Map 52 PUSH Boundary Verification

> Superseded on 2026-08-10. This run verified the overly broad `f4281e7` behavior that forced every PUSH boundary
> to stop. Current production restores straight continuous PUSH and isolates only diagonal MOVE/PUSH fusion.
> See `docs/verification/2026-08-10-map52-axis-push-merge/`.

## Scope

- Directed reproduction: `map_52`.
- Once-randomized additional registry sample: `map_34`; selected once and not rerolled.
- Firmware mode: `Semantic`, blast radius 1, `DIAGONAL_MOVE_ENABLED=1`.
- Board serial: COM12 at 115200 baud.

## Result

| Map | Solved | Active boxes | Frames / moves | Planned grid distance |
| --- | --- | ---: | ---: | ---: |
| map_52 | YES | 0 | 101 / 100 | 104 |
| map_34 | YES | 0 | 88 / 87 | 137 |

Both captures completed canonical replay with no abnormal markers, car/box overlap, discontinuous vehicle
frames, multi-object push, or replay invariant violation. `map_52` reported task-span
`physical_merge=0 boundary_split=5` and 24 same-direction PUSH safety boundaries; `map_34` reported 18 PUSH
safety boundaries. The counts remain diagnostic replay metrics and confirm that PUSH actions are no longer
coalesced.

## Build Identity

- Target: `nor_sdram_zf_dtcm_v6`, ARMCLANG V6.24.
- Build: `0 Error(s), 0 Warning(s)`.
- Size: Code 546636, RO-data 46640, RW-data 1096, ZI-data 8926648.
- AXF SHA-256: `18EDCE6D3524E5CDFB3591D983A9D9E1F403F85BA53F2664A74710BA80876EB1`.
- Keil config SHA-256: `8CD7C678F5348EAABC9F31829625E26D87B148F437641FD4118C32C2C75FE5CE`.
- Flash markers: `Erase Done`, `Programming Done`, `Application running`, `Flash Load finished`.

The captures are board-side SDBG dry-run evidence for planning, replay, and physical-segment grouping. They do
not prove closed-loop real-vehicle motion.
