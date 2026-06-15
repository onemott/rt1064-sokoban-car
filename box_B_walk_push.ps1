$bytes = [System.IO.File]::ReadAllBytes('D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\debug.log')
$text = [System.Text.Encoding]::GetEncoding('GBK').GetString($bytes)
$lines = $text -split "`r`n"

# Box B 的精确 push 路径(从脚本跟踪输出):
# 起点 raw(7,3) -> 终点 raw(0,14) T1
# Push 步骤:
#   L163 idx 6/25: L  (7,3) -> (7,2)
#   L171 idx 10/25: R (7,2) -> (7,3)   <-- 拉回来 1 步!
#   L171 idx 10/25: R (7,3) -> (7,4)
#   L179 idx 13/25: U (7,4) -> (6,4)
#   L185 idx 16/25: R (6,4) -> (6,5)
#   L185 idx 16/25: R (6,5) -> (6,6)
#   L185 idx 16/25: R (6,6) -> (6,7)
#   L185 idx 16/25: R (6,7) -> (6,8)
#   L185 idx 16/25: R (6,8) -> (6,9)
#   L191 idx 19/25: U (6,9) -> (5,9)
#   L191 idx 19/25: U (5,9) -> (4,9)
#   L197 idx 22/25: R (4,9) -> (4,10)
#   L197 idx 22/25: R (4,10) -> (4,11)
#   L197 idx 22/25: R (4,11) -> (4,12)
#   L197 idx 22/25: R (4,12) -> (4,13)
#   L197 idx 22/25: R (4,13) -> (4,14)
#   L203 idx 25/25: U (4,14) -> (3,14)
#   L203 idx 25/25: U (3,14) -> (2,14)
#   L203 idx 25/25: U (2,14) -> (1,14)
#   L203 idx 25/25: U (1,14) -> (0,14)
#
# 总 push 20 步,纯位移 = (7-0) + (14-3) = 7 + 11 = 18 步
# 净位移 18,实际 20 步,差 2 步
# 这 2 步是 idx 6->idx 10 之间的来回: (7,3)->(7,2)->(7,3) = 净 0,然后再 (7,3)->(7,4)
# 即纯位移 18 + 摆位 2 = 20, 100% 解释

# 验证 walk 段 - Box B 链路里玩家走的路径

# 玩家起点 raw(6,4) (Phase 0 观察 box B 后走到那位置)
# L152 idx 1/25 DDD (1,14) -> (4,14) walk
# Wait raw_from raw_to
# (1,14) raw 是地图外圈!实际 log (3,15) raw (1,14) — 这是玩家起点 raw (1,14)
# 等等日志说 [MOVE EXEC] path=DDD from=(3,15) to=(6,15) — log 坐标
# log(3,15) raw(1,14) ... 但 raw(1,14) 是外圈墙!除非这是 Phase 2 开头玩家在某个观察位置

# L74 L move back from=(9,11) to=(9,10) walk (box C 观察后)
# L76 UUU from (9,10) to (6,10) walk
# L78 RRRRR from (6,10) to (6,15) walk
# L80 UUU from (6,15) to (3,15) walk  <-- 玩家到 raw(1,14) 即 log(3,15),这是观察 target 1 后退到摆位
# L82 OBS-BACKUP: obs=(3,15) tgt=(2,15) ... natural-obs
# 然后 PHASE2-BEAM 选 box B,L152 DDD 从 (3,15) 到 (6,15) 即 raw (1,14) -> (4,14)

# 玩家 raw 起点 (1,14),需要走到 box B raw(7,3) 推它去 T1 raw(0,14)

# 全链路 walk 段(玩家走的非 push 步):
Write-Host '=== Box B 链路玩家 walk 段 (L152~L203, idx 1-25) ==='
$walk_segments = @()
for ($i=151; $i -lt 264; $i++) {
    if ($lines[$i] -match '\[MOVE EXEC\] path=(\S+) from=\((\d+),(\d+)\) to=\((\d+),(\d+)\) action=(\d+) idx=(\d+)/(\d+)') {
        $path = $matches[1]
        $fr = [int]$matches[2]; $fc = [int]$matches[3]
        $tr = [int]$matches[4]; $tc = [int]$matches[5]
        $act = [int]$matches[6]
        $idx = [int]$matches[7]; $tot = [int]$matches[8]
        if ($act -eq 0 -and $idx -le 25) {
            $raw_from = "$($fr-2),$($fc-1)"
            $raw_to = "$($tr-2),$($tc-1)"
            Write-Host ("  idx {0,2} walk path={1,-10} raw ({2}) -> raw ({3}) [{4} 步]" -f $idx, $path, $raw_from, $raw_to, $path.Length)
        }
    }
}

Write-Host ''
Write-Host '=== Box B 链路玩家 push 段 (idx 1-25) ==='
for ($i=151; $i -lt 264; $i++) {
    if ($lines[$i] -match '\[MOVE EXEC\] path=(\S+) from=\((\d+),(\d+)\) to=\((\d+),(\d+)\) action=(\d+) idx=(\d+)/(\d+)') {
        $path = $matches[1]
        $fr = [int]$matches[2]; $fc = [int]$matches[3]
        $tr = [int]$matches[4]; $tc = [int]$matches[5]
        $act = [int]$matches[6]
        $idx = [int]$matches[7]; $tot = [int]$matches[8]
        if ($act -eq 1 -and $idx -le 25) {
            $raw_from = "$($fr-2),$($fc-1)"
            $raw_to = "$($tr-2),$($tc-1)"
            Write-Host ("  idx {0,2} push path={1,-10} player raw ({2}) -> raw ({3}) [{4} 步 push]" -f $idx, $path, $raw_from, $raw_to, $path.Length)
        }
    }
}
