$bytes = [System.IO.File]::ReadAllBytes('D:\Desktop\RTT1064V8\RTT1064V8_4-move-vision-0425\debug.log')
$text = [System.Text.Encoding]::GetEncoding('GBK').GetString($bytes)
$lines = $text -split "`r`n"

$bfs_map = @{}
for ($raw_r = 0; $raw_r -lt 12; $raw_r++) {
    $line = $lines[4 + $raw_r - 1]
    for ($c = 0; $c -lt 16; $c++) {
        $bfs_map["$raw_r,$c"] = $line[$c]
    }
}

function CheckOK($r, $c) {
    if ($r -lt 0 -or $r -ge 12 -or $c -lt 0 -or $c -ge 16) { return $false }
    $ch = $bfs_map["$r,$c"]
    if ($ch -eq '#') { return $false }
    if ($ch -eq 'A' -or $ch -eq 'C') { return $false }
    if ($ch -eq '*') { return $false }
    return $true
}

function BFS($start_r, $start_c, $bx, $by) {
    $dist = @{}
    $queue = New-Object System.Collections.Generic.Queue[int]
    $dist["$start_r,$start_c"] = 0
    $queue.Enqueue($start_r * 100 + $start_c)
    $dr_b = @(-1, 1, 0, 0)
    $dc_b = @(0, 0, -1, 1)
    while ($queue.Count -gt 0) {
        $code = $queue.Dequeue()
        $cr = [Math]::Floor($code / 100)
        $cc = $code % 100
        $cd = $dist["$cr,$cc"]
        for ($d = 0; $d -lt 4; $d++) {
            $nr = $cr + $dr_b[$d]; $nc = $cc + $dc_b[$d]
            if ($nr -lt 0 -or $nr -ge 12 -or $nc -lt 0 -or $nc -ge 16) { continue }
            $key = "$nr,$nc"
            if ($dist.ContainsKey($key)) { continue }
            $ch = $bfs_map[$key]
            if ($ch -eq '#') { continue }
            if ($nr -eq $bx -and $nc -eq $by) { continue }
            if ($ch -eq 'A' -or $ch -eq 'C') { continue }
            if ($ch -eq '*') { continue }
            $dist[$key] = $cd + 1
            $queue.Enqueue($nr * 100 + $nc)
        }
    }
    return $dist
}

$bx = 7; $by = 3
$tx = 0; $ty = 14

$dr = @(-1, 1, 0, 0)
$dc = @(0, 0, -1, 1)
$dirs = @('U', 'D', 'L', 'R')

$dist_table = BFS $tx $ty $bx $by

Write-Host "=== box B raw(7,3) -> T1 raw(0,14) 4 方向 score (真实 GOAL_H) ==="
Write-Host "score = -h_after*4 + mobility (无 continuity bonus)"
Write-Host "h_after = GOAL_H(nb)*2 + aligned"
Write-Host ""

$scores = @()
foreach ($d in 0..3) {
    $nb_r = $bx + $dr[$d]; $nb_c = $by + $dc[$d]
    $pp_r = $bx - $dr[$d]; $pp_c = $by - $dc[$d]

    if (-not (CheckOK $nb_r $nb_c)) {
        Write-Host "  $($dirs[$d]): nb raw($nb_r,$nb_c) = blocked, skip"
        continue
    }
    if (-not (CheckOK $pp_r $pp_c)) {
        Write-Host "  $($dirs[$d]): pp raw($pp_r,$pp_c) = blocked, skip"
        continue
    }

    $h_val = if ($dist_table.ContainsKey("$nb_r,$nb_c")) { $dist_table["$nb_r,$nb_c"] } else { 9999 }
    $row_diff = [Math]::Abs($nb_r - $tx); $col_diff = [Math]::Abs($nb_c - $ty)
    $aligned = if (($row_diff -eq 0) -or ($col_diff -eq 0)) { 0 } else { 1 }
    $h_after = $h_val * 2 + $aligned

    $mob = 0
    $mob_dirs = @()
    for ($d2 = 0; $d2 -lt 4; $d2++) {
        $rev = $d -bxor 1
        if ($d2 -eq $rev) { continue }
        $nb2_r = $nb_r + $dr[$d2]; $nb2_c = $nb_c + $dc[$d2]
        $pp2_r = $nb_r - $dr[$d2]; $pp2_c = $nb_c - $dc[$d2]
        if ((CheckOK $nb2_r $nb2_c) -and (CheckOK $pp2_r $pp2_c)) {
            $mob++
            $mob_dirs += $dirs[$d2]
        }
    }

    $score = -$h_after * 4 + $mob
    Write-Host ("  {0}: nb=({1},{2}) GOAL_H={3} aligned={4} h_after={5} mob={6} dirs=[{7}] score={8}" -f $dirs[$d], $nb_r, $nb_c, $h_val, $aligned, $h_after, $mob, ($mob_dirs -join ','), $score)

    $scores += [PSCustomObject]@{
        Dir     = $dirs[$d]
        Score   = $score
        H_after = $h_after
        Mob     = $mob
        Nb      = "$nb_r,$nb_c"
    }
}

Write-Host ""
Write-Host "=== 按 score 降序排序 (跟 source code L3511 行为一致) ==="
$sorted = $scores | Sort-Object Score -Descending
foreach ($s in $sorted) {
    Write-Host ("  {0}: score={1} h_after={2} mob={3}" -f $s.Dir, $s.Score, $s.H_after, $s.Mob)
}

Write-Host ""
Write-Host "=== 实际 idx 6 solver 选了 push L ==="
Write-Host "按 score 排序 L 是第 3 名,但 solver 选了 L"
Write-Host ""
Write-Host "=== 跟 source code 3508-3515 比对 ==="
Write-Host "ca = (curr.last_push_dir >= 0 && da == curr.last_push_dir) ? 8 : 0"
Write-Host "sa = ca - h_after*4 + mobility"
Write-Host ""
Write-Host "如果 curr.last_push_dir = -1 (初始),所有 ca=0,score 等同上面"
Write-Host "应该选 R (score=-138) 或 U (score=-140), 但选了 L (score=-156)"
Write-Host ""
Write-Host "可能 GOAL_H 在 source 用了 BFS distance(可能更大,因为排除了 box 全部?)"
Write-Host "或者 h_after 计算方式不同"
