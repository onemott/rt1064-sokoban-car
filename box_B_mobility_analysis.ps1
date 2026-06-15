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
    if ($ch -eq 'A' -or $ch -eq 'C') { continue_flag = $true }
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

function MobAt($r, $c, $rev) {
    $dr_b = @(-1, 1, 0, 0)
    $dc_b = @(0, 0, -1, 1)
    $cnt = 0
    $details = @()
    for ($d2 = 0; $d2 -lt 4; $d2++) {
        if ($d2 -eq $rev) { continue }
        $nb2_r = $r + $dr_b[$d2]; $nb2_c = $c + $dc_b[$d2]
        $pp2_r = $r - $dr_b[$d2]; $pp2_c = $c - $dc_b[$d2]
        if ((CheckOK $nb2_r $nb2_c) -and (CheckOK $pp2_r $pp2_c)) {
            $cnt++
            $details += "$($nb2_r),$($nb2_c)"
        }
    }
    return @{ cnt = $cnt; details = $details }
}

$bx = 7; $by = 3
$tx = 0; $ty = 14

$dr = @(-1, 1, 0, 0)
$dc = @(0, 0, -1, 1)
$dirs = @('U', 'D', 'L', 'R')

$dist_table = BFS $tx $ty $bx $by

Write-Host "=== box B raw(7,3) 4 方向精确 score (含 m1/m2 2步前瞻) ==="
Write-Host "mobility = min(m1, m2) where m1=mob_at(nb, d^1), m2=mob_at(nb2, d^1)"
Write-Host "nb2 = nb + dr[d] (继续推 1 格)"
Write-Host ""

foreach ($d in 0..3) {
    $nb_r = $bx + $dr[$d]; $nb_c = $by + $dc[$d]
    $pp_r = $bx - $dr[$d]; $pp_c = $by - $dc[$d]
    $rev = $d -bxor 1

    if (-not (CheckOK $nb_r $nb_c)) {
        Write-Host "  $($dirs[$d]): nb blocked, skip"
        continue
    }
    if (-not (CheckOK $pp_r $pp_c)) {
        Write-Host "  $($dirs[$d]): pp blocked, skip"
        continue
    }

    $h_val = if ($dist_table.ContainsKey("$nb_r,$nb_c")) { $dist_table["$nb_r,$nb_c"] } else { 9999 }
    $row_diff = [Math]::Abs($nb_r - $tx); $col_diff = [Math]::Abs($nb_c - $ty)
    $aligned = if (($row_diff -eq 0) -or ($col_diff -eq 0)) { 0 } else { 1 }
    $h_after = $h_val * 2 + $aligned

    # m1 = mob_at(nb, d^1)
    $m1_result = MobAt $nb_r $nb_c $rev
    $m1 = $m1_result.cnt

    if ($m1 -eq 0) {
        $mobility = 0
    } else {
        # nb2 = nb + dr[d]
        $nb2_r = $nb_r + $dr[$d]; $nb2_c = $nb_c + $dc[$d]
        if (($nb2_r -lt 0) -or ($nb2_r -ge 12) -or ($nb2_c -lt 0) -or ($nb2_c -ge 16)) {
            $mobility = $m1
        } elseif ((GetMap $nb2_r $nb2_c) -eq '#') {
            $mobility = $m1
        } else {
            $m2_result = MobAt $nb2_r $nb2_c $rev
            $m2 = $m2_result.cnt
            $mobility = if ($m1 -lt $m2) { $m1 } else { $m2 }
        }
    }

    $score = -$h_after * 4 + $mobility
    Write-Host ("  {0}: nb=({1},{2}) GOAL_H={3} h_after={4} m1={5} (dirs=[{6}]) m2 if any={7} mobility={8} score={9}" -f $dirs[$d], $nb_r, $nb_c, $h_val, $h_after, $m1, ($m1_result.details -join ' '), "see above", $mobility, $score)
}

function GetMap($r, $c) {
    if ($r -lt 0 -or $r -ge 12 -or $c -lt 0 -or $c -ge 16) { return '#' }
    return $bfs_map["$r,$c"]
}
